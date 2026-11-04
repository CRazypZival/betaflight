#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Read-only Blackbox diagnostics. Python 3.9+, standard library only.

Frame boundaries and timing ported from betaflight/blackbox-log-viewer:
https://github.com/betaflight/blackbox-log-viewer
Revision: e179902df4e38f24d4b61f114bf856a196c995be
Sources: flightlog_parser.js, datastream.js, decoders.js (GPL-3.0).
Only iteration/time predictions are reconstructed; sensor values are not exported.
License: https://www.gnu.org/licenses/gpl-3.0.html
"""

import argparse
import hashlib
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path

MARKER = b"H Product:Blackbox flight data recorder by Nicholas Sherlock\n"
KINDS = b"IPSGHE"
ENCODINGS = {0, 1, 3, 6, 7, 8, 9, 10}


class UnsupportedFormat(ValueError):
    pass


def signed(value, bits):
    value &= (1 << bits) - 1
    return value - (1 << bits) if value & (1 << (bits - 1)) else value


class Stream:
    def __init__(self, data, start, end):
        self.data, self.pos, self.end = data, start, end

    def read(self, count=1):
        if self.pos + count > self.end:
            raise EOFError("truncated frame")
        result = self.data[self.pos:self.pos + count]
        self.pos += count
        return result

    def byte(self):
        return self.read()[0]

    def uv(self):
        value = 0
        for shift in range(0, 35, 7):
            byte = self.byte()
            value |= (byte & 127) << shift
            if not byte & 128:
                return value & 0xffffffff
        return 0

    def sv(self):
        value = self.uv()
        return (value >> 1) ^ -(value & 1)

    def tag3(self, variable=False):
        lead = self.byte()
        mode = lead >> 6
        if mode == 0:
            return [signed(lead >> shift, 2) for shift in (4, 2, 0)]
        if mode == 1:
            tail = self.byte()
            if variable:
                return [signed(lead >> 1, 5), signed((lead & 1) << 4 | tail >> 4, 5),
                        signed(tail, 4)]
            return [signed(lead, 4), signed(tail >> 4, 4), signed(tail, 4)]
        if mode == 2:
            a, b = self.byte(), self.byte()
            if variable:
                return [signed((lead & 63) << 2 | a >> 6, 8),
                        signed((a & 63) << 1 | b >> 7, 7), signed(b, 7)]
            return [signed(lead, 6), signed(a, 6), signed(b, 6)]
        result = []
        for _ in range(3):
            count = (lead & 3) + 1
            result.append(int.from_bytes(self.read(count), "little", signed=True))
            lead >>= 2
        return result

    def tag4(self, version):
        selector = self.byte()
        values = []
        if version < 2:
            while len(values) < 4:
                mode = selector & 3
                selector >>= 2
                if mode == 0:
                    values.append(0)
                elif mode == 1:
                    byte = self.byte()
                    values.extend((signed(byte, 4), signed(byte >> 4, 4)))
                    selector >>= 2
                else:
                    count = 1 if mode == 2 else 2
                    values.append(int.from_bytes(self.read(count), "little", signed=True))
            return values
        buffer, low = 0, False
        for _ in range(4):
            mode = selector & 3
            selector >>= 2
            if mode == 0:
                values.append(0)
                continue
            if mode == 1:
                if not low:
                    buffer = self.byte()
                    values.append(signed(buffer >> 4, 4))
                else:
                    values.append(signed(buffer, 4))
                low = not low
            elif mode == 2:
                if not low:
                    values.append(signed(self.byte(), 8))
                else:
                    value = (buffer & 15) << 4
                    buffer = self.byte()
                    values.append(signed(value | buffer >> 4, 8))
            elif not low:
                values.append(int.from_bytes(self.read(2), "big", signed=True))
            else:
                a, b = self.byte(), self.byte()
                values.append(signed((buffer & 15) << 12 | a << 4 | b >> 4, 16))
                buffer = b
        return values


@dataclass
class Frame:
    kind: str
    offset: int
    valid: bool
    values: object = None
    raw: object = None
    event: object = None


class Decoder:
    def __init__(self, data, start, end):
        self.data, self.start, self.end = data, start, end
        self.stats = {}
        self.headers = {}
        pos = start
        while data[pos:pos + 2] == b"H ":
            newline = data.find(b"\n", pos, end)
            if newline < 0:
                raise ValueError("文件头被截断")
            text = data[pos + 2:newline].decode("ascii")
            key, separator, value = text.partition(":")
            if not separator:
                raise ValueError("文件头格式错误")
            self.headers[key] = value.strip()
            pos = newline + 1
        self.body_start = pos
        self.version = int(self.headers.get("Data version", "1"))
        self.i_interval = max(1, int(self.headers.get("I interval", "32")))
        p = self.headers.get("P interval", "1")
        self.p_num, self.p_denom = map(int, p.split("/")) if "/" in p else (1, int(p))
        if not 0 < self.p_num <= self.p_denom or self.p_denom > 1000000:
            raise ValueError("P interval 无效")
        self.defs = {}
        for kind in "IPSGH":
            prefix = f"Field {kind} "
            if not any(key.startswith(prefix) for key in self.headers):
                continue
            names = self.headers.get(prefix + "name", "").split(",")
            if kind == "P":
                names = self.defs["I"]["names"]
            enc = self.numbers(prefix + "encoding")
            pred = self.numbers(prefix + "predictor")
            if not names or len(enc) != len(names) or len(pred) != len(names):
                raise ValueError(f"{kind} 帧字段定义缺失或长度不一致")
            if set(enc) - ENCODINGS:
                raise UnsupportedFormat(f"不支持 {kind} 帧编码 {set(enc) - ENCODINGS}")
            self.defs[kind] = {"names": names, "encoding": enc, "predictor": pred}
        if "I" not in self.defs or "P" not in self.defs:
            raise ValueError("缺少 I/P 帧定义")
        if self.defs["I"]["names"][:2] != ["loopIteration", "time"]:
            raise UnsupportedFormat("仅支持前两字段为 loopIteration,time 的日志")
        for kind in "IP":
            if set(self.defs[kind]["predictor"][:2]) - {0, 1, 2, 3, 6, 10}:
                raise UnsupportedFormat(f"不支持 {kind} 帧时间/迭代号预测器")
        self.raw_supported = (self.defs["I"]["encoding"][:2] == [1, 1] and
                              self.defs["I"]["predictor"][:2] == [0, 0])
        self.previous = self.previous2 = None
        self.last_iteration = self.last_time = -1
        self.main_valid = False
        self.home_valid = False

    def numbers(self, key):
        return [int(value) for value in self.headers.get(key, "").split(",") if value]

    def skipped(self):
        if self.last_iteration == -1:
            return 0
        for count in range(max(self.i_interval, self.p_denom)):
            index = self.last_iteration + 1 + count
            if (index % self.i_interval + self.p_num - 1) % self.p_denom < self.p_num:
                return count
        raise ValueError("采样间隔无法产生下一帧")

    def parse_fields(self, kind, stream):
        definition = self.defs[kind]
        enc, pred = definition["encoding"], definition["predictor"]
        values = []
        i = 0
        skipped = self.skipped() if kind == "P" else 0
        while i < len(enc):
            code = enc[i]
            if pred[i] == 6:
                group = [skipped + 1 + (self.previous[i] if self.previous and i < 2 else 0)]
            elif code == 0:
                group = [stream.sv()]
            elif code == 1:
                group = [stream.uv()]
            elif code == 3:
                group = [-signed(stream.uv(), 14)]
            elif code == 6:
                count = 1
                while count < 8 and i + count < len(enc) and enc[i + count] == 6:
                    count += 1
                if count == 1:
                    group = [stream.sv()]
                else:
                    mask = stream.byte()
                    # The reference decoder consumes all eight mask bits, even for short groups.
                    group = [stream.sv() if mask & (1 << bit) else 0 for bit in range(8)][:count]
            elif code in (7, 10):
                group = stream.tag3(variable=code == 10)
            elif code == 8:
                group = stream.tag4(self.version)
            else:
                group = [0]
            if i + len(group) > len(enc):
                raise ValueError("编码组超出字段数")
            for value in group:
                if kind in "IP" and i < 2 and pred[i] != 6:
                    if self.previous:
                        if pred[i] == 1:
                            value += self.previous[i]
                        elif pred[i] == 2:
                            value += 2 * self.previous[i] - self.previous2[i]
                        elif pred[i] == 3:
                            value += int((self.previous[i] + self.previous2[i]) / 2)
                        elif pred[i] == 10:
                            value += self.previous[1]
                values.append(value)
                i += 1
        return values[:2]

    @staticmethod
    def parse_event(stream):
        code = stream.byte()
        event = {"code": code}
        if code in (0, 15):
            stream.uv()
        elif code in (14, 30):
            event["iteration"], event["time"] = stream.uv(), stream.uv()
        elif code in (10, 11, 12, 40):
            stream.read({10: 5, 11: 4, 12: 8, 40: 5}[code])
        elif code == 13:
            if stream.byte() < 128:
                stream.sv()
            else:
                stream.read(4)
        elif code == 20:
            stream.byte()
            stream.sv()
            stream.read(2)
        elif code == 255:
            if stream.read(11) != b"End of log\0":
                return None
        else:
            return None
        return event

    def frames(self):
        pos = self.body_start
        while pos < self.end:
            marker = self.data[pos]
            kind = chr(marker)
            if marker not in KINDS or (kind != "E" and kind not in self.defs):
                self.main_valid = False
                pos += 1
                continue
            stat = self.stats.setdefault(kind, {"valid": 0, "desync": 0, "corrupt": 0})
            stream = Stream(self.data, pos + 1, min(self.end, pos + 256))
            values = raw = event = None
            try:
                if kind == "E":
                    event = self.parse_event(stream)
                else:
                    if kind == "I" and self.raw_supported:
                        raw_stream = Stream(self.data, pos + 1, self.end)
                        raw = [raw_stream.uv(), raw_stream.uv()]
                    values = self.parse_fields(kind, stream)
                is_end = event and event["code"] == 255
                if stream.pos - pos + 1 > 256 or (stream.pos < self.end and not is_end and
                                                       self.data[stream.pos] not in KINDS):
                    raise ValueError("帧边界错误")
            except (EOFError, ValueError, IndexError):
                stat["corrupt"] += 1
                self.main_valid = False
                pos += 1
                continue
            valid = True
            if kind == "I":
                valid = (self.last_iteration == -1 or
                         (self.last_iteration <= values[0] < self.last_iteration + 5000 and
                          self.last_time <= values[1] < self.last_time + 10000000))
                self.main_valid = valid
                self.previous = self.previous2 = values
            elif kind == "P":
                if self.main_valid and (values[0] > self.last_iteration + 5000 or
                                        values[1] > self.last_time + 10000000):
                    self.main_valid = False
                valid = self.main_valid
                if valid:
                    self.previous2, self.previous = self.previous, values
            elif kind == "G":
                valid = self.home_valid
            elif kind == "H":
                self.home_valid = True
            elif kind == "E":
                valid = event is not None
                if event and event["code"] == 14:
                    self.last_iteration, self.last_time = event["iteration"], event["time"]
            if valid and kind in "IP":
                self.last_iteration, self.last_time = values
            stat["valid" if valid else "desync"] += 1
            yield Frame(kind, pos, valid, values, raw, event)
            pos = stream.pos
            if event and event["code"] == 255:
                break


LIMIT = 8
PARSER_REVISION = "python-port/explorer-e179902df4e38f24d4b61f114bf856a196c995be"
LABELS = {
    "LEADING_P": "正文起始缺 I 帧，前导 P 帧不可独立解码",
    "BACKWARD_I": "I 帧时间或迭代号倒退，检查旧数据/乱序/会话混入",
    "LARGE_I_JUMP": "I 帧跳变超过 Explorer 连续性限制",
    "BACKWARD_VALID": "已解码正文时间或迭代号倒退，可能存在预测失步",
    "INVALID_MAIN_RUN": "连续主帧失步",
    "BAD_LOG_RATE": "Explorer 会提示 bad log rate",
    "CORRUPT_FRAMES": "损坏或截断帧",
    "NO_VALID_MAIN": "没有可解码主帧",
    "RAW_I_UNSUPPORTED": "此编码不支持独立检查 I 帧时间，常规解码仍执行",
    "COUNTER_WRAP": "32 位计数器回绕，不能直接判断为旧数据",
    "PARSE_ERROR": "解析失败",
    "UNSUPPORTED_FORMAT": "不支持此格式，不能给出完整检查结论",
}


def delta32(current, previous):
    if previous > 0xf0000000 and current < 0x10000000:
        return current + 0x100000000 - previous, True
    return current - previous, False


def analyze_log(data, start, end):
    report = dict(start=start, end=end, headerBytes=None, config={}, frames={}, findings={},
                  firstValid=None, lastValid=None, leadingP=0, validMain=0, rawI=0,
                  resumeEvents=0, logEnd=False)

    def add(code, detail):
        finding = report["findings"].setdefault(code, {"count": 0, "examples": []})
        finding["count"] += 1
        if len(finding["examples"]) < LIMIT:
            finding["examples"].append(detail)

    previous_i = previous_valid = invalid_run = None
    min_time, max_time, paused_us = math.inf, -math.inf, 0
    saw_i = False

    def finish_run():
        nonlocal invalid_run
        if invalid_run:
            add("INVALID_MAIN_RUN", invalid_run)
        invalid_run = None

    try:
        decoder = Decoder(data, start, end)
        headers = decoder.headers
        report["headerBytes"] = decoder.body_start - start
        config = report["config"] = dict(
            firmware=headers.get("Firmware revision"),
            looptimeUs=float(headers.get("looptime", "0")),
            pidDenom=int(headers.get("pid_process_denom", "1")),
            pNum=decoder.p_num, pDenom=decoder.p_denom, iInterval=decoder.i_interval)
        if config["looptimeUs"] > 0 and config["pidDenom"] > 0:
            gyro_hz = math.floor(1e6 / config["looptimeUs"] + 0.5)
            report["nominalHz"] = gyro_hz * decoder.p_num / decoder.p_denom / config["pidDenom"]
        else:
            report["nominalHz"] = None
        report["rawIInspection"] = decoder.raw_supported
        if not decoder.raw_supported:
            add("RAW_I_UNSUPPORTED", {"offset": start})
        try:
            for frame in decoder.frames():
                kind, offset = frame.kind, frame.offset
                if kind == "E" and frame.valid:
                    if frame.event["code"] == 255:
                        report["logEnd"] = True
                    if frame.event["code"] == 14:
                        report["resumeEvents"] += 1
                        if previous_valid:
                            paused_us += frame.event["time"] - previous_valid["time"]
                        previous_i = dict(offset=offset, iteration=frame.event["iteration"],
                                          time=frame.event["time"])
                        previous_valid = None
                if kind not in "IP":
                    continue
                if kind == "P" and not saw_i:
                    report["leadingP"] += 1
                if kind == "I":
                    saw_i = True
                    if frame.raw is not None:
                        current = dict(offset=offset, iteration=frame.raw[0], time=frame.raw[1])
                        report["rawI"] += 1
                        reference = previous_i
                        if previous_valid and (not previous_i or
                                               previous_valid["offset"] > previous_i["offset"]):
                            reference = previous_valid
                        if reference:
                            dt, wt = delta32(current["time"], reference["time"])
                            di, wi = delta32(current["iteration"], reference["iteration"])
                            detail = dict(current, previousOffset=reference["offset"],
                                          deltaTimeUs=dt, deltaIteration=di)
                            if wt or wi:
                                add("COUNTER_WRAP", detail)
                            if dt < 0 or di < 0:
                                add("BACKWARD_I", detail)
                            elif dt >= 10000000 or di >= 5000:
                                add("LARGE_I_JUMP", detail)
                        previous_i = current
                if not frame.valid:
                    if invalid_run is None:
                        invalid_run = dict(offset=offset, lastOffset=offset, frames=0)
                    invalid_run["lastOffset"] = offset
                    invalid_run["frames"] += 1
                    continue
                finish_run()
                current = dict(offset=offset, kind=kind, iteration=frame.values[0], time=frame.values[1])
                if previous_valid:
                    dt, _ = delta32(current["time"], previous_valid["time"])
                    di, _ = delta32(current["iteration"], previous_valid["iteration"])
                    if dt < 0 or di < 0:
                        add("BACKWARD_VALID", dict(current, previousOffset=previous_valid["offset"],
                                                   deltaTimeUs=dt, deltaIteration=di))
                report["validMain"] += 1
                if report["firstValid"] is None:
                    report["firstValid"] = current
                report["lastValid"] = current
                min_time = min(min_time, current["time"])
                max_time = max(max_time, current["time"])
                previous_valid = current
        finally:
            finish_run()
            report["frames"] = decoder.stats
        duration = max_time - min_time - paused_us if report["validMain"] else 0
        report["loggedTimeUs"] = duration
        rate = report["explorerHz"] = report["validMain"] * 1e6 / duration if duration > 0 else None
        nominal = report["nominalHz"]
        report["badLogRate"] = rate is not None and nominal is not None and abs(nominal - rate) / rate > 0.05
        if report["leadingP"]:
            add("LEADING_P", {"frames": report["leadingP"]})
        if not report["validMain"]:
            add("NO_VALID_MAIN", {"offset": start})
        if report["badLogRate"]:
            add("BAD_LOG_RATE", dict(nominalHz=nominal, explorerHz=rate))
        corrupt = sum(item["corrupt"] for item in report["frames"].values())
        if corrupt:
            add("CORRUPT_FRAMES", {"frames": corrupt})
    except (ValueError, EOFError, KeyError, IndexError) as error:
        report["error"] = str(error)
        code = "UNSUPPORTED_FORMAT" if isinstance(error, UnsupportedFormat) else "PARSE_ERROR"
        add(code, {"offset": start, "message": str(error)})
    return report


def analyze_buffer(data, filename):
    report = dict(file=str(filename), bytes=len(data), sha256=hashlib.sha256(data).hexdigest(), logs=[])
    starts = []
    pos = data.find(MARKER)
    while pos != -1:
        starts.append(pos)
        pos = data.find(MARKER, pos + len(MARKER))
    report["prefixBytes"] = starts[0] if starts else len(data)
    for start, end in zip(starts, starts[1:] + [len(data)]):
        report["logs"].append(analyze_log(data, start, end))
    if not starts:
        report["error"] = "未找到标准 Blackbox 文件头"
    return report


def print_text(report):
    print(f"\n{report['file']} ({report.get('bytes', '?')} bytes)")
    if report.get("error"):
        print(f"  错误：{report['error']}")
    if report.get("prefixBytes") and report.get("logs"):
        print(f"  文件头前有 {report['prefixBytes']} 字节")
    for index, log in enumerate(report.get("logs", []), 1):
        def hz(value):
            return "未知" if value is None else f"{value:.3f}"
        print(f"  日志 {index}：offset={log['start']}..{log['end']}，头={log['headerBytes']} bytes")
        print(f"  头声明={hz(log.get('nominalHz'))} Hz，Explorer={hz(log.get('explorerHz'))} Hz")
        print(f"  有效主帧={log['validMain']}，有效时长={log.get('loggedTimeUs', 0) / 1e6:.6f} s")
        counts = " ".join(f"{k}={v['valid']}/{v['desync']}/{v['corrupt']}" for k, v in log["frames"].items())
        print(f"  帧(有效/失步/损坏)：{counts or '无'}")
        for code, finding in log["findings"].items():
            print(f"  {code} ×{finding['count']}：{LABELS[code]}")
            for example in finding["examples"]:
                print("    " + json.dumps(example, ensure_ascii=False))
        if not log["findings"]:
            print("  未发现上述异常")
        if not log["logEnd"]:
            print("  未见结束标记（分段文件或未正常停止均可能）")


def main(argv=None):
    parser = argparse.ArgumentParser(description="只读检查 BBL：速率、时间、迭代号、失步及损坏")
    parser.add_argument("files", nargs="+", metavar="FILE.bbl")
    parser.add_argument("--json", action="store_true", help="输出 JSON")
    args = parser.parse_args(argv)
    reports, exit_code = [], 0
    for filename in args.files:
        file = Path(filename).resolve()
        try:
            report = analyze_buffer(file.read_bytes(), file)
            if report.get("error") or report["prefixBytes"] or any(log["findings"] for log in report["logs"]):
                exit_code = max(exit_code, 1)
        except OSError as error:
            report = dict(file=str(file), error=str(error))
            exit_code = 2
        reports.append(report)
    if args.json:
        print(json.dumps(dict(parserRevision=PARSER_REVISION, reports=reports),
                         ensure_ascii=False, indent=2, allow_nan=False))
    else:
        for report in reports:
            print_text(report)
        print("\n频率采用 Explorer 公式；文件过短或大量失步会使结果失真。")
        print("BBL 不含 SPI 序号，不能精确统计无线丢包或确定故障位于 FC/VTX/VRX。")
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
