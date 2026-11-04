# SPDX-License-Identifier: GPL-3.0-or-later
import contextlib
import hashlib
import io
import json
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from analyze_bbl import Stream, analyze_buffer, delta32, main

HEADER = ("\n".join([
    "H Product:Blackbox flight data recorder by Nicholas Sherlock",
    "H Data version:2", "H Firmware type:Betaflight",
    "H Firmware revision:Betaflight 4.5.0", "H I interval:4", "H P interval:4",
    "H looptime:1000", "H pid_process_denom:1",
    "H Field I name:loopIteration,time", "H Field I signed:0,0",
    "H Field I predictor:0,0", "H Field I encoding:1,1",
    "H Field P predictor:6,2", "H Field P encoding:9,0", "",
])).encode()


def uv(value):
    result = bytearray()
    while True:
        low = value & 127
        value >>= 7
        result.append(low | (128 if value else 0))
        if not value:
            return bytes(result)


def iframe(iteration, time):
    return b"I" + uv(iteration) + uv(time)


def sequence(first=0, count=100, base=1000000):
    return b"".join(iframe(first + index * 4, base + index * 4000) for index in range(count))


def analyze(*parts):
    return analyze_buffer(b"".join(parts), "synthetic.bbl")


class AnalyzerTests(unittest.TestCase):
    def test_healthy_and_numeric_p_interval(self):
        log = analyze(HEADER, sequence())["logs"][0]
        self.assertEqual(log["validMain"], 100)
        self.assertEqual(log["nominalHz"], 250)
        self.assertEqual(log["loggedTimeUs"], 396000)
        self.assertEqual(log["rawI"], 100)
        self.assertEqual(log["headerBytes"], len(HEADER))
        self.assertEqual(log["findings"], {})

    def test_backward_raw_i_after_decoder_rejects_it(self):
        log = analyze(HEADER, sequence(1000), sequence())["logs"][0]
        self.assertEqual(log["findings"]["BACKWARD_I"]["count"], 1)
        example = log["findings"]["BACKWARD_I"]["examples"][0]
        self.assertEqual(example["deltaIteration"], -1396)
        self.assertEqual(example["deltaTimeUs"], -396000)
        self.assertEqual(log["rawI"], 200)
        self.assertIn("INVALID_MAIN_RUN", log["findings"])

    def test_forward_jump_and_orphan_p(self):
        log = analyze(HEADER, b"P\0P\0", sequence(), sequence(20000, 100, 45000000))["logs"][0]
        self.assertEqual(log["leadingP"], 2)
        self.assertEqual(log["findings"]["LARGE_I_JUMP"]["count"], 1)

    def test_independent_sessions_and_absolute_offsets(self):
        first = HEADER + sequence(1000)
        result = analyze(first, HEADER, sequence())
        self.assertEqual(len(result["logs"]), 2)
        second = result["logs"][1]
        self.assertEqual(second["start"], len(first))
        self.assertEqual(second["firstValid"]["offset"], len(first) + len(HEADER))
        self.assertEqual(second["findings"], {})

    def test_resume_is_not_an_abnormal_gap(self):
        resume = b"E\x0e" + uv(20000) + uv(45000000)
        log = analyze(HEADER, sequence(), resume, sequence(20000, 100, 45000000))["logs"][0]
        self.assertEqual(log["resumeEvents"], 1)
        self.assertEqual(log["validMain"], 200)
        self.assertEqual(log["loggedTimeUs"], 792000)
        self.assertEqual(log["findings"], {})

    def test_missing_malformed_empty_and_truncated(self):
        self.assertIn("error", analyze(b"garbage"))
        self.assertIn("PARSE_ERROR", analyze(HEADER[:100])["logs"][0]["findings"])
        self.assertIn("NO_VALID_MAIN", analyze(HEADER)["logs"][0]["findings"])
        log = analyze(HEADER, sequence(), b"I\x80")["logs"][0]
        self.assertIn("CORRUPT_FRAMES", log["findings"])

    def test_counter_wrap_is_not_reported_as_old_data(self):
        self.assertEqual(delta32(20, 0xfffffff0), (36, True))
        self.assertEqual(delta32(100, 200), (-100, False))
        log = analyze(HEADER, iframe(0, 0xfffffff0), iframe(4, 20))["logs"][0]
        self.assertIn("COUNTER_WRAP", log["findings"])
        self.assertNotIn("BACKWARD_I", log["findings"])

    def test_unsupported_encoding_and_raw_inspection(self):
        different = HEADER.replace(b"H Field I encoding:1,1", b"H Field I encoding:0,0")
        log = analyze(different, sequence())["logs"][0]
        self.assertFalse(log["rawIInspection"])
        self.assertIn("RAW_I_UNSUPPORTED", log["findings"])
        different = HEADER.replace(b"H Field I encoding:1,1", b"H Field I encoding:2,2")
        log = analyze(different, sequence())["logs"][0]
        self.assertIn("UNSUPPORTED_FORMAT", log["findings"])

    def test_p_time_prediction_and_iteration_downsampling(self):
        header = HEADER.replace(b"H I interval:4", b"H I interval:32")
        # First P time residual is 4000; the next one follows the previous slope.
        log = analyze(header, iframe(0, 1000000), b"P" + uv(8000), b"P\0")["logs"][0]
        self.assertEqual(log["lastValid"]["iteration"], 8)
        self.assertEqual(log["lastValid"]["time"], 1008000)
        self.assertEqual(log["validMain"], 3)

    def test_events_and_auxiliary_frame_boundaries(self):
        extra = (b"H Field S name:test\nH Field S predictor:0\nH Field S encoding:1\n"
                 b"H Field H name:GPS_home[0],GPS_home[1]\nH Field H predictor:0,0\n"
                 b"H Field H encoding:0,0\nH Field G name:time\nH Field G predictor:10\n"
                 b"H Field G encoding:1\n")
        body = iframe(0, 1000000) + b"S\1H\0\0G\1E\x0f\0E\xffEnd of log\0"
        log = analyze(HEADER, extra, body)["logs"][0]
        self.assertTrue(log["logEnd"])
        self.assertEqual(log["frames"]["E"]["valid"], 2)
        for kind in "SGH":
            self.assertEqual(log["frames"][kind]["valid"], 1)

    def test_group_codecs(self):
        cases = [
            (b"\x1b", "tag3", [], [1, -2, -1]),
            (b"\x4f\x27", "tag3", [], [-1, 2, 7]),
            (b"\x81\x3f\x20", "tag3", [], [1, -1, -32]),
            (b"\xc0\xff\x80\x7f", "tag3", [], [-1, -128, 127]),
            (b"\x4f\x27", "tag3", [True], [7, -14, 7]),
            (b"\x81\xff\x80", "tag3", [True], [7, -1, 0]),
            (b"\x01\x2f", "tag4", [1], [-1, 2, 0, 0]),
            (b"\x39\xf8\x01\x23\x40", "tag4", [2], [-1, -128, 4660, 0]),
        ]
        for data, method, args, expected in cases:
            with self.subTest(data=data, method=method, args=args):
                stream = Stream(data, 0, len(data))
                self.assertEqual(getattr(stream, method)(*args), expected)
                self.assertEqual(stream.pos, len(data))

    def test_shared_single_file_without_site_packages(self):
        with tempfile.TemporaryDirectory() as directory:
            script = Path(directory) / "analyze_bbl.py"
            shutil.copyfile(Path(__file__).with_name("analyze_bbl.py"), script)
            file = Path(directory) / "sample.bbl"
            file.write_bytes(HEADER + sequence())
            result = subprocess.run(
                [sys.executable, "-I", "-S", str(script), "--json", str(file)],
                cwd=directory, capture_output=True, text=True, check=False)
            self.assertEqual(result.returncode, 0, result.stderr)
            log = json.loads(result.stdout)["reports"][0]["logs"][0]
            self.assertEqual(log["validMain"], 100)
            self.assertEqual(log["findings"], {})

    def test_cli_json_exit_codes_and_original_file_unchanged(self):
        with tempfile.TemporaryDirectory() as directory:
            file = Path(directory) / "sample.bbl"
            file.write_bytes(HEADER + sequence())
            before = hashlib.sha256(file.read_bytes()).digest()
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                status = main(["--json", str(file)])
            self.assertEqual(status, 0)
            self.assertEqual(json.loads(output.getvalue())["reports"][0]["logs"][0]["validMain"], 100)
            self.assertEqual(hashlib.sha256(file.read_bytes()).digest(), before)
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                status = main(["--json", str(file) + ".missing"])
            self.assertEqual(status, 2)
            self.assertIn("error", json.loads(output.getvalue())["reports"][0])


if __name__ == "__main__":
    unittest.main()
