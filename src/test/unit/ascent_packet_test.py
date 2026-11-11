#!/usr/bin/env python3
"""Build actual firmware encoder/driver fixtures and optionally check with Explorer.

python3 src/test/unit/ascent_packet_test.py --output /tmp/ascent-packets
node src/test/unit/ascent_packet_decode.mjs /tmp/ascent-packets /tmp/explorer-parser.mjs
"""
import argparse
import os
import pathlib
import re
import subprocess
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[3]
UNIT = pathlib.Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=pathlib.Path)
    parser.add_argument("--build-driver", type=pathlib.Path)
    args = parser.parse_args()
    if not args.output and not args.build_driver:
        parser.error("--output or --build-driver is required")
    with tempfile.TemporaryDirectory(prefix="ascent-packet-build-") as directory:
        temp = pathlib.Path(directory)
        source = ROOT / "src/main/drivers/ascent.c"
        for name in re.findall(r'^#include "([^"]+)"', source.read_text(), re.M):
            path = temp / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(f'#include "{UNIT / "ascent_test_stubs.h"}"\n')
        obj = args.build_driver.resolve() if args.build_driver else temp / "ascent_driver_fixture.o"
        obj.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-g", "-I", str(temp),
                        "-c", str(UNIT / "ascent_driver_fixture.c"), "-o", str(obj)], check=True)
    if args.output:
        output = args.output.resolve()
        output.mkdir(parents=True, exist_ok=True)
        subprocess.run(["make", "-C", str(ROOT / "src/test"), "test_blackbox_ascent_unittest", "-j4",
                        "EXEC_OPTS=--gtest_filter=BlackboxAscentIntegration.*"],
                       env={**os.environ, "ASCENT_TEST_OUTPUT": str(output)}, check=True)


if __name__ == "__main__":
    main()
