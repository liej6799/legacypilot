#!/usr/bin/env python3
"""Run the host logger and verify its output against the stock cereal schema."""

import argparse
import json
import subprocess
import tempfile
from pathlib import Path

import capnp

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    args = parser.parse_args()
    cereal = capnp.load(str(ROOT / "cereal/log.capnp"))

    with tempfile.TemporaryDirectory() as temp:
        root = Path(temp)
        subprocess.run([args.executable.resolve(), root], check=True, timeout=10)
        segments = sorted(path for path in (root / "routes").iterdir() if path.is_dir())
        assert len(segments) == 2, segments
        assert not list((root / "routes").glob("*/*.lock"))
        files = sorted((root / "log").glob("swaglog.*"))
        assert [path.name for path in files] == ["swaglog.0000000002", "swaglog.0000000003"]
        persisted = [json.loads(path.read_text()) for path in files]
        error_text = 'error with "quotes"\nand a newline'
        assert [record["msg$s"] for record in persisted] == ["warn", error_text]
        assert [record["levelnum"] for record in persisted] == [30, 40]
        for index, segment in enumerate(segments):
            video = (segment / "fcamera.hevc").read_bytes()
            parameter_sets = b"\x00\x00\x00\x01\x40\x01"
            assert video.startswith(parameter_sets)
            frames = [0, 1, 2] if index == 0 else [5, 6]
            expected_video = parameter_sets + b"".join(
                b"\x00\x00\x00\x01" + bytes((0x26 if frame == frames[0] else 0x02, frame))
                for frame in frames
            )
            assert video == expected_video, video
            for stream in ("rlog", "qlog"):
                raw = (segment / stream).read_bytes()
                events = list(cereal.Event.read_multiple_bytes(raw))
                assert events[0].which() == "initData"
                assert str(events[1].sentinel.type) == ("startOfRoute" if index == 0 else "startOfSegment")
                assert str(events[-1].sentinel.type) == ("endOfSegment" if index == 0 else "endOfRoute")

                indices = [event.roadEncodeIdx for event in events if event.which() == "roadEncodeIdx"]
                assert [(entry.segmentNum, entry.segmentId, entry.frameId) for entry in indices] == [
                    (index, i, 100 + frame) for i, frame in enumerate(frames)
                ]
                assert [entry.encodeId for entry in indices] == ([0, 1, 2] if index == 0 else [3, 4])

                if index == 0:
                    can = next(event.can[0] for event in events if event.which() == "can")
                    assert (can.address, can.dat) == (0x321, b"\xab\xcd\xef")
                    speeds = [event.carState.vEgo for event in events if event.which() == "carState"]
                    assert speeds == (list(range(12)) if stream == "rlog" else [0, 10]), speeds
                    logs = [event.androidLog for event in events if event.which() == "androidLog"]
                    route_messages = [json.loads(event.logMessage) for event in events if event.which() == "logMessage"]
                    errors = [json.loads(event.errorLogMessage) for event in events if event.which() == "errorLogMessage"]
                    assert [(record["name"], record["msg"]) for record in errors] == [("LP_TEST", error_text)]
                    if stream == "rlog":
                        assert len(logs) == 1
                        assert (logs[0].pid, logs[0].tid, logs[0].tag, logs[0].message) == (17, 19, "TEST", "hello")
                        assert [record["msg"] for record in route_messages] == ["debug", "info", "warn", error_text]
                    else:
                        assert not logs
                        assert not route_messages

    print("Stock cereal decoded telemetry, diagnostics and video indices. HEVC segment boundaries and indices matched.")


if __name__ == "__main__":
    main()
