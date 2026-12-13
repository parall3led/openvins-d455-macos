"""Wire-format sanity check for OVSS v1.

Writes a tiny stream (header, 1 camera, 1 IMU sample, 1 frame, end) with
the upstream zstudio writer, reads it back with the upstream reader, and
asserts the records survive byte-for-byte. Runs with just numpy; no Qt,
no ROS, no hardware.
"""
from __future__ import annotations

import io
import math
import os
import sys

import numpy as np


UPSTREAM = os.environ.get("UPSTREAM_DIR", os.path.join(os.path.dirname(__file__), "..", "upstream"))
sys.path.insert(0, os.path.join(UPSTREAM, "zstudio", "src"))

from zstudio.stream import SensorStreamWriter, read_sensor_stream  # noqa: E402


def test_roundtrip() -> None:
    buf = io.BytesIO()
    writer = SensorStreamWriter(buf)

    writer.camera(
        cam=0,
        width=640,
        height=480,
        fx=386.5,
        fy=386.5,
        cx=320.0,
        cy=240.0,
        distortion=[0.0, 0.0, 0.0, 0.0],
        model=0,
        readout_s=0.0,
        name="cam0",
    )
    writer.imu(0.123, (0.1, -0.2, 0.3), (0.0, 0.0, 9.81))
    pixels = np.arange(640 * 480, dtype=np.uint8).reshape(480, 640) % 256
    writer.frame(cam=0, t=0.200, exposure_s=0.01, sync_ns=-1, pixels=pixels)
    writer.end()

    buf.seek(0)
    records = list(read_sensor_stream(buf))
    kinds = [kind for kind, _ in records]
    assert kinds == ["camera", "imu", "frame", "end"], kinds

    _, cam = records[0]
    assert int(cam["cam"]) == 0
    assert int(cam["width"]) == 640 and int(cam["height"]) == 480
    assert math.isclose(float(cam["k"][0]), 386.5)

    _, imu = records[1]
    t, wx, wy, wz, ax, ay, az, temp = imu
    assert math.isclose(t, 0.123)
    assert math.isclose(wx, 0.1) and math.isclose(wy, -0.2) and math.isclose(wz, 0.3)
    assert math.isclose(az, 9.81)

    _, frame = records[2]
    assert int(frame["cam"]) == 0
    assert math.isclose(float(frame["t"]), 0.200)
    assert np.array_equal(np.asarray(frame["pixels"]), pixels)


if __name__ == "__main__":
    test_roundtrip()
    print("ok")
