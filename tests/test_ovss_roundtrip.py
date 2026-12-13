"""Hardware-independent OVSS v1 contract tests against pinned upstream."""
import io
import math
import os
import struct
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(os.environ["UPSTREAM_DIR"]) / "zstudio/src"))
from zstudio.stream import SensorStreamWriter, read_sensor_stream


def fixture():
    buf = io.BytesIO()
    writer = SensorStreamWriter(buf)
    for cam in range(2):
        writer.camera(cam, 8, 6, {"k": [386.5, 386.5, 4, 3],
                                  "d": [0., 0., 0., 0.]}, 0., f"cam{cam}")
    pixels = np.arange(48, dtype=np.uint8).reshape(6, 8)
    for i in range(21):
        t = 1.0 + i / 200
        writer.imu(t, (0.1, -0.2, 0.3), (0., 0., 9.81))
        if i % 10 == 0:
            for cam in range(2):
                writer.frame(cam, t, 0.01, pixels + cam, sync_ns=i)
    writer.end()
    return buf.getvalue(), pixels


def test_roundtrip():
    raw, pixels = fixture()
    assert raw[:8] == b"OVSS" + struct.pack("<I", 1)
    records = list(read_sensor_stream(io.BytesIO(raw)))
    assert [v["cam"] for k, v in records if k == "camera"] == [0, 1]
    imu = [v for k, v in records if k == "imu"]
    assert len(imu) == 21
    np.testing.assert_allclose(np.diff([v[0] for v in imu]), 0.005)
    np.testing.assert_allclose(imu[0][1:7], [0.1, -0.2, 0.3, 0, 0, 9.81])
    assert math.isnan(imu[0][7])
    frames = [v for k, v in records if k == "frame"]
    assert len(frames) == 6
    for i in range(0, len(frames), 2):
        a, b = frames[i:i+2]
        assert (a["cam"], b["cam"]) == (0, 1)
        assert a["t"] == b["t"]
        assert a["sync_ns"] == b["sync_ns"]
        assert math.isclose(a["exposure_s"], 0.01, rel_tol=1e-6)
        np.testing.assert_array_equal(a["pixels"], pixels)
        np.testing.assert_array_equal(b["pixels"], pixels + 1)
    times = [v[0] if k == "imu" else v["t"] for k, v in records
             if k in ("imu", "frame")]
    assert times == sorted(times)
    assert records[-1] == ("end", None)


@pytest.mark.parametrize("cut", [0, 4, 8, -2, -1])
def test_truncation(cut):
    raw, _ = fixture()
    with pytest.raises(EOFError):
        list(read_sensor_stream(io.BytesIO(raw[:cut])))


@pytest.mark.parametrize("header", [b"FAIL" + struct.pack("<I", 1),
                                     b"OVSS" + struct.pack("<I", 2)])
def test_invalid_header(header):
    with pytest.raises(ValueError):
        list(read_sensor_stream(io.BytesIO(header)))


def test_unknown_record():
    with pytest.raises(ValueError):
        list(read_sensor_stream(io.BytesIO(b"OVSS" + struct.pack("<I", 1) + b"X")))
