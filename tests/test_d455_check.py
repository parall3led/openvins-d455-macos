"""d455_check against streams with known faults. No camera needed."""
import importlib.machinery
import importlib.util
import io
import math
import os
from pathlib import Path
import struct
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(os.environ["UPSTREAM_DIR"]) / "zstudio/src"))
from zstudio.stream import SensorStreamWriter  # noqa: E402

tool = Path(__file__).resolve().parents[1] / "d455_ovss_producer/d455_check"
loader = importlib.machinery.SourceFileLoader("d455_check", str(tool))
check = importlib.util.module_from_spec(importlib.util.spec_from_loader("d455_check", loader))
sys.dont_write_bytecode = True
loader.exec_module(check)


def recording(*, camera_offset=0, skip=(), gravity=9.81, spin=0.0, shake=0.0, frozen=(), end=True, cams=2, exposure=0.01, focal=4.):
    data = io.BytesIO()
    writer = SensorStreamWriter(data)
    for cam in range(cams):
        writer.camera(cam, 4, 2, {"k": [focal, focal, 2., 1.], "d": [0.] * 4}, 0., f"cam{cam}")
    for tick in range(3600):
        if tick % 3 == 0 and tick not in skip:
            writer.imu(1 + tick / 600, (spin, 0., 0.), (shake * math.sin(tick), 0., gravity))
        if tick % 20 == 0:
            for cam in range(cams):
                pixels = np.full((2, 4), 0 if cam in frozen else tick // 20, dtype=np.uint8)
                writer.frame(cam, 1 + tick / 600 + camera_offset, exposure, pixels)
    if end:
        writer.end()
    data.seek(0)
    return data


def test_camera_at_rest_passes():
    assert check.check_camera(recording()) == []


@pytest.mark.parametrize("fault, expected", [
    ({"camera_offset": 100}, "different clocks"),
    ({"skip": range(600, 630)}, "IMU: a 5"),
    ({"spin": 1.0}, "gyro"),
    ({"shake": 2.0}, "varies"),
    ({"gravity": 0.0}, "gravity"),
    ({"gravity": math.nan}, "gravity"),
    ({"frozen": (1,)}, "cam1: every image is identical"),
    ({"cams": 0}, "no camera"),
])
def test_camera_faults(fault, expected):
    assert any(expected in p for p in check.check_camera(recording(**fault)))


@pytest.mark.parametrize("exposure, smear, warned", [(0.032, "14 px", True), (0.008, "4 px", False)])
def test_long_exposure_is_a_note_not_a_failure(capsys, exposure, smear, warned):
    assert check.check_camera(recording(exposure=exposure, focal=426.8)) == []
    out = capsys.readouterr().out
    assert smear in out and ("too long for walking" in out) == warned


def test_truncated_recording():
    with pytest.raises(EOFError):
        check.check_camera(recording(end=False))


def result(xyz, *, hz=30, end=True, drop=()):
    """An OVVR stream of these positions."""
    out = [b"OVVR" + struct.pack("<I", 1)]
    for i, p in enumerate(xyz):
        if i in drop:
            continue
        t = 1 + i / hz
        out.append(b"T" + struct.pack("<dII", t, 0, 1) + struct.pack("<Iff", 7, 1., 2.))
        out.append(b"S" + struct.pack("<d4d3d3d3d3d3d3dB", t, 0, 0, 0, 1, *p, *[0.] * 12, .01, .01, .01, 1)
                   + struct.pack("<4d3dd", 0, 0, 0, 1, 0, 0, 0, 0) + struct.pack("<dBII", .004, 1, 20, 5))
    out.append(b"P" + struct.pack("<dI", 1., 1) + bytes(13) + b"M" + struct.pack("<BI", 0, 2) + b"ok")
    if end:
        out.append(b"E\x01")
    return io.BytesIO(b"".join(out))


def loop(radius=3.0):
    """A shake, a settle, one lap in 20 s, and 3 s held at the end."""
    shake = [(.1 * math.sin(i), 0, 0) for i in range(30)]
    angle = [0.] * 60 + list(np.linspace(0, 2 * math.pi, 600)) + [2 * math.pi] * 90
    return np.array(shake + [(radius * math.sin(a), radius * (1 - math.cos(a)), 0) for a in angle])


def test_good_loop_passes():
    assert check.check_run(result(loop())) == []


def test_drift_fails_the_return():
    xyz = loop()
    xyz[:, 0] += np.minimum(np.linspace(0, 1.2, len(xyz)), 1.0)  # levels off before the hold
    assert ["ended" in p for p in check.check_run(result(xyz))] == [True]
    assert check.check_run(result(xyz), "line") == []


def test_drift_during_the_hold():
    xyz = loop()
    xyz[-45:, 1] += .2 * np.sin(np.linspace(0, np.pi, 45))  # back in place at the very end
    assert any("last 2 s" in p for p in check.check_run(result(xyz)))


def test_runaway():
    xyz = loop()
    xyz[400:, 2] += np.arange(len(xyz) - 400) * .2
    assert any("ran away" in p for p in check.check_run(result(xyz)))


def test_interrupted_incomplete_and_empty():
    assert any("interrupted" in p for p in check.check_run(result(loop(), drop=range(300, 330))))
    assert any("incomplete" in p for p in check.check_run(result(loop(), end=False)))
    assert any("never started" in p for p in check.check_run(result([])))


def test_still():
    rest = np.zeros((600, 3))
    assert check.check_run(result(rest), "still") == []
    assert any("--still" in p for p in check.check_run(result(rest)))
    rest[:, 0] = np.linspace(0, .5, 600)
    assert any("at rest" in p for p in check.check_run(result(rest), "still"))


def startup():
    """The estimator starts on the first jolt: 0.7 s nearly still, then 3 s of
    shaking, then the camera is set down 30 cm away."""
    still = [(.005 * i / 21, 0, 0) for i in range(21)]
    shake = [(.3 * i / 90 + .12 * math.sin(i / 2), .08 * math.sin(i / 3), 0) for i in range(90)]
    return still + shake


def test_startup_is_not_drift():
    # First session on a real D455, 28 December 2026: failed with "drifted 0.43 m".
    rest = [(.3 + .03 * math.exp(-i / 180), 0, 0) for i in range(1000)]
    assert check.check_run(result(startup() + rest), "still") == []
    drifting = [(.3 + .02 * i / 30, 0, 0) for i in range(1000)]
    assert any("at rest" in p for p in check.check_run(result(startup() + drifting), "still"))
    assert any("leave it" in p for p in check.check_run(result(startup() + rest[:200]), "still"))


def test_loop_is_measured_from_the_mark():
    lap = loop()[60:] + [.6, 0, 0]  # set down on the mark, 60 cm from where it was shaken
    assert check.check_run(result([*startup(), *lap])) == []
