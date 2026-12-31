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


def recording(*, camera_offset=0, skip=(), gravity=9.81, spin=0.0, shake=0.0, frozen=(), end=True, cams=2,
              exposure=0.01, focal=4., levels=256):
    data = io.BytesIO()
    writer = SensorStreamWriter(data)
    for cam in range(cams):
        writer.camera(cam, 4, 2, {"k": [focal, focal, 2., 1.], "d": [0.] * 4}, 0., f"cam{cam}")
    for tick in range(3600):
        if tick % 3 == 0 and tick not in skip:
            writer.imu(1 + tick / 600, (spin, 0., 0.), (shake * math.sin(tick), 0., gravity))
        if tick % 20 == 0:
            for cam in range(cams):
                pixels = np.full((2, 4), 0 if cam in frozen else tick // 20 % levels, dtype=np.uint8)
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


@pytest.mark.parametrize("exposure, smear, levels, note", [
    (0.032, "14 px", 256, "a dim room"), (0.008, "4 px", 256, None), (0.008, "4 px", 50, "lift the cap")])
def test_poor_light_is_a_note_not_a_failure(capsys, exposure, smear, levels, note):
    assert check.check_camera(recording(exposure=exposure, focal=426.8, levels=levels)) == []
    out = capsys.readouterr().out
    assert "brightness" in out and smear in out
    assert ("note:" in out) == bool(note) and (note or "") in out


def test_truncated_recording():
    with pytest.raises(EOFError):
        check.check_camera(recording(end=False))


def result(xyz, *, seen=None, hz=30, end=True, drop=(), noise=0.4):
    """An OVVR stream of these estimated positions. The images come from the
    path the camera really took (seen; default: the same one)."""
    out = [b"OVVR" + struct.pack("<I", 1)]
    rng = np.random.default_rng(1)
    points = rng.uniform((-2, -2, 1.5), (2, 2, 4), (40, 3))
    for i, p in enumerate(xyz):
        if i in drop:
            continue
        t = 1 + i / hz
        view = points - np.asarray((xyz if seen is None else seen)[i]) * (1, 1, 0)
        uv = 427 * view[:, :2] / view[:, 2:] + rng.normal(0, noise, (40, 2))
        out.append(b"T" + struct.pack("<dII", t, 0, 40) + b"".join(struct.pack("<Iff", n, *p) for n, p in enumerate(uv)))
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
    assert ["ended" in p for p in check.check_run(result(xyz, seen=loop()))] == [True]
    assert check.check_run(result(xyz), "line") == []


def test_drift_during_the_hold():
    xyz = loop()
    xyz[-45:, 1] += .2 * np.sin(np.linspace(0, np.pi, 45))  # back in place at the very end
    assert any("last 2 s" in p for p in check.check_run(result(xyz, seen=loop())))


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
    drifted = rest.copy()
    drifted[:, 0] = np.linspace(0, .5, 600)
    assert any("at rest" in p for p in check.check_run(result(drifted, seen=rest), "still"))


def startup(wait, shake):
    """The estimator starts on the first jolt; the camera is then held still for
    `wait` seconds, shaken for `shake` seconds and set down 20 cm away."""
    n = int(30 * shake)
    held = [(.002 * math.sin(i / 9), 0, 0) for i in range(int(30 * wait))]
    return held + [(.2 * i / n + .12 * math.sin(i / 2), .08 * math.sin(i / 3), 0) for i in range(n)]


# First session on a real D455, 28 December 2026: both runs held to centimetres,
# and both were failed for the shake. The second shake ended over 8 s in.
@pytest.mark.parametrize("wait, shake", [(.7, 3), (5.5, 4), (12, 3)])
def test_startup_is_not_drift(wait, shake):
    before = startup(wait, shake)
    rest = [(.2, 0, 0)] * 500
    settling = [(.2 + .03 * math.exp(-i / 180), 0, 0) for i in range(500)]
    assert check.check_run(result(before + settling, seen=before + rest), "still") == []
    for drift in ([(.2 + .02 * i / 30, 0, 0) for i in range(500)],       # 2 cm/s
                  [(.2 + .5 * i / 30, 0, 0) for i in range(500)],        # 50 cm/s
                  [(.2 if i < 300 else .4, 0, 0) for i in range(500)]):  # one jump
        found = check.check_run(result(before + drift, seen=before + rest), "still")
        assert any("while at rest" in p for p in found)


def test_picking_it_up_at_the_end_is_not_drift():
    path = startup(1, 2) + [(.2, 0, 0)] * 400 + [(.2 + .02 * i, 0, 0) for i in range(60)]
    assert check.check_run(result(path), "still") == []


def test_still_needs_a_rest():
    assert any("only" in p for p in check.check_run(result(startup(1, 3) + [(.2, 0, 0)] * 100), "still"))


@pytest.mark.parametrize("wait, shake", [(.7, 3), (5.5, 4)])
def test_loop_is_measured_from_the_mark(wait, shake):
    lap = loop()[60:] + [.6, 0, 0]  # set down on the mark, 60 cm from where it was first held
    path = np.array([*startup(wait, shake), *lap])
    assert check.check_run(result(path)) == []
    path[-90:, 1] += .6
    assert any("ended" in p for p in check.check_run(result(path)))


def test_short_loop_does_not_start_at_its_end():
    lap = loop(radius=.4)[60:]
    assert check.check_run(result([*startup(1, 2), *(lap + [.2, 0, 0])])) == []


def test_without_a_rest_it_says_so(capsys):
    lap = loop()[90:]  # already walking
    check.check_run(result(lap))
    assert "never seen at rest" in capsys.readouterr().out


def walk(*stops, rest=60, speed=1.0):
    """Straight legs between these stops, at rest on each."""
    path = [np.repeat([stops[0]], rest, axis=0)]
    for a, b in zip(np.array(stops, float), np.array(stops[1:], float)):
        n = int(30 * np.linalg.norm(b - a) / speed)
        path += [a + (b - a) * np.linspace(0, 1, n)[:, None], np.repeat([b], rest, axis=0)]
    return np.concatenate(path)


@pytest.mark.parametrize("scale, verdict", [(1, None), (1.03, None), (1.08, "too long"), (.9, "too short")])
def test_distance_against_the_tape(capsys, scale, verdict):
    line = walk((0, 0, 0), (6, 0, 0))
    around = walk((0, 0, 0), (0, 4, 0), (6, 4, 0), (6, 0, 0), (0, 0, 0))  # stops at every corner
    for path, mode, taped in ((line, "line", 6), (around, "loop", math.hypot(6, 4))):
        found = check.check_run(result(path * scale, seen=path), mode, taped)
        assert [verdict in p for p in found] == ([True] if verdict else []), found
        assert "taped" in capsys.readouterr().out


def test_a_loop_without_a_stop_has_no_distance():
    assert any("second mark" in p for p in check.check_run(result(loop()), "loop", 6))
