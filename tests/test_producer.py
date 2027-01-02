"""The camera program itself, on a librealsense software device (fake_camera.cpp).
Needs librealsense: check.sh builds it on a Mac and sets FAKE_CAMERA_PROGRAM."""
import io
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, str(Path(os.environ["UPSTREAM_DIR"]) / "zstudio/src"))
from zstudio.stream import read_sensor_stream  # noqa: E402

PROGRAM = os.environ.get("FAKE_CAMERA_PROGRAM")
pytestmark = pytest.mark.skipif(not PROGRAM, reason="needs librealsense; check.sh builds it on a Mac")


def run(*options, camera="d455"):
    return subprocess.run([PROGRAM, *options], capture_output=True, timeout=60, env=dict(os.environ, FAKE_CAMERA=camera))


def records(result, kind):
    return [value for name, value in read_sensor_stream(io.BytesIO(result.stdout)) if name == kind]


def test_stereo_stream():
    result = run("--stereo", "--imu-frame", "frd", "--seconds", "2")
    assert result.returncode == 0, result.stderr.decode()
    left, right = records(result, "camera")
    assert (left["name"], right["name"]) == ("d455_ir_left", "d455_ir_right")
    assert left["k"] == [425.75, 425.5, 423.5, 241.25] and left["d"] == [0] * 4 and left["model"] == 0
    frames = records(result, "frame")
    pairs = list(zip(frames[::2], frames[1::2]))
    assert len(pairs) > 30
    first = round((pairs[0][0]["t"] - 0.996) * 30)
    for n, (a, b) in enumerate(pairs, first):
        assert (a["cam"], b["cam"]) == (0, 1) and a["sync_ns"] == b["sync_ns"] and a["t"] == b["t"]
        assert a["t"] == pytest.approx(1 + n / 30 - 0.004, abs=2e-6)  # mid-exposure; the camera counts in microseconds
        assert a["exposure_s"] == pytest.approx(0.008)
        assert np.all(a["pixels"] == n % 10) and np.all(b["pixels"] == 10 + n % 10)
    imu = np.array(records(result, "imu"))
    assert len(imu) > 200
    np.testing.assert_allclose(np.diff(imu[:, 0]), 0.005, atol=1e-9)
    np.testing.assert_allclose(imu[:, 1:7], np.tile([.3, .1, .2, 0, 0, -9.81], (len(imu), 1)), atol=1e-5)


def test_color_is_refused_unless_told():
    """The D455's color lens model is not radtan: no record may say that it is."""
    result = run("--seconds", "1")
    assert result.returncode == 7 and result.stdout == b""
    assert b"Inverse Brown Conrady" in result.stderr and b"--uncalibrated" in result.stderr
    result = run("--seconds", "1", "--uncalibrated")
    assert result.returncode == 0 and b"warning" in result.stderr
    (camera,) = records(result, "camera")
    assert camera["name"] == "d455_color" and camera["d"] == [] and camera["k"] == [416, 415, 420, 240]
    assert len(records(result, "frame")) > 10
    assert run("--write-calib", "-", "--uncalibrated").returncode == 7  # a calibration file stays out of the question


@pytest.mark.parametrize("camera, said", [("late", b"plug it in"), ("busy", b"cannot open the camera")])
def test_a_camera_that_comes_later_is_used(camera, said):
    result = run("--ir", "--seconds", "1", camera=camera)
    assert result.returncode == 0 and said in result.stderr
    assert len(records(result, "frame")) > 10


def test_no_camera_gives_up():
    start = time.monotonic()
    result = run("--ir", "--wait", "1", camera="none")
    assert result.returncode == 8 and b"no RealSense camera after 1 s" in result.stderr and result.stdout == b""
    assert 1 <= time.monotonic() - start < 20


@pytest.mark.parametrize("options", [["--ir"], ["--ir", "--wait", "0"], ["--ir", "--write-calib", "-"]])
def test_ctrl_c_ends_the_wait(options):
    program = subprocess.Popen([PROGRAM, *options], stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=dict(os.environ, FAKE_CAMERA="none"))
    assert b"plug it in" in program.stderr.readline()
    program.send_signal(signal.SIGINT)
    out, err = program.communicate(timeout=10)
    assert program.returncode == 130 and out == b"" and b"stopped" in err


def test_ctrl_c_ends_the_stream_cleanly():
    # Nobody reads for a second, so it is also stuck in a write when Ctrl-C comes.
    program = subprocess.Popen([PROGRAM, "--ir"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    time.sleep(1)
    program.send_signal(signal.SIGINT)
    data = program.communicate(timeout=10)[0]
    assert program.returncode == 0
    assert list(read_sensor_stream(io.BytesIO(data)))[-1] == ("end", None)
