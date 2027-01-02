"""A live d455_vio session, with stand-ins for the camera and the estimator: what
it says, where the files go, and that nothing that goes wrong costs a recording."""
import os
from pathlib import Path
import shutil
import subprocess

import pytest

ROOT = Path(__file__).resolve().parent.parent
VIO = ROOT / "d455_ovss_producer/d455_vio"
CHAIN = ROOT / "tests/data/kalibr_imucam_d455_stereo_frd.yaml"
STREAM = b"OVSS" + bytes(range(256)) * 4096  # 1 MB: far more than a pipe holds

# What the real estimator logs, in its own colors.
WAITING = "\\033[33m[init]: disparity is 0.03,0.03 (10.00 thresh)\\033[0m\\n\\033[33m[init]: failed static init: no accel jerk detected\\033[0m\\n"
STARTED = "\\033[32m[init]: successful initialization in 0.0002 seconds\\033[0m\\n\\033[32m[init]: position = 0.0000, 0.0000, 0.0000\\033[0m\\n"
FRAME = "q_GtoI = 0,0,0,1 | p_IinG = 1,2,3 | dist = 4.25 (meters)\\nbg = 0,0,0 | ba = 0,0,0\\ncam0-imu timeoffset = 0.006\\n"
RESTING = "\\033[36m[ZUPT]: accepted |v_IinG| = 0.014 (chi2 2.692 < 0.000)\\033[0m\\n\\033[31m[ZUPT]: rejected\\033[0m\\n"


@pytest.fixture
def session(tmp_path):
    config = tmp_path / "config"
    config.mkdir()
    (config / "estimator_config.yaml").write_text("%YAML:1.0\nmax_cameras: 1\n")
    (config / "kalibr_imu_chain.yaml").write_text("%YAML:1.0\nimu0:\n")
    (tmp_path / "stream").write_bytes(STREAM)
    bin = tmp_path / "bin"
    bin.mkdir()
    shutil.copy(VIO, bin / "d455_vio")

    def program(name, text):
        (bin / name).write_text("#!/bin/sh\n" + text)
        (bin / name).chmod(0o755)

    program("d455_ovss_producer", f'echo "$*" >> "{tmp_path}/camera"\ncase "$*" in *--write-calib*) exec cat "{CHAIN}";; esac\n'
                                  f'cat "{tmp_path}/stream"\n')
    # d455_check is Python; this stand-in notes its arguments and answers $VERDICT.
    (bin / "d455_check").write_text(
        f"import os, sys\nopen('{tmp_path}/checked', 'a').write(' '.join(sys.argv[1:]) + '\\n')\nsys.exit(int(os.environ.get('VERDICT', 0)))\n")
    (bin / "d455_check").chmod(0o755)

    def estimator(log, read="cat > /dev/null", status=0, pose=True):
        program("ov_msckf_replay", f'{read}\nprintf "{log}" >&2\n' + ('echo "1 0 0 0 0 0 0 1" > "$3"\n' if pose else "") + f"exit {status}\n")

    estimator(STARTED + FRAME)
    # On a Mac the camera program runs through sudo; no password for a stand-in.
    program("sudo", '[ "$1" = -v ] || exec "$@"\n')

    def go(*options, **env):
        return subprocess.run(["bash", str(bin / "d455_vio"), *options], cwd=tmp_path, capture_output=True, text=True, timeout=60,
                              env=dict(os.environ, OPENVINS_CONFIG=str(config), TMPDIR=str(tmp_path), PATH=f"{bin}:{os.environ['PATH']}", **env))

    go.dir, go.estimator, go.program = tmp_path, estimator, program
    return go


def test_files_go_beside_the_recording(session):
    result = session("--loop", "--length", "5.5", "--max-exposure", "8", "--record", "loop20_a.ovss")
    assert result.returncode == 0, result.stderr
    assert (session.dir / "loop20_a.ovss").read_bytes() == STREAM
    for name in ("loop20_a.tum", "loop20_a.ovvr", "loop20_a.ovvr.log", "loop20_a.ovss.kalibr.yaml"):
        assert (session.dir / name).exists(), name
    assert (session.dir / "checked").read_text() == "run loop20_a.ovvr --length 5.5\n"
    assert (session.dir / "camera").read_text().splitlines()[-1] == "--imu-frame frd --ir --max-exposure 8"


def test_the_terminal_shows_what_matters(session):
    session.estimator(WAITING * 300 + STARTED + FRAME * 300 + RESTING * 150)
    result = session("--record", "a.ovss")
    said = result.stderr
    assert "not started after 10 s" in said and "TRACKING STARTED" in said
    assert "tracking for 10 s, 4.25 m travelled" in said and "tracking for 15 s" in said
    assert "ZUPT" not in said and "disparity" not in said and "q_GtoI" not in said
    assert len(said.splitlines()) < 12
    assert (session.dir / "a.ovvr.log").read_text().count("\n") == 600 + 2 + 900 + 300  # all of it is kept
    assert "q_GtoI" in session("--verbose").stderr


def test_an_estimator_error_is_shown(session):
    session.estimator(STARTED + "\\033[31mStateHelper::EKFUpdate() - diagonal at 3 is -0.1\\033[0m\\n")
    assert "EKFUpdate" in session().stderr


def test_a_recording_outlives_the_estimator(session):
    session.estimator(STARTED + "something bad\\n", read="head -c 1000 > /dev/null", status=134)
    result = session("--loop", "--record", "walk.ovss")
    assert result.returncode == 4
    assert (session.dir / "walk.ovss").read_bytes() == STREAM
    assert "status 134" in result.stderr and "something bad" in result.stderr and "--replay walk.ovss" in result.stderr
    assert "NOT complete" not in result.stderr
    assert not (session.dir / "checked").exists()


def test_a_full_disk_is_reported(session):
    if not os.path.exists("/dev/full"):
        pytest.skip("needs /dev/full")
    (session.dir / "walk.ovss").symlink_to("/dev/full")
    result = session("--record", "walk.ovss")
    assert "the recording is NOT complete" in result.stderr and "No space" in result.stderr


def test_a_recording_is_never_replaced(session):
    (session.dir / "good.ovss").write_bytes(b"a good walk")
    result = session("--record", "good.ovss")
    assert result.returncode == 2 and "already exists" in result.stderr
    assert (session.dir / "good.ovss").read_bytes() == b"a good walk"
    assert not (session.dir / "camera").exists()


@pytest.mark.parametrize("options, checked", [
    (["--still"], "run d455_results.ovvr --still\n"),
    (["--line", "--length", "10"], "run d455_results.ovvr --line --length 10\n"),
    ([], None),
])
def test_the_run_is_checked_as_what_it_was(session, options, checked):
    assert session(*options).returncode == 0
    log = session.dir / "checked"
    assert (log.read_text().replace(f"{session.dir}/", "") if log.exists() else None) == checked


def test_a_failed_check_is_the_exit_status(session):
    assert session("--loop", VERDICT="1").returncode == 1


def test_a_camera_that_dies_is_reported(session):
    session.program("d455_ovss_producer", f'case "$*" in *--write-calib*) exec cat "{CHAIN}";; esac\ncat "{session.dir}/stream"\nexit 5\n')
    result = session("--record", "walk.ovss")
    assert "camera program failed with status 5" in result.stderr
    assert (session.dir / "walk.ovss").read_bytes() == STREAM


def test_no_camera_stops_before_anything_is_written(session):
    """What the camera program does after its wait for a camera (test_producer.py)."""
    session.program("d455_ovss_producer", f'echo "$*" > "{session.dir}/camera"\necho "no RealSense camera after 30 s" >&2\nexit 8\n')
    result = session("--loop", "--record", "walk.ovss", "--", "--wait", "300")
    assert result.returncode == 8 and "no RealSense camera" in result.stderr
    assert (session.dir / "camera").read_text() == "--imu-frame frd --ir --wait 300 --write-calib -\n"
    assert not list(session.dir.glob("walk*")) and not list(session.dir.glob("d455_*"))


def test_never_started(session):
    session.estimator(WAITING * 20, pose=False)
    result = session("--loop")
    assert result.returncode == 3 and "never started" in result.stderr


@pytest.mark.parametrize("options, message", [
    (["--loop", "--line"], "exclusive"),
    (["--still", "--loop"], "does not move"),
    (["--length", "5"], "goes with"),
    (["--loop", "--length", "0"], "wants metres"),
    (["--loop", "--length", "5m"], "wants metres"),
    (["--record", "nowhere/a.ovss"], "no such folder"),
])
def test_bad_usage_stops_before_the_camera(session, options, message):
    result = session(*options)
    assert result.returncode == 2 and message in result.stderr
    assert not (session.dir / "camera").exists()
