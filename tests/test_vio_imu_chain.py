"""d455_vio --imu-chain: the file reaches the estimator, and a bad one is refused
before the camera starts. A stand-in for the estimator keeps the config it was given."""
import os
from pathlib import Path
import shutil
import subprocess

import pytest

ROOT = Path(__file__).resolve().parent.parent
VIO = ROOT / "d455_ovss_producer/d455_vio"
CHAIN = ROOT / "tests/data/kalibr_imucam_d455_stereo_frd.yaml"

BASE = """%YAML:1.0

imu0:
  accelerometer_noise_density: 0.00207649074
  accelerometer_random_walk: 0.00041327852
  gyroscope_noise_density: 0.00020544166
  gyroscope_random_walk: 0.00001110622
  update_rate: 400
"""
MINE = BASE.replace("0.00207649074", "2.1e-03  # ovss-imu-cal, for a filter")


@pytest.fixture
def run(tmp_path):
    config = tmp_path / "config"
    config.mkdir()
    (config / "estimator_config.yaml").write_text('%YAML:1.0\nmax_cameras: 1\n')
    (config / "kalibr_imu_chain.yaml").write_text(BASE)
    (config / "kalibr_imucam_chain.yaml").write_text("another unit\n")
    shutil.copy(CHAIN, tmp_path / "walk.ovss.kalibr.yaml")
    (tmp_path / "walk.ovss").write_bytes(b"OVSS")
    # Called as: ov_msckf_replay CONFIG --tum FILE
    replay = tmp_path / "replay"
    replay.write_text(
        '#!/bin/sh\ncat > /dev/null\n'
        f'cp "$(dirname "$1")/kalibr_imu_chain.yaml" "{tmp_path}/used.yaml"\n'
        'echo "1 0 0 0 0 0 0 1" > "$3"\n'
    )
    replay.chmod(0o755)
    env = dict(os.environ, OPENVINS_CONFIG=str(config), OV_REPLAY=str(replay), TMPDIR=str(tmp_path))

    def go(*options):
        return subprocess.run(
            ["bash", str(VIO), "--replay", "walk.ovss", *options], cwd=tmp_path, env=env, capture_output=True, text=True
        )

    go.used = tmp_path / "used.yaml"
    go.dir = tmp_path
    return go


def test_the_base_config_is_used_without_it(run):
    result = run()
    assert result.returncode == 0, result.stderr
    assert run.used.read_text() == BASE


def test_the_given_chain_reaches_the_estimator(run):
    (run.dir / "mine.yaml").write_text(MINE)
    result = run("--imu-chain", "mine.yaml")
    assert result.returncode == 0, result.stderr
    assert run.used.read_text() == MINE
    assert "IMU noise from mine.yaml" in result.stderr and "warning" not in result.stderr
    assert (run.dir / "config/kalibr_imu_chain.yaml").read_text() == BASE  # the base config is not touched


def test_raw_noise_is_pointed_out(run):
    (run.dir / "raw.yaml").write_text(MINE.replace("for a filter", "as measured"))
    result = run("--imu-chain", "raw.yaml")
    assert result.returncode == 0
    assert "as measured, with no margin" in result.stderr


@pytest.mark.parametrize(
    "text, message",
    [
        (None, "no such IMU chain"),
        (CHAIN.read_text(), "no imu0:"),
        (BASE.replace("%YAML:1.0\n", ""), "must start with %YAML:1.0"),
        (BASE.replace("  gyroscope_random_walk: 0.00001110622\n", ""), "gyroscope_random_walk must be one positive"),
        (BASE.replace("0.00020544166", "0"), "gyroscope_noise_density must be one positive"),
        (BASE.replace("0.00020544166", "nan"), "gyroscope_noise_density must be one positive"),
        (BASE + "  gyroscope_random_walk: 1\n", "gyroscope_random_walk must be one positive"),
    ],
)
def test_a_bad_chain_is_refused_before_the_run(run, text, message):
    if text is not None:
        (run.dir / "bad.yaml").write_text(text)
    result = run("--imu-chain", "bad.yaml")
    assert result.returncode == 2
    assert message in result.stderr
    assert not run.used.exists()
