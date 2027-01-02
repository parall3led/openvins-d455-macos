"""scripts/ovss_to_bag.py: a synthetic recording in, the same images, IMU samples and stamps out."""
from fractions import Fraction
import io
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

sys.path.insert(0, str(Path(os.environ["UPSTREAM_DIR"]) / "zstudio/src"))
from zstudio.stream import SensorStreamWriter  # noqa: E402

TOOL = Path(__file__).resolve().parents[1] / "scripts/ovss_to_bag.py"
TYPES = get_typestore(Stores.ROS1_NOETIC)
T0 = 1798000000.123456  # a D455's stamps are seconds since 1970
WIDTH, HEIGHT = 20, 12


def recording(cameras=2, seconds=1.0, missing=(), imu=True, end=True):
    """The .ovss bytes, and what the bag should hold: topic -> [(t, values)]."""
    data, want, rng = io.BytesIO(), {}, np.random.default_rng(1)
    writer = SensorStreamWriter(data)
    for cam in range(cameras):
        writer.camera(cam, WIDTH, HEIGHT, {"k": [10, 10, 10, 6], "d": [0.] * 4}, 0., f"cam{cam}")
    for i in range(int(200 * seconds)):
        t = T0 + i / 200
        if imu:
            gyro, accel = rng.normal(0, 1, 3), rng.normal(0, 9, 3)
            writer.imu(t, gyro, accel)
            want.setdefault("/imu0", []).append((t, (*gyro, *accel)))
        if i % 10 == 0:
            for cam in range(cameras):
                if (cam, i // 10) in missing:
                    continue
                pixels = rng.integers(0, 256, (HEIGHT, WIDTH), dtype=np.uint8)
                shifted = t + 0.0011 + cam * 1e-6  # the two views' mid-exposures may differ by a microsecond
                writer.frame(cam, shifted, 0.008, pixels, sync_ns=int(t * 1e9) if cameras > 1 else -1)
                want.setdefault(f"/cam{cam}/image_raw", []).append((shifted, pixels))
    if end:
        writer.end()
    return data.getvalue(), want


def convert(folder, data, *options):
    (folder / "kalibr.ovss").write_bytes(data)
    return subprocess.run([sys.executable, str(TOOL), "kalibr.ovss", *options], cwd=folder, capture_output=True, text=True, timeout=60)


def check_bag(path, want):
    got = {}
    with Reader(path) as bag:
        for connection, stamp, raw in bag.messages():
            got.setdefault(connection.topic, []).append((stamp, TYPES.deserialize_ros1(raw, connection.msgtype)))
    assert {topic: len(messages) for topic, messages in got.items()} == {topic: len(rows) for topic, rows in want.items()}
    for topic, rows in want.items():
        for (stamp, message), (t, values) in zip(got[topic], rows):
            own = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
            assert own == stamp and message.header.stamp.nanosec < 10**9
            assert abs(Fraction(own, 10**9) - Fraction(t)) <= Fraction(1, 2 * 10**9)  # nothing lost but the rounding
            if topic == "/imu0":
                w, a = message.angular_velocity, message.linear_acceleration
                assert (w.x, w.y, w.z, a.x, a.y, a.z) == values
                assert message.orientation_covariance[0] == -1  # sensor_msgs/Imu for "no orientation"
            else:
                assert (message.encoding, message.width, message.height, message.step) == ("mono8", WIDTH, HEIGHT, WIDTH)
                np.testing.assert_array_equal(message.data.reshape(HEIGHT, WIDTH), values)


def test_everything_arrives(tmp_path):
    data, want = recording()
    result = convert(tmp_path, data)
    assert result.returncode == 0 and result.stderr == "", result.stderr
    assert "/cam1/image_raw: 20 messages over 1.0 s, 20.0 Hz" in result.stdout and "/imu0: 200 messages" in result.stdout
    check_bag(tmp_path / "kalibr.bag", want)
    with Reader(tmp_path / "kalibr.bag") as bag:  # the message definitions ROS has
        assert {c.topic: c.digest for c in bag.connections} == {
            "/cam0/image_raw": "060021388200f6f0f447d0fcd9c64743", "/cam1/image_raw": "060021388200f6f0f447d0fcd9c64743",
            "/imu0": "6a62c6daae103f4ff57a132d6f95cec2"}


def test_one_camera(tmp_path):
    data, want = recording(cameras=1)
    result = convert(tmp_path, data, "mine.bag")
    assert result.returncode == 0 and result.stderr == ""
    check_bag(tmp_path / "mine.bag", want)


@pytest.mark.parametrize("cut", [-1, -2, -HEIGHT * WIDTH, 0.5])
def test_a_cut_recording_is_kept_up_to_the_cut(tmp_path, cut):
    data, want = recording()
    result = convert(tmp_path, data[:int(len(data) * cut) if isinstance(cut, float) else cut])
    assert result.returncode == 0 and "cut off" in result.stderr
    with Reader(tmp_path / "kalibr.bag") as bag:
        kept = {c.topic: c.msgcount for c in bag.connections}
    if cut == -1:
        assert kept == {topic: len(rows) for topic, rows in want.items()}  # only the end record is gone
    assert sum(len(rows) for rows in want.values()) * (0.45 if cut == 0.5 else 0.98) < sum(kept.values())
    check_bag(tmp_path / "kalibr.bag", {topic: rows[:kept[topic]] for topic, rows in want.items()})


def test_a_view_without_its_partner_is_kept_and_reported(tmp_path):
    data, want = recording(missing={(1, 3), (0, 7), (1, 8)})
    result = convert(tmp_path, data)
    assert result.returncode == 0 and "3 image(s) without the other camera's" in result.stderr
    check_bag(tmp_path / "kalibr.bag", want)


def test_what_kalibr_will_miss_is_reported(tmp_path):
    result = convert(tmp_path, recording(imu=False)[0])
    assert result.returncode == 0 and "nothing on /imu0" in result.stderr


@pytest.mark.parametrize("data, message", [
    (b"", "not a sensor recording"),
    (b"OVVR\1\0\0\0", "not a sensor recording"),
    (recording()[0][:5000] + b"?" * 5000, "damaged"),
    (b"OVSS\1\0\0\0E", "nothing in the recording"),
])
def test_a_bad_recording_leaves_no_bag(tmp_path, data, message):
    result = convert(tmp_path, data)
    assert result.returncode == 1 and message in result.stderr and "Traceback" not in result.stderr
    assert [p.name for p in tmp_path.iterdir()] == ["kalibr.ovss"]


def test_a_bag_is_never_replaced(tmp_path):
    (tmp_path / "kalibr.bag").write_bytes(b"an earlier one")
    result = convert(tmp_path, recording()[0])
    assert result.returncode == 2 and "already exists" in result.stderr
    assert (tmp_path / "kalibr.bag").read_bytes() == b"an earlier one"
