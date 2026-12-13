"""Stationary D455 smoke test using the producer's default 30 Hz / 200 Hz profile."""
import math
import signal
import subprocess
import sys
import tempfile

import numpy as np

from test_ovss_roundtrip import read_sensor_stream


def validate(stream):
    frames, imu = [], []
    ended = False
    for kind, payload in read_sensor_stream(stream):
        if kind == "frame":
            frames.append(payload["t"])
        elif kind == "imu":
            imu.append(payload[:7])
        elif kind == "end":
            ended = True
    if not ended or len(frames) < 60 or len(imu) < 400:
        raise ValueError(f"incomplete stream ({len(frames)} frames, {len(imu)} IMU samples)")
    samples = np.asarray(imu)
    if not np.isfinite(samples).all():
        raise ValueError("nonfinite IMU measurement")
    for name, times, nominal in (("video", frames, 30), ("IMU", samples[:, 0], 200)):
        dt = np.diff(times)
        if not np.isfinite(dt).all() or np.any(dt <= 0):
            raise ValueError(f"invalid {name} timestamps")
        rate = 1 / dt.mean()
        print(f"{name} {rate:.2f} Hz, longest gap {dt.max()*1000:.1f} ms")
        if not math.isclose(rate, nominal, rel_tol=0.1) or dt.max() > 5 / nominal:
            raise ValueError(f"irregular {name} timing")
    spin = np.linalg.norm(samples[:, 1:4], axis=1).mean()
    gravity = np.linalg.norm(samples[:, 4:7], axis=1).mean()
    print(f"mean gyro magnitude {spin:.4f} rad/s, acceleration {gravity:.3f} m/s²")
    if spin > 0.1 or not 9 < gravity < 10.6:
        raise ValueError("unexpected stationary IMU readings")


def capture(binary):
    with tempfile.TemporaryFile() as stream:
        with subprocess.Popen([binary], stdout=stream) as producer:
            try:
                producer.wait(timeout=10)
            except subprocess.TimeoutExpired:
                producer.send_signal(signal.SIGINT)
                try:
                    producer.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    producer.kill()
                    producer.wait()
                    sys.exit("Producer did not stop. Check camera access and SDK enumeration.")
            if producer.returncode:
                sys.exit(f"Producer exited with {producer.returncode}")
        if not stream.tell():
            sys.exit("No camera data. Check SDK enumeration and device access.")
        stream.seek(0)
        validate(stream)


if __name__ == "__main__":
    capture(sys.argv[1])
