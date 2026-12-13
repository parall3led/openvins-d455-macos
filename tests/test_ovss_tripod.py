"""Exercise the stationary acceptance criteria with deterministic OVSS fixtures."""
import io
import unittest

import numpy as np

from test_ovss_roundtrip import SensorStreamWriter
from tripod import validate


def recording(*, camera_offset=0, skip=(), gravity=9.81, spin=0.0, frozen=False):
    data = io.BytesIO()
    writer = SensorStreamWriter(data)
    writer.camera(0, 4, 2, {"k": [4., 4., 2., 1.]}, 0., "fixture")
    for tick in range(3600):
        if tick % 3 == 0 and tick not in skip:
            writer.imu(tick / 600, (spin, 0., 0.), (0., 0., gravity))
        if tick % 20 == 0:
            pixels = np.full((2, 4), 0 if frozen else tick // 20, dtype=np.uint8)
            writer.frame(0, tick / 600 + camera_offset, 0.01, pixels)
    writer.end()
    data.seek(0)
    return data


class TripodTests(unittest.TestCase):
    def test_stationary(self):
        validate(recording())

    def test_rejects_disjoint_clocks(self):
        with self.assertRaisesRegex(ValueError, "shared timestamps"):
            validate(recording(camera_offset=100))

    def test_rejects_short_imu_outage_even_with_good_average_rate(self):
        with self.assertRaisesRegex(ValueError, "irregular IMU"):
            validate(recording(skip=range(600, 630)))

    def test_rejects_motion_or_invalid_gravity(self):
        for options in ({"spin": 1.}, {"gravity": 0.}, {"gravity": float("nan")}):
            with self.subTest(options=options), self.assertRaisesRegex(ValueError, "IMU"):
                validate(recording(**options))

    def test_rejects_frozen_video(self):
        with self.assertRaisesRegex(ValueError, "identical"):
            validate(recording(frozen=True))


if __name__ == "__main__":
    unittest.main()
