"""Synthetic checks for the guided motion trial."""
import contextlib
import io
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from trajectory import validate_motion, report_results


class MotionTests(unittest.TestCase):
    def setUp(self):
        t = np.arange(600) / 30
        self.rows = np.zeros((len(t), 8))
        self.rows[:, 0] = t
        self.rows[:, 7] = 1
        for k, extent in enumerate([.4, .2, .2]):
            self.rows[:, k+1] = extent * np.clip(np.minimum(t-2*k, 12-2*k-t)/2, 0, 1)

    def check(self):
        buf = io.StringIO()
        np.savetxt(buf, self.rows)
        buf.seek(0)
        with contextlib.redirect_stdout(io.StringIO()):
            validate_motion(buf)

    def test_header_only(self):
        with self.assertRaisesRegex(ValueError, "No poses exported"):
            validate_motion(io.StringIO("# timestamp tx ty tz qx qy qz qw\n"))

    def test_return(self):
        self.check()

    def test_drift(self):
        self.rows[:, 1] += self.rows[:, 0] * .03
        with self.assertRaisesRegex(ValueError, "return"):
            self.check()

    def test_return_hold(self):
        # The endpoint is correct but the estimate wandered during the hold.
        self.rows[-90:-30, 1] += .2 * np.sin(np.linspace(0, np.pi, 60))
        with self.assertRaisesRegex(ValueError, "final displacement"):
            self.check()

    def test_frozen(self):
        self.rows[:, 1:4] = 0
        with self.assertRaises(ValueError):
            self.check()

    def test_clock(self):
        self.rows[4, 0] = 0
        with self.assertRaises(ValueError):
            self.check()

    def test_orientation(self):
        self.rows[2, 7] = 0
        with self.assertRaises(ValueError):
            self.check()

    def test_tilted_line(self):
        self.rows[:, 2:4] = self.rows[:, 1:2]
        with self.assertRaisesRegex(ValueError, "3D"):
            self.check()


class LiveTests(unittest.TestCase):
    def test_retry_before_move(self):
        import runpy
        import tempfile
        live = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                                  "scripts/check-linux-camera.py"))["live_trial"]
        with tempfile.TemporaryDirectory() as tmp:
            fake = Path(tmp) / "guest"
            fake.write_text("""#!/bin/bash
cat >/dev/null
rate=0
[[ $1 == *retry ]] && rate=400
if ((rate)); then echo "[init]: successful initialization in 0.02 seconds" >&2; fi
for i in {1..41}; do
    echo "producer: frames=$((60*i)) imu=$((rate*i)) accel=$((rate*i))" >&2
done
if ((rate)); then
    cd "$(dirname "$0")"
    mkdir cfg
    echo "try_zupt: true" > cfg/estimator_config.yaml
    printf 'OVVR\\001\\000\\000\\000E\\001' >result.ovvr
    awk 'BEGIN {for(i=0;i<600;i++) {
        printf "%f",i/30
        for(k=0;k<3;k++) {
            t=i/30; if(t>6)t=12-t
            x=(t-2*k)/2; if(x<0)x=0; if(x>1)x=1
            printf " %f",x*(k==0?.4:.2)
        }
        print " 0 0 0 1"
    }}' > path.tum
    tar -cf - path.tum result.ovvr cfg/estimator_config.yaml
else
    echo "# empty"
fi
""")
            messages = io.StringIO()
            with (Path(tmp) / "report").open("w") as log, contextlib.redirect_stdout(log), \
                    contextlib.redirect_stderr(messages):
                live(["bash", str(fake)], log)
            self.assertTrue((Path(tmp) / "report.ovvr").is_file())
            self.assertEqual((Path(tmp) / "report.yaml").read_text().strip(), "try_zupt: true")
            text = messages.getvalue()
            self.assertEqual(text.count("MOVE right"), 1)
            self.assertLess(text.index("Stream stalled"), text.index("MOVE right"))
            report = (Path(tmp) / "report").read_text().split("Reconnecting")[-1]
            for cue, count in [("READY.", 2), ("MOVE right", 5), ("RETURN along", 20), ("HOLD STILL", 35)]:
                self.assertIn(cue, text)
                self.assertEqual(report.split(cue)[0].count("producer: frames="), count)


class ResultTests(unittest.TestCase):
    def test_feature_counts_and_missing_end(self):
        import struct
        import tempfile
        data = b"OVVR" + struct.pack("<I", 1)
        data += b"T" + struct.pack("<dII", 0, 0, 0)
        data += b"S" + struct.pack("<23dBdBII", *([0.] * 22), 2., 0, 1., 1, 0, 0)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "result.ovvr"
            path.write_bytes(data)
            with self.assertRaisesRegex(ValueError, "Incomplete"):
                report_results(path)
            path.write_bytes(data + b"E\x01")
            lines = []
            report_results(path, lines.append)
            self.assertIn("1 empty views", lines[0])
            self.assertIn("outside zero velocity: 1", lines[1])
            self.assertIn("final 2.000 m", lines[2])
            self.assertIn("0 s | 0.0 | 0.0 | 0.0 | 2.000", lines[-1])
