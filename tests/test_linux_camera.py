"""Exercise guest USB selection without root, Docker, a camera or a VM."""
from pathlib import Path
import subprocess
import tempfile
import unittest

GUEST = Path(__file__).resolve().parents[1] / "scripts/camera-guest.sh"


class GuestCameraTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        self.usb = self.root / "sys/bus/usb/devices"
        self.usb.mkdir(parents=True)
        (self.root / "dev").mkdir()
        for name, script in {
            "udevadm": "exit 0",
            "docker": 'case "$1" in info) exit 0;; image) echo image;; run) printf "%s\\n" "$@";; esac',
        }.items():
            path = self.root / name
            path.write_text("#!/bin/bash\n" + script + "\n")
            path.chmod(0o755)

    def camera(self, number):
        dev = self.usb / str(number)
        dev.mkdir()
        for key, value in dict(idVendor="8086", idProduct="0b5c", busnum=2,
                               devnum=number, speed=5000).items():
            (dev / key).write_text(str(value) + "\n")
        return dev

    def interface(self, parent, group, name):
        target = parent / name
        target.mkdir()
        link = self.root / "sys" / group / name
        link.parent.mkdir(parents=True, exist_ok=True)
        link.symlink_to(target)
        (self.root / "dev" / name).symlink_to("/dev/null")
        return target

    def invoke(self, *args):
        # Substitute only filesystem roots. Keep the actual option construction.
        script = GUEST.read_text().replace("/sys/", "./sys/").replace("/dev/", "./dev/")
        return subprocess.run(["bash", "-s", "--", "demo:1", *args], input=script,
                              env={"PATH": f"{self.root}:/usr/bin:/bin"}, cwd=self.root,
                              text=True, capture_output=True, timeout=5)

    def test_retry_cycles_camera(self):
        config = self.camera(1) / "bConfigurationValue"
        config.write_text("1\n")
        for name, command in {"sleep": "exit 0", "sudo": 'tee -a writes > "$3"'}.items():
            path = self.root / name
            path.write_text("#!/bin/bash\n" + command + "\n")
            path.chmod(0o755)
        result = self.invoke("live", "retry")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual((self.root / "writes").read_text(), "0\n1\n")
        self.assertEqual(config.read_text(), "1\n")

    def test_camera_count(self):
        self.assertEqual(self.invoke().returncode, 3)
        self.camera(1)
        self.camera(2)
        self.assertEqual(self.invoke().returncode, 3)

    def test_camera_scoped_iio(self):
        camera = self.camera(3)
        self.interface(camera, "class/video4linux", "video2")
        self.interface(self.root, "class/video4linux", "video5")
        iio = self.interface(camera, "bus/iio/devices", "iio:device7")
        (iio / "dev").write_text("248:7\n")
        result = self.invoke()
        self.assertEqual(result.returncode, 0, result.stderr)
        args = result.stdout.splitlines()
        self.assertIn("./dev/bus/usb/002/003", args)
        self.assertIn("./dev/video2", args)
        self.assertNotIn("./dev/video5", args)
        self.assertIn("c 248:7 rw", args)
        self.assertIn("type=bind,src=./dev/iio:device7,dst=./dev/iio:device7", args)
        self.assertIn(f"type=bind,src={iio},dst={iio}", args)
        self.assertNotIn("./dev/iio:device7", args)
        self.assertIn("--privileged", args)
        self.assertIn("demo:1", args)


if __name__ == "__main__":
    unittest.main()
