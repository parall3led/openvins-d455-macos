#!/usr/bin/env python3
"""Validate the physical camera in an isolated snapshot of the local ARM VM."""
import argparse
import contextlib
import hashlib
import os
from pathlib import Path
import shutil
import subprocess as sp
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
VM = Path.home() / "d455_qemu"
BUILD = ROOT / "build"
IMAGE = "openvins-d455:v9"
PORT = 2222

# Only the selected camera's USB device node enters the container.
GUEST = r"""
set -eu
command -v docker >&2
docker image inspect --format '{{.Id}}' openvins-d455:v9 >&2
set --
for dev in /sys/bus/usb/devices/*; do
    [ -f "$dev/idVendor" ] || continue
    [ "$(cat "$dev/idVendor")" = 8086 ] || continue
    [ "$(cat "$dev/idProduct")" = 0b5c ] || continue
    node=$(printf '/dev/bus/usb/%03d/%03d' "$(cat "$dev/busnum")" "$(cat "$dev/devnum")")
    echo "Linux D455 $node at $(cat "$dev/speed") Mb/s" >&2
    camera=$(readlink -f "$dev")
    set -- "$@" "$node"
done
[ "$#" = 1 ] || { echo "Expected one Linux D455, found $#" >&2; exit 3; }
# Support both the USB backend and Linux V4L2/IIO builds.
set -- --device "$1"
for dev in /sys/class/video4linux/* /sys/class/hidraw/* /sys/bus/iio/devices/iio:device*; do
    [ -e "$dev" ] || continue
    case "$(readlink -f "$dev")" in
        "$camera"/*)
            node="/dev/${dev##*/}"
            [ -c "$node" ] || continue
            echo "Passing $node" >&2
            set -- "$@" --device "$node" ;;
    esac
done
exec docker run --rm --network none "$@" --user 0 --entrypoint timeout \
    openvins-d455:v9 --preserve-status -k 3s -s INT 10s d455_ovss_producer --ir
"""


def run(log, save):
    os.environ.setdefault("UPSTREAM_DIR", str(BUILD / "upstream"))
    sys.path.insert(0, str(ROOT / "tests"))
    from tripod import validate

    qemu = Path("/opt/homebrew/bin/qemu-system-aarch64")
    firmware = Path("/opt/homebrew/share/qemu/edk2-aarch64-code.fd")
    for path in [qemu, firmware, VM / "jammy-arm64.img", VM / "seed.iso",
                 VM / "efi-vars.fd", VM / "vm_key"]:
        if not path.is_file():
            raise FileNotFoundError(path)
    ssh = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=2",
           "-o", "IdentitiesOnly=yes", "-o", "StrictHostKeyChecking=accept-new",
           "-o", f"UserKnownHostsFile={BUILD / 'vm_known_hosts'}",
           "-i", str(VM / "vm_key"), "-p", str(PORT), "ubuntu@127.0.0.1"]
    sp.run(["/usr/bin/sudo", "-v"], check=True)
    with tempfile.TemporaryDirectory() as tmp:
        nvram = shutil.copyfile(VM / "efi-vars.fd", Path(tmp) / "efi.fd")
        command = ["/usr/bin/sudo", "-n", str(qemu), "-no-user-config",
                   "-machine", "virt,highmem=on,gic-version=3", "-accel", "hvf",
                   "-cpu", "host", "-smp", "4", "-m", "4096", "-display", "none",
                   "-serial", "null", "-monitor", "stdio",
                   "-drive", f"if=pflash,format=raw,readonly=on,file={firmware}",
                   "-drive", f"if=pflash,format=raw,file={nvram}",
                   "-drive", f"if=virtio,format=qcow2,snapshot=on,file={VM / 'jammy-arm64.img'}",
                   "-drive", f"if=virtio,format=raw,readonly=on,file={VM / 'seed.iso'}",
                   "-netdev", f"user,id=n0,restrict=on,hostfwd=tcp:127.0.0.1:{PORT}-:22",
                   "-device", "virtio-net-pci,netdev=n0", "-device", "qemu-xhci,id=xhci",
                   "-device", "usb-host,bus=xhci.0,vendorid=0x8086,productid=0x0b5c"]
        print("Booting temporary Linux snapshot", flush=True)
        with sp.Popen(command, stdin=sp.PIPE, stdout=log, stderr=log) as vm:
            try:
                deadline = time.monotonic() + 100
                while vm.poll() is None and time.monotonic() < deadline:
                    time.sleep(2)
                    ready = sp.run(ssh + ["true"], stdin=sp.DEVNULL, stderr=log, timeout=8)
                    if not ready.returncode and vm.poll() is None:
                        break
                else:
                    raise RuntimeError("Could not boot VM or establish guest connection")
                print(f"Checking D455 in {IMAGE}", flush=True)
                with tempfile.TemporaryFile() as data:
                    sp.run(ssh + ["bash -s"], input=GUEST.encode(), stdout=data,
                           stderr=log, timeout=40, check=True)
                    data.seek(0)
                    validate(data)
                    if save:
                        data.seek(0)
                        digest = hashlib.sha256()
                        with save.open("xb") as output:
                            for block in iter(lambda: data.read(1 << 20), b""):
                                digest.update(block)
                                output.write(block)
                        print(f"Validated capture {save} SHA256 {digest.hexdigest()}")
            finally:
                if vm.poll() is None:
                    try:
                        vm.communicate(b"quit\n", timeout=8)
                    except sp.TimeoutExpired:
                        vm.terminate()
                        vm.wait(timeout=5)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--save", type=Path, help="retain a validated OVSS recording at a new path")
    args = parser.parse_args()
    if args.save and (args.save.exists() or not args.save.parent.is_dir()):
        parser.error("Choose a new file in an existing directory")
    os.umask(0o077)
    BUILD.mkdir(exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", dir=BUILD, prefix="linux-tripod.",
                                     delete=False, buffering=1) as report:
        print(f"Report saved to {report.name}", flush=True)
        try:
            with contextlib.redirect_stdout(report):
                run(report, args.save)
        except Exception as exc:
            print(f"FAILED: {exc}", file=report)
            raise SystemExit(f"Check failed: {exc}. See report.")
        print("Stationary Linux camera check passed", file=report)
        print("Stationary Linux camera check passed")
