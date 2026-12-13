#!/usr/bin/env python3
"""Validate the physical camera in an isolated snapshot of the local ARM VM."""
import argparse
import contextlib
import hashlib
import os
import re
import threading
from pathlib import Path
import shutil
import subprocess as sp
import sys
import tarfile
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
VM = Path.home() / "d455_qemu"
BUILD = ROOT / "build"
IMAGE = "openvins-d455:v9"
PORT = 2222

GUEST = Path(__file__).with_name("camera-guest.sh")


def progress(message):
    # stdout is redirected to the report. Keep the terminal informed too.
    print(message, flush=True)
    print(message, file=sys.stderr, flush=True)


def live_attempt(ssh, log, output, attempt):
    mode = "live retry" if attempt else "live"
    started = stalled = False
    with tempfile.TemporaryFile() as script:
        script.write(GUEST.read_bytes())
        script.seek(0)
        with sp.Popen(ssh + ["bash -s -- " + IMAGE + " " + mode], stdin=script,
                      stdout=output, stderr=sp.PIPE) as proc:
            def monitor():
                nonlocal started, stalled
                previous = (0, 0, 0)
                count = 0
                initialized = False
                move_at = None
                for line in proc.stderr:
                    text = line.decode(errors="replace")
                    print(text, end="", file=log, flush=True)
                    if "[init]: successful initialization" in text or "[init]: orientation =" in text:
                        initialized = True
                    match = re.search(r"producer: frames=(\d+) imu=(\d+) accel=(\d+)", text)
                    if not match or stalled:
                        continue
                    current = tuple(map(int, match.groups()))
                    # Producer reports cumulative counts every two seconds.
                    delta = [a - b for a, b in zip(current, previous)]
                    previous = current
                    count += 1
                    if count >= 2 and (delta[0] < 20 or min(delta[1:]) < 100):
                        stalled = True
                        progress(f"Stream stalled ({match.group(0)}). Hold still while capture ends.")
                    elif initialized and not started and 2 <= count <= 5:
                        move_at = count + 3
                        started = True
                        progress("READY. Movement starts in 6 seconds. Keep still for now.")
                    elif started and count == move_at:
                        progress("MOVE right about 40 cm, then up 20 cm and forward 20 cm. You have 30 seconds. Keep facing forward.")
                    elif count == 2:
                        progress("Sensors streaming. Stay still while OpenVINS initializes.")
                    elif started and count == move_at + 15:
                        progress("RETURN along the same path to your exact starting pose. You have 30 seconds.")
                    elif started and count == move_at + 30:
                        progress("HOLD STILL at the start until the check ends.")
            reader = threading.Thread(target=monitor, daemon=True)
            reader.start()
            try:
                code = proc.wait(timeout=130)
            finally:
                if proc.poll() is None:
                    proc.kill()
                reader.join(timeout=3)
    return code, started, stalled


def save_trial(output, report):
    # Read only known regular files, never extract guest paths or links.
    output.seek(0)
    with tarfile.open(fileobj=output, mode="r:") as archive:
        for name, suffix in [("path.tum", ".tum"), ("result.ovvr", ".ovvr"),
                             ("cfg/estimator_config.yaml", ".yaml")]:
            member = archive.getmember(name)
            if not member.isfile():
                raise ValueError(f"Expected regular file {name}")
            with archive.extractfile(member) as src, open(report + suffix, "xb") as dst:
                shutil.copyfileobj(src, dst)


def live_trial(ssh, log):
    from trajectory import validate_motion, report_results
    path = Path(log.name + ".tum")
    progress("Hold still, facing a well-lit textured scene. Wait for MOVE.")
    with tempfile.TemporaryFile() as output:
        for attempt in range(3):
            if attempt:
                progress("No reliable sensor data. Reconnecting the guest D455. Stay still.")
                output.seek(0)
                output.truncate()
            code, started, stalled = live_attempt(ssh, log, output, attempt)
            if not code and output.tell() and (started or not stalled):
                save_trial(output, log.name)
            if started:
                if stalled:
                    raise RuntimeError("Sensor stream stalled during movement. See producer counts.")
                break
            if not stalled and not code:
                raise RuntimeError("Sensors active but no timely OpenVINS initialization confirmation. Check the report.")
            if code and not stalled:
                raise RuntimeError(f"Live pipeline exited with status {code}")
        else:
            raise RuntimeError("No reliable video + IMU after three attempts. Reconnect the D455.")
    progress(f"Trajectory file {path}")
    if code:
        raise RuntimeError(f"Live pipeline exited with status {code}")
    report_results(Path(log.name + ".ovvr"), progress)
    validate_motion(path, progress)


def run(log, save, live=False):
    progress("Checking OpenVINS dependencies and VM files")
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
    progress("Requesting administrator access for QEMU USB passthrough")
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
        progress("Booting temporary Linux snapshot")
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
                progress(f"Checking D455 in {IMAGE}")
                if live:
                    return live_trial(ssh, log)
                with tempfile.TemporaryFile() as data:
                    sp.run(ssh + ["bash -s -- " + IMAGE], input=GUEST.read_bytes(), stdout=data,
                           stderr=log, timeout=40, check=True)
                    if not data.tell():
                        raise RuntimeError("No OVSS bytes. Check Linux USB visibility and producer logs.")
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
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--live", action="store_true", help="run a guided OpenVINS motion trial")
    mode.add_argument("--save", type=Path, help="retain a validated OVSS recording at a new path")
    args = parser.parse_args()
    if args.save and (args.save.exists() or not args.save.parent.is_dir()):
        parser.error("Choose a new file in an existing directory")
    os.umask(0o077)
    BUILD.mkdir(exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", dir=BUILD, prefix="linux-live." if args.live else "linux-tripod.",
                                     delete=False, buffering=1) as report:
        print(f"Report saved to {report.name}", flush=True)
        try:
            with contextlib.redirect_stdout(report):
                run(report, args.save, args.live)
        except KeyboardInterrupt:
            print("Interrupted by user", file=report)
            raise SystemExit(130)
        except Exception as exc:
            print(f"FAILED: {exc}", file=report)
            raise SystemExit(f"Check failed: {exc}. See report.")
        message = "Live trajectory check passed" if args.live else "Stationary Linux camera check passed"
        print(message, file=report)
        print(message)
