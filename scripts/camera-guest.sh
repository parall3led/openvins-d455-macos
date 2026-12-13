#!/usr/bin/env bash
# Run inside a Linux guest. Reserve stdout for the binary OVSS stream.
set -euo pipefail
image=${1:-openvins-d455:v9}
if command -v udevadm >/dev/null; then
    udevadm settle --timeout=5 >&2
fi

cameras=()
for dev in /sys/bus/usb/devices/*; do
    [[ -f "$dev/idVendor" && -f "$dev/idProduct" ]] || continue
    [[ "$(<"$dev/idVendor")" == 8086 && "$(<"$dev/idProduct")" == 0b5c ]] || continue
    cameras+=("$dev")
done
if (( ${#cameras[@]} != 1 )); then
    echo "Expected one Linux D455, found ${#cameras[@]}. Check USB passthrough." >&2
    exit 3
fi
camera=$(readlink -f "${cameras[0]}")
printf -v usb '/dev/bus/usb/%03d/%03d' "$(<"$camera/busnum")" "$(<"$camera/devnum")"
echo "Linux D455 $usb at $(<"$camera/speed") Mb/s" >&2
devices=(--device "$usb")

for dev in /sys/class/video4linux/* /sys/class/hidraw/* /sys/bus/iio/devices/iio:device*; do
    [[ -e "$dev" ]] || continue
    target=$(readlink -f "$dev")
    [[ "$target" == "$camera"/* ]] || continue
    node="/dev/${dev##*/}"
    [[ -c "$node" ]] || continue
    echo "Passing $node" >&2
    if [[ "$node" == /dev/iio:device* ]]; then
        # Docker's --device syntax treats the colon in iio:deviceN as a separator.
        # Grant just this character device and its buffer/rate controls in sysfs.
        numbers=$(<"$target/dev")
        [[ "$numbers" =~ ^[0-9]+:[0-9]+$ ]] || exit 4
        devices+=(--mount "type=bind,src=$node,dst=$node"
                  --device-cgroup-rule "c $numbers rw"
                  --mount "type=bind,src=$target,dst=$target")
    else
        devices+=(--device "$node")
    fi
done

# SSH can become available during Docker service startup.
for ((attempt=0; attempt<10; attempt++)); do
    docker info >/dev/null 2>&1 && break
    sleep 1
done
docker image inspect --format '{{.Id}}' "$image" >&2
# Linux marks sysfs read-only in ordinary containers, including bind mounts.
# The producer needs its HID/IIO driver to configure scan elements and rates.
# Keep this privilege window bounded to the timed capture and isolated network.
exec docker run --rm --network none --privileged "${devices[@]}" --user 0 --entrypoint timeout \
    "$image" --preserve-status -k 3s -s INT 10s d455_ovss_producer --ir
