#!/usr/bin/env bash
# Run inside a Linux guest. Stdout carries OVSS for stationary checks or a live trial archive.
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
if [[ ${2:-} == live && ${3:-} == retry ]]; then
    # Reconfigure only the selected D455 in the temporary Linux VM.
    config="$camera/bConfigurationValue"
    [[ $(<"$config") == 1 ]] || exit 5
    echo "Cycling guest D455 USB configuration 1 -> 0 -> 1" >&2
    restore_config() { printf '1\n' | sudo -n tee "$config" >/dev/null; }
    trap restore_config EXIT
    printf '0\n' | sudo -n tee "$config" >/dev/null
    sleep 0.5
    restore_config
    [[ $(<"$config") == 1 ]] || exit 5
    trap - EXIT
    sleep 2
    udevadm settle --timeout=5 >&2
fi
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
if [[ ${2:-} == live ]]; then
    exec docker run --rm --network none --privileged "${devices[@]}" --user 0 --entrypoint bash \
        "$image" -c '
        set -eu -o pipefail
        cp -r /opt/openvins/config/rs_d455 /tmp/cfg
        cfg=/tmp/cfg/estimator_config.yaml
        # Upright D455 gravity is near -Y, about 90 degrees from the
        # static initializer reference (-Z). Only change the live copy.
        if ! grep -q "^init_static_gravity_max_angle:" "$cfg"; then
            printf "\ninit_static_gravity_max_angle: 100.0\n" >> "$cfg"
        fi
        # ZUPT enables initialization at rest. Use IMU evidence for release
        # because small image disparities can persist during translation.
        for setting in init_static_gravity_max_angle:100.0 init_imu_thresh:0.1 init_dyn_use:false try_zupt:true \
                       zupt_only_at_beginning:true zupt_chi2_multipler:1 zupt_max_disparity:0; do
            key=${setting%:*}
            value=${setting#*:}
            sed -i -E "s/^${key}:.*/${key}: ${value}/" "$cfg"
            grep -Fx "${key}: ${value}" "$cfg" >&2
        done
        timeout --preserve-status -k 3s -s INT 84s d455_ovss_producer --ir |
            ov_msckf_replay "$cfg" --tum /tmp/path.tum >/tmp/result.ovvr
        tar -C /tmp -cf - path.tum result.ovvr cfg/estimator_config.yaml
        '
fi
exec docker run --rm --network none --privileged "${devices[@]}" --user 0 --entrypoint timeout \
    "$image" --preserve-status -k 3s -s INT 10s d455_ovss_producer --ir
