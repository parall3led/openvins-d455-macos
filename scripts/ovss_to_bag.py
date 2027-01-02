#!/usr/bin/env python3
"""Turn a recording into a ROS 1 bag for Kalibr. No ROS needed.

  python3 -m pip install rosbags
  python3 scripts/ovss_to_bag.py kalibr.ovss [kalibr.bag]

Each camera N becomes /camN/image_raw (sensor_msgs/Image, mono8) and the IMU
/imu0 (sensor_msgs/Imu): the topics in the calibration file that d455_vio saves
beside a recording. Every image and IMU sample is copied as it is, with its own
time stamp: mid-exposure for an image. The IMU keeps the axes it was recorded in.

A recording that was cut off is converted up to the cut. The bag is as large as
the recording, and an existing one is never replaced. Exit status: 0 done, 1 not
converted, 2 bad usage.
"""
import argparse
import math
from pathlib import Path
import struct
import sys


class CutOff(Exception):
    """The recording ends in the middle of a record, or without its end record."""


def read(stream, size):
    data = stream.read(size)
    if len(data) != size:
        raise CutOff
    return data


def unpack(stream, layout):
    return struct.unpack(layout, read(stream, struct.calcsize(layout)))


def records(stream):
    """OVSS v1, one record at a time: ("camera", id, name), ("imu", t, gyro, accel)
    and ("frame", camera, t, sync key, width, height, pixels)."""
    if stream.read(8) != b"OVSS" + struct.pack("<I", 1):
        raise ValueError("not a sensor recording (OVSS version 1)")
    while True:
        tag = read(stream, 1)
        if tag == b"C":
            camera, _, _, _, _, _, _, distortion = unpack(stream, "<Iii4dI")
            read(stream, 8 * distortion)
            yield "camera", camera, read(stream, unpack(stream, "<BdI")[2]).decode()
        elif tag == b"I":
            t, *motion, _ = unpack(stream, "<8d")
            yield "imu", t, motion[:3], motion[3:]
        elif tag == b"F":
            camera, t, _, key, width, height = unpack(stream, "<Idfqii")
            if width <= 0 or height <= 0:
                raise ValueError(f"a {width}x{height} image; the recording is damaged")
            yield "frame", camera, t, key, width, height, read(stream, width * height)
        elif tag == b"E":
            return
        else:
            raise ValueError(f"unknown record {tag!r}; the recording is damaged")


def convert(source, bag):
    """Write one bag; return what went in, and what is worth a warning."""
    import numpy as np
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore

    types = get_typestore(Stores.ROS1_NOETIC)
    Header, Time = types.types["std_msgs/msg/Header"], types.types["builtin_interfaces/msg/Time"]
    Image, Imu = types.types["sensor_msgs/msg/Image"], types.types["sensor_msgs/msg/Imu"]
    Vector3, Quaternion = types.types["geometry_msgs/msg/Vector3"], types.types["geometry_msgs/msg/Quaternion"]
    unknown = np.array([-1.0] + [0.0] * 8)  # sensor_msgs/Imu: no orientation here
    no_covariance = np.zeros(9)

    connections, counts, span, names = {}, {}, {}, {}
    waiting, paired = {}, 0  # frames by sync key, until the other camera's comes

    def put(topic, kind, t, frame_id, message):
        if not (math.isfinite(t) and 0 <= t < 2**32):
            raise ValueError(f"{topic}: {t} s does not fit a ROS time stamp")
        if topic not in connections:
            connections[topic] = writer.add_connection(topic, kind.__msgtype__, typestore=types)
        # Split before scaling: nanoseconds since 1970 do not fit a double.
        seconds = int(t)
        nanoseconds = round((t - seconds) * 1e9)
        seconds, nanoseconds = seconds + nanoseconds // 10**9, nanoseconds % 10**9
        n = counts[topic] = counts.get(topic, 0) + 1
        span[topic] = (min(t, span.get(topic, (t, t))[0]), max(t, span.get(topic, (t, t))[1]))
        header = Header(n - 1, Time(seconds, nanoseconds), frame_id)
        writer.write(connections[topic], seconds * 10**9 + nanoseconds, types.serialize_ros1(message(header), kind.__msgtype__))

    warnings = []
    with Writer(bag) as writer, source.open("rb") as stream:
        try:
            for record in records(stream):
                if record[0] == "camera":
                    names[record[1]] = record[2]
                elif record[0] == "imu":
                    _, t, w, a = record
                    put("/imu0", Imu, t, "imu0", lambda header: Imu(
                        header, Quaternion(0.0, 0.0, 0.0, 1.0), unknown, Vector3(*w), no_covariance, Vector3(*a), no_covariance))
                else:
                    _, camera, t, key, width, height, pixels = record
                    put(f"/cam{camera}/image_raw", Image, t, f"cam{camera}", lambda header: Image(
                        header, height, width, "mono8", 0, width, np.frombuffer(pixels, np.uint8)))
                    if key >= 0 and len(names) > 1:
                        if waiting.pop(key, camera) == camera:
                            waiting[key] = camera
                        else:
                            paired += 1
        except CutOff:
            warnings.append("the recording is cut off; everything before the cut was converted")
    if len(names) > 1:
        alone = sum(counts.get(f"/cam{camera}/image_raw", 0) for camera in names) - 2 * paired
        if alone:
            warnings.append(f"{alone} image(s) without the other camera's")
    for topic in [f"/cam{camera}/image_raw" for camera in names] + ["/imu0"]:
        if topic not in counts:
            warnings.append(f"nothing on {topic}; Kalibr needs it")
    return counts, span, warnings


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("recording", type=Path, help=".ovss from d455_vio --record")
    parser.add_argument("bag", type=Path, nargs="?", help="default: the recording's name with .bag")
    args = parser.parse_args()
    bag = args.bag or args.recording.with_suffix(".bag")
    if bag.exists():
        parser.error(f"{bag} already exists; use another name, or delete it first")
    part = bag.with_name(bag.name + ".part")  # a bag that is there is a whole one
    try:
        part.unlink(missing_ok=True)
        counts, span, warnings = convert(args.recording, part)
        if not counts:
            raise ValueError("there is nothing in the recording")
        part.rename(bag)
    except ImportError as error:
        sys.exit(f"ovss_to_bag: {error}; python3 -m pip install rosbags")
    except (OSError, ValueError) as error:
        sys.exit(f"ovss_to_bag: {error}")
    finally:
        part.unlink(missing_ok=True)
    for topic, n in sorted(counts.items()):
        first, last = span[topic]
        rate = f", {(n - 1) / (last - first):.1f} Hz" if last > first else ""
        print(f"{topic}: {n} messages over {last - first:.1f} s{rate}")
    for warning in warnings:
        print(f"ovss_to_bag: warning: {warning}", file=sys.stderr)
    print(f"wrote {bag}")


if __name__ == "__main__":
    main()
