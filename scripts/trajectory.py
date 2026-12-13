"""Sanity checks for a short out-and-back D455 motion trial."""
import argparse
from contextlib import nullcontext
import os
from pathlib import Path
import sys

import numpy as np


def report_results(path, emit=print):
    """Use the same OVVR reader as the upstream replay viewer."""
    upstream = Path(os.environ.get("UPSTREAM_DIR", Path(__file__).resolve().parents[1] / "build/upstream"))
    sys.path.insert(0, str(upstream / "zstudio/src"))
    from zstudio.stream import read_results, VioEnd, VioState, VioTracks, VioMessage

    tracks, states = [], []
    complete = False
    with path.open("rb") as stream:
        for record in read_results(stream):
            if isinstance(record, VioTracks):
                tracks.append((record.t, len(record.ids)))
            elif isinstance(record, VioMessage):
                emit(f"OpenVINS: {record.text}")
            elif isinstance(record, VioState) and record.initialized:
                states.append((record.t, record.n_msckf, record.n_slam, np.linalg.norm(record.sigma_pos), record.zupt))
            elif isinstance(record, VioEnd):
                complete = record.ok
    if not complete:
        raise ValueError("Incomplete or unsuccessful OpenVINS result stream")
    if tracks:
        view_time, counts = np.asarray(tracks).T
        emit(f"Tracked keypoints per view: median {np.median(counts):.0f}, {(counts == 0).sum()} empty views")
    if states:
        times, msckf, slam, sigma, zupt = np.asarray(states).T
        empty = (msckf == 0) & (slam == 0) & (zupt == 0)
        emit(f"Initialized states: {len(states)}, zero velocity: {int(zupt.sum())}, "
             f"no reported MSCKF or SLAM features outside zero velocity: {int(empty.sum())}")
        emit(f"Position sigma norm: first {sigma[0]:.3f} m, final {sigma[-1]:.3f} m")
        emit("5 s bins from first pose | median tracks | median MSCKF | median SLAM | peak position sigma norm (m)")
        bins = np.floor((times - times[0]) / 5)
        for index in np.unique(bins):
            selected = bins == index
            views = counts[np.floor((view_time - times[0]) / 5) == index] if tracks else []
            median = f"{np.median(views):.1f}" if len(views) else "n/a"
            emit(f"{index * 5:5.0f} s | {median} | {np.median(msckf[selected]):.1f} | "
                 f"{np.median(slam[selected]):.1f} | {sigma[selected].max():.3f}")


def validate_motion(path, emit=print):
    with (nullcontext(path) if hasattr(path, "read") else open(path)) as stream:
        if not any(line.partition("#")[0].strip() for line in stream):
            raise ValueError("No poses exported. Check whether OpenVINS stayed in zero-velocity mode after initialization.")
        stream.seek(0)
        poses = np.loadtxt(stream, ndmin=2)
    if poses.shape[1] != 8 or not np.isfinite(poses).all():
        raise ValueError("Expected finite TUM poses")
    t, xyz = poses[:, 0], poses[:, 1:4]
    if not np.allclose(np.linalg.norm(poses[:, 4:], axis=1), 1, atol=.01):
        raise ValueError("Invalid orientation quaternion")
    dt = np.diff(t)
    if len(t) < 100 or t[-1] - t[0] < 8 or np.any(dt <= 0) or dt.max() > .5:
        raise ValueError(f"Insufficient continuous tracking ({len(t)} poses, {t[-1]-t[0]:.2f} s)")
    distance = np.linalg.norm(xyz - xyz[0], axis=1)
    speed = np.linalg.norm(np.diff(xyz, axis=0), axis=1) / dt
    excursion = distance.max()
    residual = np.median(distance[t >= t[-1] - 1])
    emit(f"{len(t)} poses over {t[-1]-t[0]:.2f} s, longest gap {dt.max():.3f} s")
    emit(f"XYZ span (m) {np.ptp(xyz, axis=0)}")
    emit(f"Peak excursion {excursion:.3f} m, return error {residual:.3f} m, peak speed {speed.max():.2f} m/s")
    # The guided trial reserves at least eight seconds after HOLD STILL.
    # Compare positions directly so tangential drift is visible too.
    hold = xyz[t >= t[-1] - 4]
    drift = np.linalg.norm(hold - hold[0], axis=1).max()
    emit(f"Maximum displacement during final 4 s: {drift:.3f} m")
    outside = np.flatnonzero(distance > 1.5)
    if outside.size:
        emit(f"First exceeded 1.5 m at {t[outside[0]] - t[0]:.2f} s after first pose")
    if drift > .15:
        raise ValueError("Excessive final displacement. Check drift or movement during the return hold.")
    if not .15 <= excursion <= 1.5 or speed.max() > 4:
        raise ValueError("Motion inconsistent with the requested short handheld trial")
    if residual > max(.12, .35 * excursion):
        raise ValueError("Poor return to start. Check drift and physical return position.")
    # A tilted straight line can span all three world axes. Check the
    # thickness of the path along its least variable principal direction.
    centered = xyz - xyz.mean(axis=0)
    axes = np.linalg.svd(centered, full_matrices=False)[2]
    spans = np.ptp(np.percentile(centered @ axes.T, [5, 95], axis=0), axis=0)
    emit(f"Central 90% spans along principal axes (m) {spans}")
    if spans.min() < .03:
        raise ValueError("Insufficient 3D motion. Move right, up and forward in separate legs.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory", type=Path, help="guided trial TUM file")
    path = parser.parse_args().trajectory
    try:
        results = path.with_suffix(".ovvr")
        if results.is_file():
            report_results(results)
        validate_motion(path)
    except (OSError, ValueError, EOFError) as exc:
        raise SystemExit(f"Trial failed: {exc}")
    print("Guided trajectory check passed")
