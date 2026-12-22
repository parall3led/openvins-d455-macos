"""End-to-end check of the stereo IR path without a camera.

  python tests/stereo_replay_check.py make STREAM.ovss
      Write a synthetic D455-like stereo stream: two 848x480 IR views of a
      textured scene (right view shifted by the stereo disparity), one shared
      hardware key per pair, and a camera in FRD IMU axes, pitched 10 degrees
      as a hand or a cradle would hold it, that rests for 3 s and is then
      bumped while the view pans.

  python tests/stereo_replay_check.py check RESULTS.ovvr CHAIN.yaml
      Verify what ov_msckf_replay made of it (via d455_vio --replay, with or
      without --stereo): every frame and IMU sample consumed, a clean end,
      camera-from-IMU extrinsics in the estimator state equal to the Kalibr
      chain the run was given, and every used camera tracked.
      Mono (IR-left, the default): a static initialization. The fork's stock
      5 degree tilt gate would refuse this camera; patches/0002 opens it.
      Two cameras: grouped by forced sync, one update
      per pair. (Two-camera runs of this synthetic scene do not initialize
      in the pinned fork; that is reported, not asserted.)

Needs numpy, opencv-python-headless (for the chain) and UPSTREAM_DIR
pointing at the staged open_vins tree (for zstudio's stream module).
"""
import os
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(os.environ["UPSTREAM_DIR"]) / "zstudio/src"))
from zstudio.stream import (  # noqa: E402
    SensorStreamWriter,
    VioEnd,
    VioMessage,
    VioState,
    VioTracks,
    read_results,
)

WIDTH, HEIGHT, FPS, IMU_HZ, SECONDS, REST = 848, 480, 30, 200, 6.0, 3.0
N_FRAMES = int(SECONDS * FPS)
N_IMU = int(SECONDS * IMU_HZ)
DISPARITY_PX = 12
T0 = 10.0
PITCH = np.deg2rad(10.0)


def scene():
    rng = np.random.default_rng(455)
    blocks = rng.integers(0, 256, size=(HEIGHT // 8 + 1, (WIDTH + DISPARITY_PX) // 8 + 1), dtype=np.uint8)
    tex = np.kron(blocks, np.ones((8, 8), dtype=np.uint8))[:HEIGHT, : WIDTH + DISPARITY_PX]
    left = np.ascontiguousarray(tex[:, DISPARITY_PX:])
    right = np.ascontiguousarray(tex[:, :WIDTH])  # a point at u in left sits at u - d in right
    return left, right


def make(path):
    left, right = scene()
    rng = np.random.default_rng(1)
    k = {"k": [425.75, 425.5, 423.5, 241.25], "d": [0.0, 0.0, 0.0, 0.0]}
    events = [(T0 + i / IMU_HZ, 0, i) for i in range(N_IMU)]
    events += [(T0 + 0.001 + i / FPS, 1, i) for i in range(N_FRAMES)]
    events.sort()
    with open(path, "wb") as f:
        w = SensorStreamWriter(f)
        w.camera(0, WIDTH, HEIGHT, k, 0.0, "d455_ir_left")
        w.camera(1, WIDTH, HEIGHT, k, 0.0, "d455_ir_right")
        for t, kind, _ in events:
            moving = t > T0 + REST
            if kind == 0:
                accel = -9.81 * np.array([-np.sin(PITCH), 0.0, np.cos(PITCH)])  # FRD, at rest
                if moving:
                    accel += rng.normal(0.0, 3.0, 3)
                w.imu(t, rng.normal(0.0, 0.01, 3), accel)
            else:
                key = int(round(t * 1e9))
                pan = int(max(0.0, t - T0 - REST) * 40)  # px, the view moves with the bump
                w.frame(0, t, 0.004, np.roll(left, pan, axis=1), sync_ns=key)
                w.frame(1, t, 0.004, np.roll(right, pan, axis=1), sync_ns=key)
        w.end()
    print(f"wrote {path}: {N_FRAMES} stereo pairs, {N_IMU} IMU samples")


def jpl_to_rot(q):
    """OpenVINS quat_2_Rot: JPL q = [x, y, z, w] -> R (here R_ItoC)."""
    qv, w = np.asarray(q[:3]), q[3]
    skew = np.array([[0, -qv[2], qv[1]], [qv[2], 0, -qv[0]], [-qv[1], qv[0], 0]])
    return (2 * w * w - 1) * np.eye(3) - 2 * w * skew + 2 * np.outer(qv, qv)


def chain_transforms(path):
    import cv2

    fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    try:
        out = []
        for i in range(2):
            node = fs.getNode(f"cam{i}").getNode("T_cam_imu")
            out.append(np.array([[node.at(r).at(c).real() for c in range(4)] for r in range(4)]))
        return out
    finally:
        fs.release()


def check(results_path, chain_path):
    with open(results_path, "rb") as f:
        records = list(read_results(f))
    messages = [r for r in records if isinstance(r, VioMessage)]
    for m in messages:
        print(f"[{m.level}] {m.text}")
    errors = [m.text for m in messages if m.level >= 2]
    assert not errors, errors
    assert isinstance(records[-1], VioEnd) and records[-1].ok, "result stream did not end cleanly"

    cams = [m.text for m in messages if m.text.startswith("cameras:")]
    # The pinned fork disables stereo association: two synchronized mono views.
    assert cams in (["cameras: 1, asynchronous"], ["cameras: 2, forced sync"]), cams
    ncam = int(cams[0].split()[1].rstrip(","))

    finished = [m.text for m in messages if m.text.startswith("finished:")]
    assert len(finished) == 1, finished
    counts = dict(
        (key, int(n))
        for n, key in re.findall(
            r"(\d+) (IMU|frames pushed|updates|dropped by the ingest|by track_frequency|non-monotonic IMU)",
            finished[0],
        )
    )
    assert counts["IMU"] == N_IMU, counts
    assert counts["non-monotonic IMU"] == 0, counts
    assert counts["frames pushed"] + counts["by track_frequency"] == ncam * N_FRAMES, counts
    assert counts["updates"] == counts["frames pushed"] // ncam, counts  # one update per pair

    states = [r for r in records if isinstance(r, VioState)]
    assert states and all(len(s.calib) == ncam for s in states)
    assert not states[0].initialized
    n_init = sum(s.initialized for s in states)
    if ncam == 1:
        assert n_init > 0, "static initialization never accepted the resting, tilted camera"
    tracked = {r.cam for r in records if isinstance(r, VioTracks) and len(r.ids) > 0}
    assert tracked == set(range(ncam)), f"tracks only for cameras {sorted(tracked)}"

    # The first state carries the calibration exactly as loaded from the chain.
    for cam, T in enumerate(chain_transforms(chain_path)[:ncam]):
        calib = states[0].calib[cam]
        np.testing.assert_allclose(calib.p_IinC, T[:3, 3], atol=1e-9)
        # OpenVINS re-orthonormalizes the float32-derived rotation (~1e-8); a
        # transposed or inverted rotation would be off by ~1e-1.
        np.testing.assert_allclose(jpl_to_rot(calib.q_ItoC), T[:3, :3], atol=1e-6)
    print(f"ok: {ncam} camera(s), {len(states)} states ({n_init} initialized), "
          f"{counts['frames pushed']} frames pushed, extrinsics as given")


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "make":
        make(sys.argv[2])
    elif len(sys.argv) == 4 and sys.argv[1] == "check":
        check(sys.argv[2], sys.argv[3])
    else:
        sys.exit(__doc__)
