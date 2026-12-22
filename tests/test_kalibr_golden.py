"""The golden Kalibr chain (written by test_kalibr_chain, checked byte-for-byte
there) read back with OpenCV, the parser OpenVINS uses, and checked against
the physical D455 geometry it is supposed to describe."""
from pathlib import Path

import cv2
import numpy as np
import pytest

GOLDEN = Path(__file__).parent / "data/kalibr_imucam_d455_stereo_frd.yaml"


def seq(node, real=True):
    """A YAML flow sequence as an array (OpenVINS reads these element-wise)."""
    if node.empty():
        return None
    if node.at(0).isSeq():
        return np.array([seq(node.at(r), real) for r in range(node.size())])
    if real:
        assert all(node.at(i).isReal() for i in range(node.size())), "integer node where a real is expected"
        return np.array([node.at(i).real() for i in range(node.size())])
    return [int(node.at(i).real()) for i in range(node.size())]


@pytest.fixture(scope="module")
def chain():
    fs = cv2.FileStorage(str(GOLDEN), cv2.FILE_STORAGE_READ)
    assert fs.isOpened()
    cams = {}
    for i in range(2):
        node = fs.getNode(f"cam{i}")
        assert not node.empty()
        cams[i] = {
            "T_cam_imu": seq(node.getNode("T_cam_imu")),
            "T_cn_cnm1": seq(node.getNode("T_cn_cnm1")),
            "intrinsics": seq(node.getNode("intrinsics")),
            "distortion": seq(node.getNode("distortion_coeffs")),
            "model": node.getNode("distortion_model").string(),
            "resolution": seq(node.getNode("resolution"), real=False),
        }
    assert fs.getNode("cam2").empty()
    fs.release()
    return cams


def test_parses_like_openvins(chain):
    for cam in chain.values():
        assert cam["T_cam_imu"].shape == (4, 4)
        assert len(cam["intrinsics"]) == 4 and len(cam["distortion"]) == 4
        assert cam["model"] == "radtan"
        assert list(cam["resolution"]) == [848, 480]
    assert chain[0]["T_cn_cnm1"] is None
    assert chain[1]["T_cn_cnm1"].shape == (4, 4)


def test_rigid_transforms(chain):
    for T in [chain[0]["T_cam_imu"], chain[1]["T_cam_imu"], chain[1]["T_cn_cnm1"]]:
        R = T[:3, :3]
        # librealsense stores calibration as float32: orthonormal to ~1e-7
        np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-6)
        assert np.linalg.det(R) == pytest.approx(1.0, abs=1e-6)
        np.testing.assert_array_equal(T[3], [0, 0, 0, 1])


def test_stereo_pair(chain):
    # cam1_from_imu == cam1_from_cam0 @ cam0_from_imu
    np.testing.assert_allclose(
        chain[1]["T_cam_imu"], chain[1]["T_cn_cnm1"] @ chain[0]["T_cam_imu"], atol=1e-9
    )
    baseline = np.linalg.norm(chain[1]["T_cn_cnm1"][:3, 3])
    assert baseline == pytest.approx(0.095, abs=1e-3)
    # IR-right sits to the right (+x) of IR-left
    cam1_in_cam0 = np.linalg.inv(chain[1]["T_cn_cnm1"])[:3, 3]
    assert cam1_in_cam0[0] > 0.09


def test_frd_imu_axes(chain):
    # IMU axes frd: camera forward (optical +z) is IMU +x, camera down (+y)
    # is IMU +z, camera right (+x) is IMU +y -- within the few degrees of
    # rotation the fixture adds.
    R_imu_from_cam = chain[0]["T_cam_imu"][:3, :3].T
    for cam_axis, imu_axis in [((0, 0, 1), (1, 0, 0)), ((0, 1, 0), (0, 0, 1)), ((1, 0, 0), (0, 1, 0))]:
        cos = R_imu_from_cam @ np.array(cam_axis, float) @ np.array(imu_axis, float)
        assert cos > np.cos(np.deg2rad(5))
    # librealsense's CAD offset puts the D455 IMU ~3 cm from IR-left
    imu_in_cam = chain[0]["T_cam_imu"][:3, 3]
    assert 0.02 < np.linalg.norm(imu_in_cam) < 0.05
