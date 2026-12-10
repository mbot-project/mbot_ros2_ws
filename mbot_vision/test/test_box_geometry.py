import math

import numpy as np
import pytest

from mbot_vision.box_geometry import CrateModel, build_crates, observe_face, outer_tag_id

K = np.array([[630.0, 0.0, 320.0], [0.0, 630.0, 240.0], [0.0, 0.0, 1.0]])

# camera pose from the urdf (optical frame)
R_ROBOT_CAM = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
T_ROBOT_CAM = np.array([0.058, 0.0, 0.071])

MODEL = CrateModel(tag_size=0.054, inner_tag_size=0.0108, fork_length=0.12, width=0.08, approach_distance=0.30)


def tag_corners(center, normal_yaw, size, noise=0.0, rng=None):
    normal = np.array([math.cos(normal_yaw), math.sin(normal_yaw), 0.0])
    up = np.array([0.0, 0.0, 1.0])
    right = np.cross(up, normal)
    half = size / 2.0
    corners = [center - right * half - up * half, center + right * half - up * half,
               center + right * half + up * half, center - right * half + up * half]
    pixels = []
    for corner in corners:
        cam = R_ROBOT_CAM.T @ (corner - T_ROBOT_CAM)
        assert cam[2] > 0
        pixels.append([K[0, 0] * cam[0] / cam[2] + K[0, 2], K[1, 1] * cam[1] / cam[2] + K[1, 2]])
    pixels = np.array(pixels)
    if noise:
        pixels += rng.normal(0.0, noise, pixels.shape)
    return pixels


def crate_face(center, crate_yaw, side, model, height=0.05):
    # sides 0 and 2 are fork sides
    yaw = crate_yaw + side * math.pi / 2.0
    depth = model.fork_length if side % 2 == 0 else model.width
    position = np.array([center[0] + math.cos(yaw) * depth / 2.0, center[1] + math.sin(yaw) * depth / 2.0, height])
    return position, yaw


def angle_error(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def test_tag_id_mapping():
    ids = [1, 2, 3, 4, 5, 6, 7, 8]
    assert outer_tag_id(3, ids, True) == (3, False)
    assert outer_tag_id(30, ids, True) == (3, True)
    assert outer_tag_id(30, ids, False) is None
    assert outer_tag_id(9, ids, True) is None
    assert outer_tag_id(90, ids, True) is None


@pytest.mark.parametrize('distance', [0.25, 0.4, 0.6])
@pytest.mark.parametrize('yaw_offset_deg', [-35.0, -10.0, 0.0, 20.0, 40.0])
@pytest.mark.parametrize('lateral', [-0.08, 0.0, 0.1])
def test_fork_face(distance, yaw_offset_deg, lateral):
    normal_yaw = math.pi + math.radians(yaw_offset_deg)
    position = np.array([distance, lateral, 0.05])
    face = observe_face(3, False, tag_corners(position, normal_yaw, MODEL.tag_size), MODEL.tag_size, K,
                        R_ROBOT_CAM, T_ROBOT_CAM)
    assert face is not None and face.box_id == 2 and face.fork_side
    assert np.linalg.norm(face.position - position) < 0.002
    assert angle_error(math.atan2(face.normal[1], face.normal[0]), normal_yaw) < math.radians(1.0)

    crate = build_crates([face], MODEL, T_ROBOT_CAM)[0]
    true_center = position - np.array([math.cos(normal_yaw), math.sin(normal_yaw), 0.0]) * MODEL.fork_length / 2.0
    assert np.linalg.norm(crate.center - true_center) < 0.004
    assert crate.approach_certain
    expected_approach = position + np.array([math.cos(normal_yaw), math.sin(normal_yaw), 0.0]) * MODEL.approach_distance
    assert np.linalg.norm(crate.approach_position[:2] - expected_approach[:2]) < 0.008
    assert crate.approach_position[2] == 0.0
    assert angle_error(crate.approach_yaw, normal_yaw + math.pi) < math.radians(1.0)


def test_reversed_corners():
    normal_yaw = math.pi + math.radians(15.0)
    position = np.array([0.35, 0.03, 0.05])
    corners = tag_corners(position, normal_yaw, MODEL.tag_size)[::-1]
    face = observe_face(1, False, corners, MODEL.tag_size, K, R_ROBOT_CAM, T_ROBOT_CAM)
    assert face is not None
    assert np.linalg.norm(face.position - position) < 0.002
    assert angle_error(math.atan2(face.normal[1], face.normal[0]), normal_yaw) < math.radians(1.5)


def test_non_fork_face():
    crate_center = np.array([0.5, 0.0])
    crate_yaw = math.radians(90.0)
    position, normal_yaw = crate_face(crate_center, crate_yaw, 1, MODEL)
    assert angle_error(normal_yaw, math.pi) < 1e-6
    face = observe_face(4, False, tag_corners(position, normal_yaw, MODEL.tag_size), MODEL.tag_size, K,
                        R_ROBOT_CAM, T_ROBOT_CAM)
    crate = build_crates([face], MODEL, T_ROBOT_CAM)[0]
    assert crate.box_id == 2 and not crate.face.fork_side and not crate.approach_certain
    assert np.linalg.norm(crate.center[:2] - crate_center) < 0.005
    reach = MODEL.fork_length / 2.0 + MODEL.approach_distance
    assert abs(abs(crate.approach_position[1]) - reach) < 0.01
    assert abs(crate.approach_position[0] - crate_center[0]) < 0.01
    to_crate = math.atan2(crate_center[1] - crate.approach_position[1], crate_center[0] - crate.approach_position[0])
    assert angle_error(crate.approach_yaw, to_crate) < math.radians(2.0)


def test_two_sides_merge():
    crate_center = np.array([0.45, 0.02])
    crate_yaw = math.radians(140.0)
    faces = []
    for side, tag_id in ((0, 5), (1, 6)):
        position, normal_yaw = crate_face(crate_center, crate_yaw, side, MODEL)
        faces.append(observe_face(tag_id, False, tag_corners(position, normal_yaw, MODEL.tag_size), MODEL.tag_size,
                                  K, R_ROBOT_CAM, T_ROBOT_CAM))
    assert all(f is not None for f in faces)
    crates = build_crates(faces, MODEL, T_ROBOT_CAM)
    assert len(crates) == 1
    crate = crates[0]
    assert crate.box_id == 3 and crate.face.tag_id == 5 and crate.approach_certain
    assert crate.visible_tags == [5, 6]
    assert np.linalg.norm(crate.center[:2] - crate_center) < 0.005
    assert angle_error(crate.fork_yaw, crate_yaw) < math.radians(1.5)


def test_same_tag_two_crates():
    faces = []
    for position in (np.array([0.35, -0.10, 0.05]), np.array([0.60, 0.12, 0.05])):
        faces.append(observe_face(1, False, tag_corners(position, math.pi, MODEL.tag_size), MODEL.tag_size, K,
                                  R_ROBOT_CAM, T_ROBOT_CAM))
    crates = build_crates(faces, MODEL, T_ROBOT_CAM)
    assert [c.box_id for c in crates] == [1, 1]
    assert crates[0].face.distance < crates[1].face.distance


def test_inner_tag():
    position = np.array([0.16, 0.0, 0.06])
    inner = observe_face(7, True, tag_corners(position, math.pi, MODEL.inner_tag_size), MODEL.inner_tag_size, K,
                         R_ROBOT_CAM, T_ROBOT_CAM)
    assert inner is not None and np.linalg.norm(inner.position - position) < 0.002
    crates = build_crates([inner], MODEL, T_ROBOT_CAM)
    assert len(crates) == 1 and crates[0].box_id == 4 and crates[0].face.inner

    outer = observe_face(7, False, tag_corners(position, math.pi, MODEL.tag_size), MODEL.tag_size, K,
                         R_ROBOT_CAM, T_ROBOT_CAM)
    crates = build_crates([inner, outer], MODEL, T_ROBOT_CAM)
    assert len(crates) == 1 and not crates[0].face.inner and crates[0].visible_tags == [7]


def test_flat_tag_rejected():
    center = np.array([0.4, 0.0, 0.0])
    half = MODEL.tag_size / 2.0
    corners = []
    for dx, dy in ((-half, half), (-half, -half), (half, -half), (half, half)):
        cam = R_ROBOT_CAM.T @ (center + np.array([dx, dy, 0.0]) - T_ROBOT_CAM)
        corners.append([K[0, 0] * cam[0] / cam[2] + K[0, 2], K[1, 1] * cam[1] / cam[2] + K[1, 2]])
    assert observe_face(1, False, np.array(corners), MODEL.tag_size, K, R_ROBOT_CAM, T_ROBOT_CAM) is None


def test_pixel_noise():
    rng = np.random.default_rng(7)
    for distance, position_limit in ((0.3, 0.01), (0.5, 0.03)):
        position_errors, yaw_errors = [], []
        for _ in range(300):
            normal_yaw = math.pi + math.radians(rng.uniform(-35.0, 35.0))
            position = np.array([distance, rng.uniform(-0.08, 0.08), 0.05])
            face = observe_face(1, False, tag_corners(position, normal_yaw, MODEL.tag_size, 0.5, rng),
                                MODEL.tag_size, K, R_ROBOT_CAM, T_ROBOT_CAM)
            assert face is not None
            position_errors.append(np.linalg.norm(face.position - position))
            yaw_errors.append(math.degrees(angle_error(math.atan2(face.normal[1], face.normal[0]), normal_yaw)))
        print(f'\n  {distance:.1f} m: position error median {np.median(position_errors) * 100:.2f} cm, '
              f'95% {np.percentile(position_errors, 95) * 100:.2f} cm; yaw error median {np.median(yaw_errors):.1f} deg, '
              f'95% {np.percentile(yaw_errors, 95):.1f} deg, over 20 deg in {np.mean(np.array(yaw_errors) > 20) * 100:.0f}%')
        assert np.percentile(position_errors, 95) < position_limit
