import math
from dataclasses import dataclass, field
from typing import List

import cv2
import numpy as np


@dataclass
class CrateModel:
    tag_size: float = 0.054
    inner_tag_size: float = 0.0108
    fork_length: float = 0.10   # between the two fork sides
    width: float = 0.10         # between the other two sides
    approach_distance: float = 0.30


@dataclass
class Face:
    tag_id: int
    inner: bool
    position: np.ndarray
    normal: np.ndarray   # unit, in the floor plane, pointing out of the crate
    distance: float
    reprojection_error: float
    ambiguity: float

    @property
    def box_id(self):
        return (self.tag_id + 1) // 2

    @property
    def fork_side(self):
        return self.tag_id % 2 == 1


@dataclass
class Crate:
    box_id: int
    face: Face
    center: np.ndarray
    fork_direction: np.ndarray
    approach_position: np.ndarray
    approach_certain: bool
    visible_tags: List[int] = field(default_factory=list)

    @property
    def face_yaw(self):
        return math.atan2(self.face.normal[1], self.face.normal[0])

    @property
    def fork_yaw(self):
        return math.atan2(self.fork_direction[1], self.fork_direction[0])

    @property
    def approach_yaw(self):
        return math.atan2(-self.fork_direction[1], -self.fork_direction[0])


def outer_tag_id(tag_id, box_tag_ids, use_inner_tags):
    """Returns (tag id, is_inner) or None. Inner tags are numbered 10x the tag they sit in."""
    if tag_id in box_tag_ids:
        return tag_id, False
    if use_inner_tags and tag_id % 10 == 0 and tag_id // 10 in box_tag_ids:
        return tag_id // 10, True
    return None


def solve_tag_pose(corners_px, tag_size, camera_matrix):
    """Candidate (normal, t, error) poses in the camera frame, best first."""
    h = tag_size / 2.0
    object_points = np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])
    corners = np.asarray(corners_px, dtype=np.float64).reshape(4, 2)
    candidates = []
    # IPPE misses the true pose for one corner winding, so try both
    for image_points in (corners, corners[::-1].copy()):
        try:
            found, rvecs, tvecs, errors = cv2.solvePnPGeneric(
                object_points, image_points, camera_matrix, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        except cv2.error:
            continue
        if not found:
            continue
        for rvec, tvec, error in zip(rvecs, tvecs, np.asarray(errors).reshape(-1)):
            t = np.asarray(tvec, dtype=np.float64).reshape(3)
            if t[2] <= 0.0 or not np.all(np.isfinite(t)):
                continue
            R, _ = cv2.Rodrigues(rvec)
            n = R[:, 2]
            if np.dot(n, t) > 0.0:
                n = -n  # point back at the camera
            candidates.append((n, t, float(error)))
    candidates.sort(key=lambda c: c[2])
    return candidates


def observe_face(tag_id, inner, corners_px, tag_size, camera_matrix, R_out_cam, t_out_cam):
    candidates = solve_tag_pose(corners_px, tag_size, camera_matrix)
    if not candidates:
        return None

    best = candidates[0]
    ambiguity = 0.0
    # the mirrored pose, if there is one
    other = next((c for c in candidates[1:] if np.dot(c[0], best[0]) < 0.996), None)
    if other is not None:
        ambiguity = min(1.0, best[2] / other[2]) if other[2] > 1e-9 else 1.0
        # crate sides are vertical, so prefer the more upright pose when both fit
        tilt_best = abs((R_out_cam @ best[0])[2])
        tilt_other = abs((R_out_cam @ other[0])[2])
        if ambiguity > 0.7 and tilt_other + 0.1 < tilt_best:
            best = other

    n_cam, t, error = best
    n = R_out_cam @ n_cam
    flat = np.array([n[0], n[1], 0.0])
    length = float(np.linalg.norm(flat))
    if length < 0.3:
        return None  # tag lying flat
    return Face(tag_id=tag_id, inner=inner, position=R_out_cam @ t + t_out_cam, normal=flat / length,
                distance=float(np.linalg.norm(t)), reprojection_error=error, ambiguity=ambiguity)


def drop_duplicate_inner_tags(faces, same_tag_distance=0.03):
    outers = [f for f in faces if not f.inner]
    kept = list(outers)
    for f in faces:
        if not f.inner:
            continue
        if any(o.tag_id == f.tag_id and np.linalg.norm(o.position - f.position) < same_tag_distance
               for o in outers):
            continue
        kept.append(f)
    return kept


def face_center(face, model):
    depth = model.fork_length if face.fork_side else model.width
    return face.position - face.normal * (depth / 2.0)


def build_crates(faces, model, camera_position, merge_distance=0.10):
    faces = drop_duplicate_inner_tags(faces)

    # two crates can share a box id (red and green), so group by position too
    groups = []
    for f in sorted(faces, key=lambda f: f.distance):
        c = face_center(f, model)
        for g in groups:
            if g[0].box_id == f.box_id and np.linalg.norm(face_center(g[0], model) - c) < merge_distance:
                g.append(f)
                break
        else:
            groups.append([f])

    crates = []
    reach = model.fork_length / 2.0 + model.approach_distance
    for g in groups:
        primary = min(g, key=lambda f: (not f.fork_side, f.inner, f.distance))
        center = np.mean([face_center(f, model) for f in g], axis=0)
        if primary.fork_side:
            fork_direction = primary.normal
        else:
            # slots are on the neighbouring sides, pick the closer one
            left = np.array([-primary.normal[1], primary.normal[0], 0.0])
            fork_direction = min([left, -left],
                                 key=lambda d: np.linalg.norm(center + d * reach - camera_position))
        approach = center + fork_direction * reach
        approach[2] = 0.0
        crates.append(Crate(box_id=primary.box_id, face=primary, center=center, fork_direction=fork_direction,
                            approach_position=approach, approach_certain=primary.fork_side,
                            visible_tags=sorted({f.tag_id for f in g})))
    crates.sort(key=lambda c: (c.box_id, c.face.distance))
    return crates
