"""Render the TechFest start board through a known camera (test helper, OpenCV and numpy only)."""

import math

import cv2
import numpy as np

SQUARE = 0.05
SQUARES = (7, 6)       # along board x (the long side), along board y
PAPER_MARGIN = 0.04
SUPERSAMPLE = 3


class Camera:
    """A pinhole camera with plumb-bob distortion; rays are computed once per camera."""

    def __init__(self, width, height, fx, fy, cx, cy, distortion):
        self.size = (width, height)
        self.k = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])
        self.d = np.array(distortion, dtype=np.float64)
        offsets = (np.arange(SUPERSAMPLE) + 0.5) / SUPERSAMPLE - 0.5
        u, v = np.meshgrid(np.arange(width), np.arange(height))
        shape = (height, width, SUPERSAMPLE, SUPERSAMPLE)
        pixels = np.stack([
            np.broadcast_to(u[:, :, None, None] + offsets[None, None, None, :], shape),
            np.broadcast_to(v[:, :, None, None] + offsets[None, None, :, None], shape)], axis=-1)
        flat = pixels.reshape(-1, 1, 2).astype(np.float64)
        criteria = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-12)
        # The default 5 iterations leave pixels of error at the edge of a distorted image.
        normalized = cv2.undistortPointsIter(
            flat, self.k, self.d, None, None, criteria).reshape(-1, 2)
        self.rays = np.hstack([normalized, np.ones((len(normalized), 1))])

    def render(self, board_from_camera_rotation, board_origin_in_camera):
        """Image of the board whose frame is given in camera coordinates.

        ``X_camera = R @ X_board + t``; the board frame has x along the 7-square side, y along
        the 6-square side and z = 0 on the board.
        """
        rotation = np.asarray(board_from_camera_rotation, dtype=np.float64)
        translation = np.asarray(board_origin_in_camera, dtype=np.float64)
        width, height = self.size
        # Ray (direction d) hits the board plane where (R^T (lambda d - t))_z = 0.
        plane_z_t = (rotation.T @ translation)[2]
        plane_z_d = self.rays @ rotation[:, 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            scale = plane_z_t / plane_z_d
        hit = (self.rays * scale[:, None] - translation) @ rotation   # R^T (lambda d - t)
        bx, by = hit[:, 0], hit[:, 1]
        valid = scale > 0
        pattern_x, pattern_y = SQUARES[0] * SQUARE, SQUARES[1] * SQUARE
        in_pattern = valid & (bx >= 0) & (bx < pattern_x) & (by >= 0) & (by < pattern_y)
        in_paper = valid & (bx >= -PAPER_MARGIN) & (bx < pattern_x + PAPER_MARGIN) \
            & (by >= -PAPER_MARGIN) & (by < pattern_y + PAPER_MARGIN)
        colour = np.full(len(bx), 60.0)                  # dark floor
        colour[in_paper] = 235.0                         # white paper
        parity = (np.floor(bx[in_pattern] / SQUARE) + np.floor(by[in_pattern] / SQUARE)) % 2
        colour[in_pattern] = np.where(parity == 0, 25.0, 235.0)
        image = colour.reshape(height, width, SUPERSAMPLE, SUPERSAMPLE).mean(axis=(2, 3))
        return np.clip(image, 0, 255).astype(np.uint8)


def rotation_xyz(rx, ry, rz):
    """R = Rz(rz) @ Ry(ry) @ Rx(rx)."""
    cx, sx, cy, sy, cz, sz = (math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry),
                              math.cos(rz), math.sin(rz))
    rx_m = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    ry_m = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    rz_m = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return rz_m @ ry_m @ rx_m


# Board centre in the board frame, and the optical-from-board pose that looks at it.
BOARD_CENTRE = np.array([SQUARES[0] * SQUARE / 2, SQUARES[1] * SQUARE / 2, 0.0])


def view_of_board(distance, tilt_x, tilt_y, spin, shift=(0.0, 0.0)):
    """Board pose in the camera frame for an intrinsics photo.

    The board centre is ``distance`` metres ahead, moved by ``shift`` (x right, y down), tilted
    about the camera x and y axes by ``tilt_x`` and ``tilt_y`` and spun by ``spin`` in its plane.
    """
    rotation = rotation_xyz(tilt_x, tilt_y, spin)
    centre_in_camera = np.array([shift[0], shift[1], distance])
    translation = centre_in_camera - rotation @ BOARD_CENTRE
    return rotation, translation


def board_on_floor_to_camera(camera_rotation_base, camera_position_base, board_rotation_base,
                             board_origin_base):
    """Board pose in the camera frame, given the camera pose and the board pose in base_link.

    ``camera_rotation_base`` is R_base_optical, ``camera_position_base`` the lens position;
    ``X_base = board_rotation_base @ X_board + board_origin_base``.
    """
    rotation = camera_rotation_base.T @ board_rotation_base
    translation = camera_rotation_base.T @ (np.asarray(board_origin_base)
                                            - np.asarray(camera_position_base))
    return rotation, translation
