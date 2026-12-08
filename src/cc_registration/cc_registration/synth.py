"""Render synthetic camera images of the board with its ArUco tags (for tests and self-checks).

Only what registration needs: a table, the wood hexagon, dark inserts and the three tags with a
white quiet zone, seen by a pinhole camera (no distortion). Optional blur and pixel noise.
"""

import cv2
import numpy as np

from cc_tools import transforms as tf
from cc_tools.aruco_compat import get_dictionary
from cc_registration.core import project_board_points, tag_models

# RealSense D435i colour stream at 1280x720 (approximately the factory intrinsics)
DEFAULT_K = np.array([[910.0, 0.0, 640.0], [0.0, 910.0, 360.0], [0.0, 0.0, 1.0]])
DEFAULT_SIZE = (1280, 720)


def marker_image(dict_name, tag_id, side_px=280):
    d = get_dictionary(dict_name)
    if hasattr(cv2.aruco, 'generateImageMarker'):
        return cv2.aruco.generateImageMarker(d, int(tag_id), side_px)
    return cv2.aruco.drawMarker(d, int(tag_id), side_px)


def look_down_pose(height=0.8, yaw_deg=0.0, offset_xy=(0.0, 0.0), tilt_deg=(0.0, 0.0)):
    """T_cam_board for a camera `height` m above the board centre (+offset), optical axis
    pointing down, rotated yaw_deg about the vertical, plus a small tilt (about x, y)."""
    # camera looking straight down: optical z = -board z, optical x = board x, optical y = -board y
    R_board_cam = np.diag([1.0, -1.0, -1.0])
    R_board_cam = tf.rot_z(np.radians(yaw_deg)) @ R_board_cam
    tx, ty = (np.radians(a) for a in tilt_deg)
    R_board_cam = R_board_cam @ tf.so3_exp([tx, 0, 0]) @ tf.so3_exp([0, ty, 0])
    T_board_cam = tf.make_T(R_board_cam, [offset_xy[0], offset_xy[1], height])
    return tf.inv(T_board_cam)


def _fill(img, pts_px, colour):
    cv2.fillPoly(img, [np.round(pts_px * 16).astype(np.int32)], colour, lineType=cv2.LINE_AA,
                 shift=4)


def render(board, T_cam_board, K=DEFAULT_K, size=DEFAULT_SIZE, hide_tags=(), noise_px=2.0,
           blur=0.8, seed=0):
    """Greyscale uint8 image of the board. hide_tags: tag ids to leave out (occlusion)."""
    w, h = size
    img = np.full((h, w), 70, np.uint8)                                   # table
    outline = np.column_stack([board.outline, np.zeros(len(board.outline))])
    _fill(img, project_board_points(outline, T_cam_board, K), 165)       # wood
    ang = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    ring = 0.016 * np.column_stack([np.cos(ang), np.sin(ang), np.zeros_like(ang)])
    for x, y in board.xy:                                                 # black inserts
        _fill(img, project_board_points(ring + [x, y, 0.0], T_cam_board, K), 25)

    dict_name = board.data['tag_detection']['aruco_dictionary']
    for tag_id, m in tag_models(board).items():
        if tag_id in hide_tags:
            continue
        c = m.corners.mean(axis=0)
        quiet = c + 1.5 * (m.corners - c)                                 # white paper around it
        _fill(img, project_board_points(quiet, T_cam_board, K), 245)
        mk = marker_image(dict_name, tag_id)
        s = mk.shape[0]
        src = np.float32([[-0.5, -0.5], [s - 0.5, -0.5], [s - 0.5, s - 0.5], [-0.5, s - 0.5]])
        dst = np.float32(project_board_points(m.corners, T_cam_board, K))
        H = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(mk, H, (w, h), flags=cv2.INTER_AREA)
        mask = cv2.warpPerspective(np.full_like(mk, 255), H, (w, h), flags=cv2.INTER_AREA)
        a = mask.astype(float) / 255.0
        img = (img * (1 - a) + warped * a).astype(np.uint8)

    if blur > 0:
        img = cv2.GaussianBlur(img, (0, 0), blur)
    if noise_px > 0:
        rng = np.random.default_rng(seed)
        img = np.clip(img + rng.normal(0, noise_px, img.shape), 0, 255).astype(np.uint8)
    return img


def render_depth(board, T_cam_board, K=DEFAULT_K, size=DEFAULT_SIZE, noise_m=0.0, seed=0):
    """Depth (metres) of the plane z=0 of the board, 0 outside the board outline."""
    w, h = size
    v, u = np.mgrid[0:h, 0:w].astype(float)
    rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], axis=-1)
    T_board_cam = tf.inv(T_cam_board)
    R, t = T_board_cam[:3, :3], T_board_cam[:3, 3]
    dz = rays @ R[2]                       # board-frame z component of each ray
    with np.errstate(divide='ignore', invalid='ignore'):
        s = -t[2] / dz                     # ray parameter where board z = 0 (= camera depth)
    depth = np.where(s > 0, s, 0.0)
    rng = np.random.default_rng(seed)
    if noise_m > 0:
        depth = np.where(depth > 0, depth + rng.normal(0, noise_m, depth.shape), 0.0)
    return depth
