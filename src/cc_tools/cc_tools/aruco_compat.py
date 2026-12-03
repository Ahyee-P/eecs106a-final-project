"""ArUco detection that works with both the old (< 4.7) and new (>= 4.7) OpenCV APIs.

The lab container's OpenCV is 4.5.x (old API, as used by the lab aruco_node); newer installs
use cv2.aruco.ArucoDetector. Detection here is the only place that touches the difference.
"""

import cv2
import numpy as np

DICTIONARIES = [
    'DICT_4X4_50', 'DICT_4X4_100', 'DICT_4X4_250', 'DICT_4X4_1000',
    'DICT_5X5_50', 'DICT_5X5_100', 'DICT_5X5_250', 'DICT_5X5_1000',
    'DICT_6X6_50', 'DICT_6X6_100', 'DICT_6X6_250', 'DICT_6X6_1000',
    'DICT_7X7_50', 'DICT_7X7_100', 'DICT_7X7_250', 'DICT_7X7_1000',
    'DICT_ARUCO_ORIGINAL', 'DICT_APRILTAG_16h5', 'DICT_APRILTAG_25h9',
    'DICT_APRILTAG_36h10', 'DICT_APRILTAG_36h11',
]

_NEW_API = hasattr(cv2.aruco, 'ArucoDetector')


def get_dictionary(name):
    did = getattr(cv2.aruco, name)
    if _NEW_API:
        return cv2.aruco.getPredefinedDictionary(did)
    return cv2.aruco.Dictionary_get(did)


def _params():
    p = cv2.aruco.DetectorParameters() if _NEW_API else cv2.aruco.DetectorParameters_create()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return p


def detect(gray, dict_name):
    """Returns {id: 4x2 float corners (TL, TR, BR, BL)}."""
    d = get_dictionary(dict_name)
    if _NEW_API:
        corners, ids, _ = cv2.aruco.ArucoDetector(d, _params()).detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=_params())
    if ids is None:
        return {}
    return {int(i): np.asarray(c, dtype=float).reshape(4, 2) for i, c in zip(ids.ravel(), corners)}


def solve_tag_pose(corners, marker_length, K, dist):
    """T_cam_tag for one square tag (IPPE_SQUARE). Returns (4x4, rms reprojection px)."""
    from cc_tools.handeye_core import project, tag_object_points
    from cc_tools.transforms import rvec_tvec_to_T
    obj = tag_object_points(marker_length)
    K = np.asarray(K, dtype=float).reshape(3, 3)
    dist = np.zeros(5) if dist is None else np.asarray(dist, dtype=float).ravel()
    ok, rvec, tvec = cv2.solvePnP(obj, np.asarray(corners, dtype=float), K, dist,
                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None, float('inf')
    T = rvec_tvec_to_T(rvec, tvec)
    p = (T[:3, :3] @ obj.T).T + T[:3, 3]
    e = project(p, K, dist) - np.asarray(corners, dtype=float)
    return T, float(np.sqrt(np.mean(np.sum(e * e, axis=1))))


def image_to_gray(bridge, msg):
    img = bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
    if img.ndim == 2:
        return img
    enc = msg.encoding.lower()
    code = cv2.COLOR_RGB2GRAY if enc.startswith('rgb') else cv2.COLOR_BGR2GRAY
    return cv2.cvtColor(img, code)
