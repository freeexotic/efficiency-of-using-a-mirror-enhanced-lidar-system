"""Manual four-parameter LiDAR–camera calibration from a cloud/image pair."""

import cv2
import numpy as np


def build_T_lc(tx, ty, tz, yaw_deg):
    """LiDAR-to-camera transform. Translation is expressed in LiDAR axes."""
    yaw = np.deg2rad(yaw_deg)
    cy, sy = np.cos(yaw), np.sin(yaw)
    R_yaw = np.array([[cy, -sy, 0],
                      [sy, cy, 0],
                      [0, 0, 1]], dtype=np.float64)
    R_base = np.array([[0, -1, 0],
                       [0, 0, -1],
                       [1, 0, 0]], dtype=np.float64)
    T = np.eye(4)
    T[:3, :3] = R_base @ R_yaw
    T[:3, 3] = R_base @ np.array([tx, ty, tz])
    return T


def project(pts, T, K, D):
    """Project points in front of the camera using the calibrated intrinsics."""
    pts_cam = pts @ T[:3, :3].T + T[:3, 3]
    front = np.isfinite(pts_cam).all(axis=1) & (pts_cam[:, 2] > 0.1)
    if not front.any():
        return np.empty((0, 2)), np.empty(0)
    pts_cam = pts_cam[front].astype(np.float64)
    uv, _ = cv2.projectPoints(pts_cam, np.zeros(3), np.zeros(3), K, D)
    return uv.reshape(-1, 2), pts_cam[:, 2]


def calibrate_camera_lidar(pts, image, K, D, initial):
    """Adjust tx, ty, tz (m) and yaw (degrees) to align points with the image.

    Press Enter to accept the parameters or Escape to cancel. Returns T_lc
    or None. The image and cloud must describe the same scene.
    """
    window = "LiDAR-camera calibration"
    names = ("tx", "ty", "tz", "yaw")
    initial = np.asarray(initial, dtype=np.float64)
    ranges = np.array([0.5, 0.5, 0.5, 15.0])
    steps = 1000
    h, w = image.shape[:2]

    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    try:
        cv2.imshow(window, image)
        cv2.waitKey(1)
        for name in names:
            cv2.createTrackbar(name, window, steps // 2, steps, lambda _: None)

        while True:
            positions = np.array([cv2.getTrackbarPos(name, window) for name in names])
            params = initial - ranges + 2 * ranges * positions / steps
            T = build_T_lc(*params)
            uv, _ = project(pts, T, K, D)
            in_frame = ((uv[:, 0] >= 0) & (uv[:, 0] < w) &
                        (uv[:, 1] >= 0) & (uv[:, 1] < h))
            overlay = image.copy()
            for u, v in uv[in_frame].astype(int):
                cv2.circle(overlay, (u, v), 2, (0, 0, 255), -1)
            cv2.imshow(window, overlay)
            key = cv2.waitKey(30) & 0xFF
            if key in (10, 13):
                return T
            if key == 27 or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                return None
    finally:
        cv2.destroyWindow(window)
