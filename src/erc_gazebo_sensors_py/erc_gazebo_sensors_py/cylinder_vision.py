"""Color and RGB-D geometry checks for the small pickup cylinder."""

import cv2
import numpy as np


def red_mask(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.bitwise_or(
        cv2.inRange(hsv, np.array([0, 100, 100]), np.array([10, 255, 255])),
        cv2.inRange(hsv, np.array([160, 100, 100]), np.array([180, 255, 255])))
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                            np.ones((5, 5), np.uint8))


def find_cylinder(frame, depth_image, fx, fy, tracking=False):
    """Return (contour, center_x, center_y, depth_m) or None.

    The pickup object is 0.08 m wide and 0.30 m tall. A fire hydrant can be
    equally red, so red pixels alone are not a target confirmation.
    """
    mask = red_mask(frame)
    if depth_image is None or depth_image.shape[:2] != frame.shape[:2]:
        return mask, None
    if not fx or not fy:
        return mask, None
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        if cv2.contourArea(contour) < 350:
            continue
        x, y, width_px, height_px = cv2.boundingRect(contour)
        if not tracking and (x == 0 or y == 0 or
                             x + width_px >= frame.shape[1] or
                             y + height_px >= frame.shape[0]):
            continue
        local_mask = np.zeros((height_px, width_px), dtype=np.uint8)
        cv2.drawContours(local_mask, [contour - [x, y]], -1,
                         255, cv2.FILLED)
        depth_roi = depth_image[y:y + height_px, x:x + width_px]
        depths = depth_roi[(local_mask > 0) & np.isfinite(depth_roi) &
                           (depth_roi > 0)]
        if depths.size < 20:
            continue
        depth_m = float(np.median(depths))
        if depth_image.dtype == np.uint16:
            depth_m /= 1000.0
        physical_width = width_px * depth_m / fx
        physical_height = height_px * depth_m / fy
        # At pickup range the 0.30 m cylinder can extend beyond the image.
        min_height = 0.03 if tracking and depth_m < 0.5 else 0.15
        if not (0.035 <= physical_width <= 0.14 and
                min_height <= physical_height <= 0.46):
            continue
        if not tracking and physical_height < 1.6 * physical_width:
            continue
        moments = cv2.moments(contour)
        if not moments['m00']:
            continue
        center_x = moments['m10'] / moments['m00']
        center_y = moments['m01'] / moments['m00']
        candidates.append((cv2.contourArea(contour), contour,
                           center_x, center_y, depth_m))
    if not candidates:
        return mask, None
    _, contour, center_x, center_y, depth_m = max(candidates)
    return mask, (contour, center_x, center_y, depth_m)
