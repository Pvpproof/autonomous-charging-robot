"""Depth-only socket proposals, never pose acceptance."""
import cv2
import numpy as np


# socket_frame_and_rim_2mm_m.ply: 74 mm frame, rim 15 mm in front.
_Y, _X = np.mgrid[-45:46:2, -45:46:2].reshape(2, -1)
_R = np.hypot(_X, _Y)
_EDGE = np.maximum(abs(_X), abs(_Y))
_FRAME = (_R >= 32) & (_EDGE <= 35)
_RIM = (_R >= 24) & (_R <= 30)
_QUADRANT = (_X[_RIM] > 0).astype(int) + 2 * (_Y[_RIM] > 0)
_OUTSIDE = _EDGE >= 41
_CORNERS = np.array([[-37, -37], [37, -37], [37, 37], [-37, 37]])


def _regions(depth, mm, focal):
    # Look for substantial depth peaks within the existing ICP range.
    samples = np.rint(depth[::3, ::3].ravel() * mm).astype(int)
    hist = np.bincount(samples, minlength=501)[:501].astype(np.float32)
    counts = np.convolve(hist, np.ones(9, np.float32), 'same')
    maxima = cv2.dilate(counts[:, None], np.ones((23, 1), np.uint8)).ravel()
    peaks = np.flatnonzero((counts == maxima) & (counts > np.roll(counts, 1)))
    for z in peaks[peaks >= 120]:
        side = 74 * focal / z
        if 9 * counts[z] < .15 * side**2:
            continue
        # Include both layers to find connected components, then fit only
        # the rear mounting plate, excluding the protruding hinge and lid.
        slab = cv2.inRange(depth, round((z - 21) / mm), round((z + 10) / mm))
        slab = cv2.morphologyEx(slab, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(slab, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            if not .27 * side**2 < cv2.contourArea(contour) < 1.7 * side**2:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            patch = depth[y:y+h, x:x+w]
            rear = cv2.inRange(patch, round((z - 7) / mm), round((z + 8) / mm))
            rear = cv2.morphologyEx(rear, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
            pts = cv2.findNonZero(rear)
            if pts is None:
                continue
            (u, v), (a, b), angle = cv2.minAreaRect(pts)
            if .7 * side < min(a, b) <= max(a, b) < 1.3 * side:
                yield np.array([x + u, y + v]), (angle + 45) % 90 - 45, z


def propose(color, depth, K, scale):
    """Return a mask and geometric evidence. The image can be poorly lit."""
    h, w = depth.shape
    mm = scale * 1000
    focal = np.array([K['fx'], K['fy']])
    candidate = None
    for index, (center, angle, z) in enumerate(_regions(depth, mm, focal.mean())):
        # Image fallback could otherwise choose one of two incomplete plates.
        if index:
            return None, {'reason': 'ambiguous_depth_regions'}
        a = np.deg2rad(angle)
        rot = np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
        xy = np.column_stack((_X, _Y)) @ rot
        u, v = np.rint(center + xy * focal / z).astype(int).T
        visible = (u >= 0) & (v >= 0) & (u < w) & (v < h)
        d = np.zeros_like(_X, dtype=float)
        d[visible] = depth[v[visible], u[visible]] * mm
        # Fit the local depth slope on the frame. Missing readings contribute
        # no support to any layer, including the distant background.
        support = _FRAME & (abs(d - z) <= 8)
        if support.sum() < .4 * _FRAME.sum():
            continue
        design = np.column_stack((xy, np.ones(len(d))))
        plane = np.linalg.lstsq(design[support], d[support], rcond=None)[0]
        dz = d - design @ plane
        frame = float(np.mean(abs(dz[_FRAME]) <= 5))
        raised = abs(dz + 15) <= 6
        rim = float(np.mean(raised[_RIM]))
        background = float(np.mean(dz[_OUTSIDE] >= 22))
        if frame < .45 or rim < .15 or background < .3:
            continue
        # A solid disk or a single raised patch does not make a rim.
        sectors = np.bincount(_QUADRANT, raised[_RIM]) / np.bincount(_QUADRANT)
        if np.mean(raised[_R <= 17]) >= .5 * rim or np.sum(sectors >= .08) < 3:
            continue
        quad = center + (_CORNERS @ rot) * focal / plane[2]
        if np.any(quad < 0) or np.any(quad > [w - 1, h - 1]):
            continue
        candidate = dict(quad=quad.tolist(), frame_depth_mm=float(plane[2]),
                         frame_support=frame, rim_support=rim, background_support=background)
    if candidate is None:
        return None, {'reason': 'no_depth_frame_and_rim'}
    mask = np.zeros((h, w), np.uint8)
    cv2.fillConvexPoly(mask, np.rint(candidate['quad']).astype(np.int32), 255)
    return mask, candidate
