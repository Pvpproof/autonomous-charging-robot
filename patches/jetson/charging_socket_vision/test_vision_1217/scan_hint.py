"""Conservative 2D socket-mouth hint from the current BGR image and its contour diagnostics."""
import cv2
import numpy as np


def _candidate(diag):
    # Use only the projected image coordinates and signed contour contrasts.
    # The dark cover can pull a bounding-box centroid well away from the opening.
    trace = diag.get('frame_edges') or diag.get('profile_trace') or {}
    profile = trace.get('profile') or trace.get('initial') or {}
    edges = profile.get('edge_support', [])
    if (trace.get('source') not in ('image_edges', 'depth_layers', 'projected_layers')
            or len(edges) != 4 or edges[0] < .65 or max(edges[1], edges[3]) < .5
            or not profile.get('flat_contrast', 0) >= max(4., profile.get('round_contrast', 0)+2,
                                                          profile.get('inverted_contrast', 0)+2)):
        return None
    quad = np.asarray(trace.get('quad'), float)
    if quad.shape != (4, 2) or not np.isfinite(quad).all() or not cv2.isContourConvex(np.float32(quad)):
        return None
    center = np.asarray(trace.get('mouth_center', quad.mean(axis=0)), float)
    if center.shape != (2,) or not np.isfinite(center).all():
        return None
    # Confirm the complete, approximately square plate inside the image.
    size = np.ptp(quad, axis=0)
    if (size.min() < 64 or size.max() > 1.5*size.min()
            or np.any(np.abs(center-quad.mean(axis=0)) > .14*size)):
        return None
    return center, size


def mouth_hint(color, diag, evidence=None):
    """Return image pixels only when a single dark region agrees with the mouth."""
    candidate = _candidate(diag)
    if candidate is None and evidence is None:
        return None
    height, width = color.shape[:2]
    gray = cv2.cvtColor(cv2.resize(color, (width//2, height//2)), cv2.COLOR_BGR2GRAY)
    dark = cv2.compare(gray, 80, cv2.CMP_LT)
    mask = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((5,5),np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    boxes = [cv2.boundingRect(c) for c in contours if cv2.contourArea(c) >= 600]
    # Count dark regions even when no plate plane could be fitted. A miss
    # with two objects must never connect different groups of valid hints.
    if evidence is not None:
        evidence['dark_regions'] = len(boxes)
    if len(boxes) != 1 or candidate is None or diag.get('segmentation_reason') == 'ambiguous_visual_regions':
        return None
    center, size = candidate
    u, v = center * .5
    w, h = size * .5
    if (u-.5*w < 2 or u+.5*w > width/2-2 or
            v-.7*h < 2 or v+.7*h > height/2-2):
        return None
    x, y, a, b = boxes[0]
    if (not .7*w <= a <= 2*w or not .7*h <= b <= 1.45*h
            or min(u-x, x+a-u) < .32*w or min(v-y, y+b-v) < .32*h):
        return None

    # Recheck contrast on this image, so a stale candidate, cable or solid
    # shadow alone cannot pass. Sample the top lip and center, not the screws.
    core = dark[round(v-.36*h):round(v+.36*h), round(u-.36*w):round(u+.36*w)]
    if cv2.countNonZero(core) < .85*core.size:
        return None
    # A flat dark patch can still have a bright top boundary. Require
    # visible structure inside the recess, independently of the outline.
    opening = gray[round(v-.17*h):round(v+.17*h), round(u-.19*w):round(u+.19*w)]
    if cv2.meanStdDev(opening)[1][0,0] < 3:
        return None

    def band(top, bottom):
        return cv2.mean(gray[round(v+top*h):round(v+bottom*h),round(u-.13*w):round(u+.13*w)])[0]

    inner = band(-.19,-.09)
    if (inner > 55 or band(-.39,-.31) < inner+5 or
            min(band(-.68,-.56), band(.56,.68)) < inner+35):
        return None
    return [float(center[0]), float(center[1])]
