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


def _contact_pattern():
    # Approximate 2-3-2 contact layout in a 64-unit square. The two lower openings are hollow;
    # the middle row has three contacts. No screws, rim fit, or depth needed.
    y, x = np.mgrid[-16:17, -16:17]
    def blob(u, v, sigma):
        return np.exp(-((x-u)**2+(y-v)**2)/(2*sigma**2))
    model = .4*blob(-13.5, .8, 2.8)+blob(0, 0, 2.15)+.9*blob(13.5, -.4, 2.1)
    for u in (-6.8, 6.8):
        model += .24*blob(u, -10.4, 2.25)
        model += .35*(blob(u, 11.8, 3.7)-1.2*blob(u, 11.8, 2.0))
    return model.astype(np.float32)


_PATTERN = _contact_pattern()
_r = np.hypot(*np.mgrid[-5:6,-5:6])
_RING = np.exp(-.5*((_r-4.)/1.1)**2).astype(np.float32)
_OPEN = np.ones((5,5),np.uint8)
_SPLIT = np.ones((13,13),np.uint8)


def _housings(dark, kernel):
    opened = cv2.morphologyEx(dark, cv2.MORPH_OPEN, kernel)
    regions, _ = cv2.findContours(opened, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    boxes = []
    for contour in regions:
        x,y,w,h = cv2.boundingRect(contour)
        if 25 <= h <= 195 and .63*h <= w <= 1.78*h and cv2.contourArea(contour) >= .5*w*h:
            boxes.append((x,y,w,h))
    return boxes


def contact_hint(color, depth, intrinsics):
    """Coarse image center for a new view only. Never supply a pose or set an ICP lock."""
    small = cv2.resize(color, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
    gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    level, _ = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
    dark = cv2.compare(gray, max(23., min(105., level)), cv2.CMP_LE)
    boxes = _housings(dark, _OPEN)
    # A competing housing remains ambiguous even with one covered contact.
    if len(boxes) != 1:
        return None
    x,y,w,h = boxes[0]
    # Split thin dark bridges between neighboring, differently sized sockets.
    if w > 1.25*h and len(_housings(dark[y:y+h, x:x+w], _SPLIT)) > 1:
        return None
    # A hinged cover tends to extend the box to the left. Favor the socket
    # half gently and locate its center from the internal pattern itself.
    patch = gray[y:y+h, x:x+w]
    best = None
    for height in (64, 72, 58):
        roi = cv2.resize(patch, (round(w*height/h), height)).astype(np.float32)
        corr = cv2.matchTemplate(roi, _PATTERN, cv2.TM_CCOEFF_NORMED)
        _,score,_,(i,j) = cv2.minMaxLoc(corr)
        if score < .60:
            continue
        # Side-by-side sockets may share one dark housing. Suppress only the
        # neighborhood of the best match, then check for a competing opening.
        d = round(.40*height)
        corr[max(j-d,0):j+d+1, max(i-d,0):i+d+1] = 0.
        if cv2.minMaxLoc(corr)[1] >= .52:
            return None
        u,v = (i+16.5)/roi.shape[1], (j+16.5)/height
        right_margin = (1.-u)*w/h
        if not (.22 < u < .84 and .30 < v < .68):
            continue
        tile = roi[j:j+33, i:i+33]
        mean, std = cv2.meanStdDev(tile)
        if std[0,0] < 1.65 or mean[0,0] > min(80., .85*level):
            continue
        central = tile[14:19,14:19].mean()
        side = max(tile[14:19,:5].mean(), tile[14:19,-5:].mean())
        gap = tile[13:20,8:26:16].mean()
        if min(central,side)-gap < max(3., std[0,0]*.9):
            continue
        # A horizontal row of two/three isolated lights has a high template
        # correlation too. Independently check both upper contacts and the
        # lower recesses before accepting the middle row.
        upper = min(tile[3:9,6:13].mean(), tile[3:9,20:27].mean()) - tile[3:9,14:19].mean()
        if upper < 1.2:
            continue
        rings = cv2.matchTemplate(roi[j+20:j+37, i:i+33], _RING, cv2.TM_CCOEFF_NORMED)
        left = cv2.minMaxLoc(rings[:,1:8])[1]
        right = cv2.minMaxLoc(rings[:,15:22])[1]
        if min(left, right) < .36 or (left+right) < 1.:
            continue
        rank = score - .1*abs(right_margin-.51)
        if best is None or rank > best[0]:
            best = (rank,(x+u*w)*2-.5, (y+v*h)*2-.5, h*2.*64/height, score)
        if rank > .82:
            break
    if best is None:
        return None
    _, u, v, size, score = best
    front = _housing_depth(depth, intrinsics, u, v, size)
    if front is not None:
        return dict(center=[u, v], depth_mm=round(front, 1), score=round(score, 3))
    return None


# Sample around the housing and above/below it, away from the side cover.
_Y,_X=np.mgrid[-54:55:6,-30:31:6].reshape(2,-1)
_INSIDE=abs(_Y)<=30
_OUTSIDE=abs(_Y)>=48

def _housing_depth(depth, intrinsics, u, v, size):
    predicted=intrinsics['fx']*74./size
    x=np.rint(u+_X*intrinsics['fx']/predicted).astype(int)
    y=np.rint(v+_Y*intrinsics['fy']/predicted).astype(int)
    h,w=depth.shape
    valid=(x>=0)&(x<w)&(y>=0)&(y<h)
    z=depth[y.clip(0,h-1),x.clip(0,w-1)]*(intrinsics['scale']*1000.)
    inner=z[valid & _INSIDE & (z>0)]
    if len(inner) < 50:return
    front=float(np.median(inner))
    if not .72*predicted<=front<=1.25*predicted or np.count_nonzero(abs(inner-front)<20)<.65*len(inner):return
    # Separate a visible housing from a flat print or indicator strip.
    if np.count_nonzero(valid & _OUTSIDE & (z>=front+18)) < 15:return
    return front
