"""Single-frame observations only. No pose, target, or action is produced."""
import cv2
import numpy as np
from .depth_region import _regions, _CORNERS
from .projected_region import _PLATE, _SECTORS
from .mouth_region import _CORE, LIP, verify

_QUADRANT = (_PLATE[:, 0] > 0).astype(int) + 2*(_PLATE[:, 1] > 0)

# Scan both ends of each side, avoiding the latch at mid-height and the corners.
_SIDES = np.array([[1, 0], [-1, 0], [0, 1], [0, -1]])
_ENDS = np.r_[-24:-12, 13:25]
_RADII = np.arange(32., 43., .5)
_EDGE_SCAN = (_SIDES[:, None, None, :] * _RADII[None, None, :, None] +
              _SIDES[:, None, None, ::-1] * _ENDS[None, :, None, None])


def _black_center(color, plate, axes, project):
    """Measure the dark 74 mm face. A protruding side cover is not a plate edge."""
    uv = project(plate + _EDGE_SCAN @ axes)
    if np.any(uv < 1) or np.any(uv > np.array(color.shape[1::-1])-2):
        return None
    pixels = cv2.remap(color, np.float32(uv.reshape(-1, len(_RADII), 2)), None, cv2.INTER_LINEAR)
    light = cv2.cvtColor(pixels, cv2.COLOR_BGR2GRAY).reshape(4, len(_ENDS), -1) >= 80
    edges = np.where(light.any(axis=-1), _RADII[light.argmax(axis=-1)]-.25, 0.)
    good = abs(edges-37) <= 3
    supported = good.reshape(4, 2, -1).mean(axis=2).min(axis=1) >= .6
    if not supported[2:].all() or not supported[:2].any():
        return None
    offsets = (edges[:2]-37)*np.array([[1], [-1]])
    offset = np.median(offsets[good[:2] & supported[:2, None]])
    return float(project(plate + offset*axes[0])[0])


def measure(color, depth, K, diagnostics):
    """Return measured mounting-face depth and approximate mouth pixel, or None.

    Inputs are one aligned BGR + raw depth pair and that pair's contour diagnostics.
    Positive tilt_x/y means the outward normal points toward image right/down.
    """
    tr = diagnostics.get('profile_trace') or {}
    if (tr.get('projected_reason') != 'insufficient_rim_support'
            or diagnostics.get('segmentation_reason') != 'missing_signed_d_profile'
            or tr.get('source') != 'image_edges'
            or tr.get('frame', 0) < .6 or tr.get('background', 0) < .3
            or tr.get('rim', 0) < .03 or 'shift_mm' not in tr):
        return None

    mm = K['scale'] * 1000
    f = np.array([K['fx'], K['fy']])
    origin = np.array([K['cx'], K['cy']])
    regions = _regions(depth, mm, f.mean())
    region = next(regions, None)
    if region is None or next(regions, None) is not None:
        return None
    uv, angle, peak = region
    a = np.deg2rad(angle)
    rot = np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
    limits = np.array(depth.shape[::-1]) - 1

    def inside(p):
        return np.all((p >= 3) & (p <= limits - 3))

    def sample(p):
        ix, iy = np.rint(p).astype(int).T
        z = depth[iy, ix] * mm
        return np.column_stack(((p-origin) * z[:, None]/f, z))

    def project(xyz):
        return origin + xyz[..., :2]*f/xyz[..., 2:]

    # Fit only the back plate, never the ICP candidate or its apparent image size.
    if not inside(uv + (_CORNERS @ rot)*f/peak):
        return None
    points = sample(uv + (_PLATE @ rot)*f/peak)
    z = points[:, 2]
    M = np.column_stack((points[:, :2], np.ones(len(z))))
    keep = abs(z-peak) <= 20
    for tol in (8, 5, 3, 3):
        if keep.mean() < .45:
            return None
        plane = np.linalg.lstsq(M[keep], z[keep], rcond=None)[0]
        keep = (z > 0) & (abs(z - M @ plane) <= tol)
    if keep.mean() < .5:
        return None
    n = np.r_[plane[:2], -1.]
    ray = np.r_[(uv-origin)/f, 1.]
    if n @ ray >= 0:
        return None
    plate = -ray * (plane[2] / (n @ ray))
    n /= np.linalg.norm(n)
    axis = np.r_[rot[0]/f, 0.]
    axis -= ray * ((n @ axis)/(n @ ray))
    axis /= np.linalg.norm(axis)
    axes = np.stack((axis, np.cross(axis, n)))
    plate += np.asarray(tr['shift_mm']) @ axes
    lip = plate + 15*n
    quad = project(plate + _CORNERS @ axes)
    if not (120 < lip[2] < plate[2] <= 500 and inside(quad) and inside(project(lip + _CORNERS @ axes))):
        return None

    def height(p):
        pts = sample(p)
        h = (pts - plate) @ n
        h[pts[:, 2] == 0] = np.nan
        return h

    # The raw contour has already covered all four margins in remeasure().
    # Require broad depth support in every quadrant, including both side edges.
    face = abs(height(project(plate + _PLATE @ axes))) <= 5
    if min(np.bincount(_QUADRANT, face)/np.bincount(_QUADRANT)) < .5:
        return None

    def at_lip(p):
        return project(lip + p @ axes)

    rim = abs(height(at_lip(LIP))-15) <= 6
    sectors = np.bincount(_SECTORS, rim) / np.bincount(_SECTORS)
    core = height(at_lip(_CORE))
    if (rim.mean() < .03 or (sectors >= .03).sum() < 2
            or (abs(core) <= 10).mean() < .2 or (abs(core-15) <= 6).mean() >= .5*rim.mean()):
        return None

    # Insufficient rim samples do not excuse missing signed D or recess evidence.
    u, v = np.rint(at_lip(_CORE)).astype(int).T
    if not np.any(color[v, u]):
        return None
    ok, _ = verify(color, depth, K, K['scale'], quad, project=at_lip, normal=n, image_edges=True)
    if not ok:
        return None
    cx, cy = project(lip)
    black_u = _black_center(color, plate, axes, project)
    # A raised lip and its mounting plate can straddle the optical axis.
    # Compare the dark face against the plate at its own measured depth.
    if (black_u is None or abs(black_u-cx) > 7.4*f[0]/plate[2]
            or abs(black_u-project(plate)[0]) > 5.):
        return None
    tilt_x, tilt_y = np.degrees(np.arctan2(n[:2], -n[2]))
    return dict(z_mm=float(plate[2]), cx=float(cx), cy=float(cy), black_u=black_u,
                tilt_x=float(tilt_x), tilt_y=float(tilt_y), weak_rim=True,
                frame=float(tr['frame']), rim=float(tr['rim']), sectors=list(tr['sectors']))
