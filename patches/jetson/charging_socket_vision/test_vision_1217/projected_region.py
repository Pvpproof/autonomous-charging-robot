"""Re-measure a single plate and the protruding socket mouth in the current RGB-D pair."""
import cv2
import numpy as np
from .depth_region import _X, _Y, _R, _FRAME, _RIM, _OUTSIDE, _CORNERS, _regions
from .mouth_region import CURVE, NORMALS, LIP, verify

_GRID = np.column_stack((_X, _Y))
_SECTORS = (LIP[:, 0] > 0).astype(int) + 2 * (LIP[:, 1] > 0)
_PLATE = _GRID[_FRAME & (_R >= 34)]
# Outer ring of the original 2 mm grid, clear of the 31.5 mm lip.
_PERIMETER = _PLATE[np.max(np.abs(_PLATE), axis=1) == 35]
_STEPS = np.arange(-4., 4.1, .5)
_SCAN = CURVE[:, None] + NORMALS[:, None] * _STEPS[:, None]
_SIDE = np.column_stack((np.arange(-24, 25, 2), np.full(25, 34)))
_BORDER = np.stack((_SIDE, -_SIDE, _SIDE[:, ::-1], -_SIDE[:, ::-1]))


def _refine_plane(points, plate, normal, axes, trace):
    # Use the perspective-correct perimeter only. Do not fit to the rim
    # or choose a plane based on the number of passing mouth samples.
    z = points[:, 2]
    design = np.column_stack((points[:, :2], np.ones(len(z))))
    before = abs((points - plate) @ normal)
    keep = (z > 0) & (before <= 8)
    for tolerance in (5, 3, 3):
        if keep.mean() < .4:
            return None
        fit = np.linalg.lstsq(design[keep], z[keep], rcond=None)[0]
        keep = (z > 0) & (abs(z - design @ fit) <= tolerance)
    n = np.r_[fit[:2], -1.]
    ray = plate / plate[2]
    if keep.mean() < .4 or n @ ray >= 0:
        return None
    center = -ray * (fit[2] / (n @ ray))
    n /= np.linalg.norm(n)
    after = abs((points - center) @ n)
    errors = [float(np.minimum(d, 5).mean()) for d in (before, after)]
    trace.update(perimeter_error_mm=errors, perimeter_support=float(keep.mean()))
    if errors[1] >= errors[0] or np.linalg.norm(center - plate) > 3:
        return None
    x = axes[0] - ray * ((n @ axes[0]) / (n @ ray))
    x /= np.linalg.norm(x)
    return center, n, np.stack((x, np.cross(x, n)))


def remeasure(color, depth, K, raw_mask, trace):
    h, w = depth.shape
    mm = K['scale'] * 1000
    focal = np.array([K['fx'], K['fy']])
    origin = np.array([K['cx'], K['cy']])
    regions = _regions(depth, mm, focal.mean())
    region = next(regions, None)
    if region is None:
        trace['projected_reason'] = 'missing_depth_region'
        return None
    if next(regions, None) is not None:
        trace['projected_reason'] = 'ambiguous_depth_regions'
        return None
    trace['projected_reason'] = 'missing_plate_plane'
    center, angle, peak = region
    a = np.deg2rad(angle)
    rot = np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])

    def inside(uv):
        return ((uv >= 0) & (uv <= [w - 1, h - 1])).all(axis=-1)

    def measure(uv):
        x, y = np.rint(uv).astype(int).T
        valid = inside(uv)
        z = np.zeros(len(uv))
        z[valid] = depth[y[valid], x[valid]] * mm
        return np.column_stack(((uv - origin) * z[:, None] / focal, z))

    # Only the outer plate initializes the plane. The tilted plate can span
    # multiple depth bins. Refit in camera coordinates and discard outliers.
    if not inside(center + (_CORNERS @ rot) * focal / peak).all():
        return None
    points = measure(center + (_PLATE @ rot) * focal / peak)
    z = points[:, 2]
    design = np.column_stack((points[:, :2], np.ones(len(z))))
    support = abs(z - peak) <= 20
    for tol in (8, 5, 3, 3):
        if support.mean() < .4:
            return None
        plane = np.linalg.lstsq(design[support], z[support], rcond=None)[0]
        support = (z > 0) & (abs(z - design @ plane) <= tol)
    if support.mean() < .4:
        return None
    normal = np.r_[plane[:2], -1.]
    ray = np.r_[(center - origin) / focal, 1.]
    if normal @ ray >= 0:
        return None
    plate = -ray * (plane[2] / (normal @ ray))
    normal /= np.linalg.norm(normal)
    tangent = np.r_[rot[0] / focal, 0.]
    x_axis = tangent - ray * ((normal @ tangent) / (normal @ ray))
    x_axis /= np.linalg.norm(x_axis)
    axes = np.stack((x_axis, np.cross(x_axis, normal)))

    def project(p):
        return origin + focal * p[..., :2] / p[..., 2:]

    # Same support, rim, background, sector and hollow-core checks as propose().
    def heights(p, xy):
        xyz = measure(project(p + xy @ axes))
        distance = (xyz - plate) @ normal
        distance[xyz[:, 2] == 0] = np.nan
        return distance

    gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
    total = np.zeros(2)
    for step in range(3):
        if step == 2:
            if (trace.get('source') != 'image_edges'
                    or trace['initial']['reason'] != 'missing_signed_d_profile'):
                return None
            points = measure(project(plate + _PERIMETER @ axes))
            refined = _refine_plane(points, plate, normal, axes, trace)
            if refined is None:
                return None
            plate, normal, axes = refined
            trace.update(perimeter_refit=True, initial_rim=rim, initial_sectors=sectors.tolist())
        else:
            trace['projected_reason'] = 'missing_signed_edge'
            # Locate the signed inner edge along the measured lip in millimetres.
            # Its shift only places the sampling grid. It never becomes a robot pose.
            scan = project(plate + 15 * normal + _SCAN @ axes)
            if not inside(scan).all():
                return None
            line = cv2.remap(gray, np.float32(scan), None, cv2.INTER_LINEAR).astype(float)
            gradient = line[:, 4:] - line[:, :-4]
            strong = gradient.max(axis=1) >= 3
            if strong.mean() < .5:
                return None
            offsets = _STEPS[gradient[strong].argmax(axis=1) + 2]
            shift = np.linalg.lstsq(NORMALS[strong], offsets, rcond=None)[0]
            if np.linalg.norm(total + shift) > 4 or (step and np.linalg.norm(shift) >= np.linalg.norm(total)):
                return None
            total += shift
            trace['shift_mm'] = total.tolist()
            plate += shift @ axes
        lip = plate + 15 * normal
        quad = project(plate + _CORNERS @ axes)
        trace['projected_reason'] = 'incomplete_or_occluded_outline'
        if not inside(quad).all() or not inside(project(lip + _CORNERS @ axes)).all():
            return None
        # A displaced arc can look like the flat top of a D. Check the center
        # against all four inner margins of the measured plate silhouette.
        border = np.rint(project(plate + _BORDER @ axes)).astype(int)
        in_mask = raw_mask[border[..., 1], border[..., 0]] > 0
        if np.min(in_mask.mean(axis=1)) < .75:
            return None

        rear = heights(plate, _GRID)
        lip_error = heights(lip, LIP) - 15
        raised = abs(lip_error) <= 6
        frame = float(np.mean(abs(rear[_FRAME]) <= 5))
        rim = float(np.mean(raised))
        background = float(np.mean(rear[_OUTSIDE] <= -22))
        trace.update(projected_reason='insufficient_frame_or_background', frame=frame, rim=rim, background=background)
        if frame < .45 or background < .3:
            return None
        sectors = np.bincount(_SECTORS, raised) / np.bincount(_SECTORS)
        central = abs(heights(lip, _GRID) - 15) <= 6
        trace.update(projected_reason='solid_core', sectors=sectors.tolist())
        if np.mean(central[_R <= 17]) >= .5 * min(rim, np.mean(central[_RIM])):
            return None
        if rim >= .15 and np.sum(sectors >= .08) >= 3:
            break
        # A single finite scan can clip a displaced edge. Recenter it once,
        # requiring a shrinking correction and the same cumulative 4 mm bound.
        trace['projected_reason'] = 'insufficient_rim_support'
        if step == 2:
            return None
    ok, profile = verify(color, depth, K, K['scale'], quad,
                         project=lambda xy: project(lip + xy @ axes), normal=normal, image_edges=(step == 2))
    trace.update(projected_reason=profile['reason'], projected=profile, refinement=bool(step))
    if not ok:
        return None
    mask = np.zeros_like(raw_mask)
    cv2.fillConvexPoly(mask, np.rint(quad).astype(np.int32), 255)
    # The CAD origin is on the lip. Its +Y points up, opposite the image grid.
    seed = np.eye(4)
    seed[:3, :3] = np.column_stack((axes[0], -axes[1], normal))
    # Split the measured axial residual equally between the two CAD layers.
    # Only points already inside the depth gate contribute to initialization.
    seed[:3, 3] = (lip + .5 * np.median(lip_error[raised]) * normal) * .001
    info = dict(source='projected_layers', quad=quad.tolist(), icp_seed=seed.tolist(), frame_depth_mm=float(plate[2]),
                peak_depth_mm=float(peak), frame_support=frame, rim_support=rim,
                background_support=background, mouth_center=project(lip).tolist(), profile=profile)
    return cv2.bitwise_and(mask, raw_mask), info
