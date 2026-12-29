"""Check the socket opening independently of the mounting screws."""
import cv2
import numpy as np


def _profile():
    # Same inner CAD curve as preview_cad_curves, in mm with image Y down.
    radius, top, fillet = 25.75, 18.8, 10.3
    cy = top - fillet
    cx = np.sqrt((radius - fillet)**2 - cy**2)
    alpha = np.arctan2(cy, cx)
    x = np.linspace(-cx, cx, 24)
    flat = np.column_stack((x, np.full_like(x, -top)))
    theta = np.linspace(-np.pi / 2, -alpha, 10)
    right = np.column_stack((np.cos(theta), np.sin(theta)))
    left = right[::-1] * [-1, 1]
    theta = np.linspace(-alpha, np.pi + alpha, 84)
    arc = np.column_stack((np.cos(theta), np.sin(theta)))
    curve = np.vstack((flat, right * fillet + [cx, -cy], arc * radius,
                       left * fillet + [-cx, -cy]))
    normals = np.vstack((np.tile([0, -1], (len(flat), 1)), right, arc, left))
    bands = curve[:, None] + normals[:, None] * np.array([-5, -4, -3, 2, 3, 4])[:, None]
    # Compare the true flat with a circular top and an upside-down flat.
    round_top = np.column_stack((x, -np.sqrt(radius**2 - x**2)))
    offset = np.array([[0, 2], [0, -2]])
    flat_pair = flat[:, None] + offset
    return bands, np.vstack((flat_pair, round_top[:, None] + offset, flat_pair * [1, -1])), curve, normals


_BANDS, _PAIRS, CURVE, NORMALS = _profile()
# Depth strip on the raised D itself, clear of the outer shoulder.
LIP = (CURVE[:, None] + NORMALS[:, None] * np.arange(1., 4.)[:, None]).reshape(-1, 2)
_CORE = np.mgrid[-14:15:2, -14:15:2].reshape(2, -1).T
# Same 2 mm grid, extended to the D interior with a 3 mm lip exclusion.
_GRID = np.mgrid[-22:23:2, -22:23:2].reshape(2, -1).T
_INNER = _GRID[np.all(np.einsum('ijk,jk->ij', _GRID[:, None] - CURVE, NORMALS) <= -3, axis=1)]
_CENTER = np.max(abs(_INNER), axis=1) <= 14
_RADII = np.arange(13., 31., .5)
_SECTIONS = np.stack(np.meshgrid([-12, -11, -10, -1, 0, 1, 10, 11, 12],
                                 np.r_[-_RADII, _RADII], indexing='ij'), axis=-1)


def verify(color, depth, K, scale, quad, *, project=None, normal=None, image_edges=False):
    """Check an ordered TL/TR/BR/BL depth proposal. Never infer an accepted pose."""
    q = np.asarray(quad, dtype=float)
    # The frame spans 74 mm in the sampled model. Its lip is 15 mm closer.
    axes = ((q[[1, 3]] - q[0]) + (q[2] - q[[3, 1]])) / (2 * 74)
    z = 1 / np.linalg.norm(axes / [K['fx'], K['fy']], axis=1).mean()
    axes *= z / (z - 15)
    center = q.mean(axis=0)
    gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)

    if project is None:
        def project(points):
            return center + points @ axes

    def sample(points):
        xy = np.float32(project(points))
        return cv2.remap(gray, xy, None, cv2.INTER_LINEAR).astype(float)

    # Use signed contrast so a bright opening on a dark plate cannot pass.
    bands = sample(_BANDS)
    delta = bands[:, 3:].mean(axis=1) - bands[:, :3].mean(axis=1)
    parts = np.split(delta, [24, 62, 90])  # top, right, bottom, left
    support = [float(np.mean(part >= 3)) for part in parts]
    pairs = sample(_PAIRS)
    flat, rounded, inverted = np.median((pairs[:, 1] - pairs[:, 0]).reshape(3, -1), axis=1)
    info = dict(edge_support=support, flat_contrast=float(flat),
                round_contrast=float(rounded), inverted_contrast=float(inverted))
    if min(support) < .5 or flat < max(3, rounded + 2, inverted + 2):
        return False, dict(info, reason='missing_signed_d_profile')

    # The 2D edge route lacks the independent rim sectors. Check for an
    # upside-down D at its projected mouth center using signed curvature.
    if image_edges:
        lines = sample(_SECTIONS).reshape(9, 2, -1)
        gradient = lines[:, :, 4:] - lines[:, :, :-4]
        strength = np.median(gradient.max(axis=2).reshape(3, 3, 2), axis=1)
        if strength.min() >= 3:
            peaks = _RADII[gradient.argmax(axis=2) + 2]
            heights = np.median(peaks.reshape(3, 3, 2), axis=1)
            top, bottom = heights[1] - heights[[0, 2]].mean(axis=0)
            if top - bottom > 1.25:
                return False, dict(info, reason='inverted_mouth_curvature')

    # Require independent depth evidence of a recess. A dark painted D on
    # a flat plate, and absence of returns, cannot establish this condition.
    observation = K.get('observation_stop') is True
    subsets = []

    def median_depth(points, region):
        x, y = np.rint(project(points)).astype(int).T
        d = depth[y, x] * (1000 * scale)
        valid = abs(d - z) <= 25
        coverage = float(valid.mean())
        if observation:
            info[region+'_valid'] = coverage
        if coverage < .15:
            return None
        measured = d[valid]
        direct = float(np.median(measured))
        if normal is None:
            return direct, None
        # Oblique views with a one-sided depth return can mimic a recess on
        # a flat face. Check signed distance perpendicular to the plate too.
        rays = np.column_stack(((x - K['cx']) / K['fx'], (y - K['cy']) / K['fy'], np.ones(len(x))))
        signed = (rays[valid] @ normal) * measured
        if region == 'inner':
            # Both the original center and the additional interior must
            # contain actual returns and independently show a recess.
            center = _CENTER[valid]
            for part in (center, ~center):
                if part.mean() < .15:
                    return None
                subsets.append((float(np.median(measured[part])), float(np.median(signed[part]))))
        return direct, float(np.median(signed))

    core = median_depth(_CORE, 'core')
    lip = median_depth(LIP if normal is not None else _BANDS[:, 3:].reshape(-1, 2), 'lip')
    if observation and core is None and normal is not None and lip is not None:
        core = median_depth(_INNER, 'inner')
    if core is None or lip is None:
        return False, dict(info, reason='insufficient_mouth_depth')
    info['recess_mm'] = min(p[0] - lip[0] for p in (core, *subsets))
    if info['recess_mm'] < 2:
        return False, dict(info, reason='no_recess')
    if normal is not None:
        info['normal_recess_mm'] = min(lip[1] - p[1] for p in (core, *subsets))
        if info['normal_recess_mm'] < 2:
            return False, dict(info, reason='no_recess_normal')
    return True, dict(info, reason='d_profile_and_recess')


def verify_fit(color, depth, K, scale, T):
    """Reproject the fitted CAD lip into this frame, independently of the ROI."""
    center = T[:3, 3] * 1000
    axes = np.stack((T[:3, 0], -T[:3, 1]))
    focal = np.array([K['fx'], K['fy']])
    principal = np.array([K['cx'], K['cy']])

    def project(xy, offset=0.):
        p = center + xy @ axes + offset * T[:3, 2]
        return principal + focal * p[..., :2] / p[..., 2:]

    corners = np.array([[-37, -37], [37, -37], [37, 37], [-37, 37]])
    # Check the sampling footprint before indexing depth. The reference
    # width used by verify() belongs to the plate 15 mm behind the lip.
    limits = project(corners * (32 / 37))
    if np.any(limits < 0) or np.any(limits > np.array(depth.shape[::-1]) - 1):
        return False, {'reason': 'projected_mouth_at_border'}
    return verify(color, depth, K, scale, project(corners, -15), project=project,
                  normal=T[:3, 2], image_edges=True)
