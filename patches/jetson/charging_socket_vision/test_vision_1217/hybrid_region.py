"""Socket candidate only. Keeps original downstream ICP and pose checks."""
import cv2
import numpy as np
from .depth_region import propose
from .mouth_region import verify


def locate(color, depth, K, raw_mask, bbox, features, edge_mask, order_quad, *, perspective=False, diagnostics=None):
    trace = {}
    try:
        return _locate(color, depth, K, raw_mask, bbox, features, edge_mask, order_quad, perspective, trace)
    except ValueError as error:
        if diagnostics is not None and trace:
            diagnostics['profile_trace'] = trace
        if not perspective or str(error) not in ('No opposite frame-edge hypotheses',
                'missing_plate_plane', 'missing_signed_d_profile', 'insufficient_mouth_depth'):
            raise
        from .projected_region import remeasure
        if diagnostics is not None:
            diagnostics['profile_trace'] = trace
        found = remeasure(color, depth, K, raw_mask, trace)
        if found is None:
            raise
        out, info = found
        info['initial_failure'] = str(error)
        return out, info


def _locate(color, depth, K, raw_mask, bbox, features, edge_mask, order_quad, perspective, trace):
    """Prefer a depth plate and rim, otherwise compare the image edges. Reject ambiguous plates."""
    region, info = propose(color, depth, K, K['scale'])
    if region is None:
        if info['reason'] == 'ambiguous_depth_regions':
            raise ValueError(info['reason'])
        out, info = edge_mask(color, raw_mask, bbox, features=features, merge_fragments=True)
        quad = order_quad(info['quad'])
        info['source'] = 'image_edges'
    else:
        out = cv2.bitwise_and(region, raw_mask)
        quad = np.asarray(info['quad'])
        info['source'] = 'depth_layers'
    h, w = depth.shape
    if np.any(quad < 0) or np.any(quad > [w-1, h-1]):
        raise ValueError('incomplete_outline')
    if perspective and info['source'] == 'image_edges':
        # An outline measured on the back plate is not the projected center of the mouth.
        from .profile_plane import mouth_center
        center = mouth_center(depth, K, quad)
        if center is None:
            raise ValueError('missing_plate_plane')
        quad = quad + (center - quad.mean(axis=0))
        if np.any(quad < 0) or np.any(quad > [w-1,h-1]):
            raise ValueError('projected_mouth_at_border')
        info['mouth_center'] = center.tolist()
    ok, profile = verify(color, depth, K, K['scale'], quad,
                         image_edges=info['source'] == 'image_edges')
    if not ok:
        trace.update(source=info['source'], initial=profile, quad=info['quad'],
                     mouth_center=quad.mean(axis=0).tolist())
        raise ValueError(profile['reason'])
    info['profile'] = profile
    return out, info
