"""Project the mouth 15 mm out of the measured mounting plane for off-axis views."""
import numpy as np
from .depth_region import _FRAME, _X, _Y


def mouth_center(depth, K, quad):
    q = np.asarray(quad, float)
    center = q.mean(axis=0)
    focal = np.array([K['fx'],K['fy']])
    origin = np.array([K['cx'],K['cy']])
    axes = ((q[[1, 3]] - q[0]) + (q[2] - q[[3, 1]])) / (2 * 74)
    z = 1 / np.linalg.norm(axes / focal, axis=1).mean()
    uv = np.rint(center + np.column_stack((_X[_FRAME],_Y[_FRAME])) @ axes).astype(int)
    x,y=uv.T
    values=depth[y,x]*K['scale']*1000
    keep=(abs(values-z)<.08*z)
    if keep.sum()<.4*len(uv):
        return None
    median=np.median(values[keep])
    keep=(np.abs(values-median)<=8)
    if keep.sum()<.4*len(uv):
        return None
    xy=(uv[keep]-origin)/focal*values[keep,None]
    a,b,c=np.linalg.lstsq(np.column_stack((xy,np.ones(len(xy)))),values[keep],rcond=None)[0]
    ray=np.r_[(center-origin)/focal,1.]
    normal=np.array([a,b,-1.])
    plate=ray*(-c/(normal@ray))
    lip=plate+15*normal/np.linalg.norm(normal)
    return origin+focal*lip[:2]/lip[2]
