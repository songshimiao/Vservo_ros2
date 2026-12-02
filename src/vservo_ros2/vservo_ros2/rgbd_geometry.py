"""Metric raw-depth contracts independent of ROS and camera SDKs."""
import numpy as np


def aligned_depth_m(raw, scale_mm, color_shape):
    raw = np.asarray(raw)
    if raw.dtype != np.uint16 or raw.ndim != 2 or raw.shape != tuple(color_shape[:2]):
        raise ValueError('D2C depth dimensions/dtype differ from colour; never resize depth')
    scale = float(scale_mm)*.001
    if not np.isfinite(scale) or not 0 < scale < .1:
        raise ValueError('Invalid SDK depth scale')
    return raw.astype(np.float32)*scale


def depth_sample(depth, x, y, mask=None):
    """Read the actual centre pixel; neighbouring data validates, never fills it."""
    h, w = depth.shape
    if not 0 <= x < w or not 0 <= y < h:
        return None
    z = float(depth[y, x])
    if not np.isfinite(z) or not 0.15 <= z <= 1.5:
        return None
    a, b, c, d = max(0, x-2), max(0, y-2), min(w, x+3), min(h, y+3)
    patch = depth[b:d, a:c]
    support = np.ones(patch.shape, bool) if mask is None else mask[b:d, a:c]
    good = support & np.isfinite(patch) & (patch >= .15) & (patch <= 1.5)
    values = patch[good]
    if len(values) < 4 or len(values)/max(1, support.sum()) < .6:
        return None
    if np.ptp(values) > .008 or abs(z-np.median(values)) > .008:
        return None
    return z

