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



def box_center_pixel(box, width, height):
    """Nearest native pixel to bbox centre, never a guessed fruit volume centre."""
    b = np.asarray(box, float)
    if (b.shape != (4,) or not np.isfinite(b).all()
            or not 0 <= b[0] < b[2] <= width or not 0 <= b[1] < b[3] <= height):
        raise ValueError('Fruit box outside image')
    centre = (b[:2]+b[2:])/2
    return np.clip(np.floor(centre+.5).astype(int), [0, 0], [width-1, height-1]).tolist()


def mean_depth_7x7(depth, x, y):
    """Mean finite, in-range samples in the current 7x7 window, in metres.

    The centre itself may be missing. Clip at image boundaries and never change
    the input depth image; return None only when the window has no valid depth.
    """
    depth = np.asarray(depth)
    if depth.ndim != 2 or depth.dtype.kind != 'f':
        raise ValueError('Aligned float-metre depth required')
    h, w = depth.shape
    if not 0 <= x < w or not 0 <= y < h:
        return None
    patch = depth[max(0, y-3):min(h, y+4), max(0, x-3):min(w, x+4)]
    good = np.isfinite(patch) & (patch >= .15) & (patch <= 1.5)
    if not good.any():
        return None
    return float(np.mean(patch[good], dtype=np.float64))


def measured_box_center(depth, box):
    depth = np.asarray(depth)
    if depth.ndim != 2 or depth.dtype.kind != 'f':
        raise ValueError('Aligned float-metre depth required')
    pixel = box_center_pixel(box, depth.shape[1], depth.shape[0])
    if min(np.asarray(box)[2:]-np.asarray(box)[:2]) < 12:
        raise ValueError('Fruit box too small for supported centre depth')
    z = mean_depth_7x7(depth, *pixel)
    if z is None:
        raise ValueError('No valid depth in fruit centre 7x7 window')
    return pixel, z
