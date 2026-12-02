"""Exact-frame display of measured XYZ cut details; never draw measured 6D axes."""
import cv2
import numpy as np


def tracking_cut(status, now):
    return bool(status and 0 <= now-status[0] <= .3 and isinstance(status[1], str)
                and status[1].startswith('TRACKING watermelon_cut '))


def matched_cut_frame(history, detail, status, now, ros_now):
    if not detail or not tracking_cut(status, now):
        return None
    received, data = detail
    if not 0 <= now-received <= .3 or not data or data.get('visible') is not True:
        return None
    stamp = data.get('stamp_ns')
    if type(stamp) is not int or not 0 <= ros_now-stamp*1e-9 <= .3:
        return None
    for frame_received, frame in reversed(history):
        h = frame.header
        if h.stamp.sec*1_000_000_000+h.stamp.nanosec == stamp and h.frame_id == data.get('frame_id'):
            return frame_received, frame, data
    return None


def draw_cut(bgr, detail, localized=False):
    canvas = bgr.copy()
    h, w = canvas.shape[:2]
    def pixel(value):
        value = np.asarray(value, float)
        if value.shape != (2,) or not np.isfinite(value).all() or not 0 <= value[0] < w or not 0 <= value[1] < h:
            raise ValueError('Overlay pixel outside original image')
        return tuple(np.rint(value).astype(int))
    box = np.asarray(detail['box'], float)
    if box.shape != (4,):
        raise ValueError('Bad cut box')
    cv2.rectangle(canvas, pixel(box[:2]), pixel(np.minimum(box[2:], [w-1, h-1])), (255, 180, 40), 2)
    cv2.drawMarker(canvas, pixel(detail['root_pixel']), (255, 220, 0), cv2.MARKER_CROSS, 12, 2)
    uv = pixel(detail['pixel'])
    color = (50, 240, 80) if localized else (0, 210, 255)
    cv2.circle(canvas, uv, 7, color, 2)
    point = np.asarray(detail['point'], float)*1000
    if point.shape != (3,) or not np.isfinite(point).all():
        raise ValueError('Bad cut XYZ')
    text = ('CUT XYZ' if localized else 'CANDIDATE')+' mm %.0f %.0f %.0f' % tuple(point)
    cv2.putText(canvas, text, (8, 23), cv2.FONT_HERSHEY_SIMPLEX, .55, (10, 10, 10), 3, cv2.LINE_AA)
    cv2.putText(canvas, text, (8, 23), cv2.FONT_HERSHEY_SIMPLEX, .55, color, 1, cv2.LINE_AA)
    return canvas
