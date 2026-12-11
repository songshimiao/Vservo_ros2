"""Model evidence on its exact RGB frame, independent of permission to move."""
import cv2
import numpy as np

DISPLAY_MAX_AGE = 1.2  # display-only history; motion still uses 0.3 s


def tracking_cut(status, now):
    return bool(status and 0 <= now-status[0] <= .3 and isinstance(status[1], str)
                and status[1].startswith('TRACKING watermelon_cut '))


def observing_cut(status, now):
    return bool(status and 0 <= now-status[0] <= DISPLAY_MAX_AGE and isinstance(status[1], str)
                and status[1].startswith(('TRACKING watermelon_cut ', 'OBSERVING watermelon_cut ',
                                         'TRACKING watermelon_center ', 'OBSERVING watermelon_center ')))


def current_cut_display(detail, now, ros_now):
    if not detail:
        return False
    received, data = detail
    if not isinstance(data, dict):
        return False
    limit = DISPLAY_MAX_AGE if 'display_valid' in data else .3
    allowed = data.get('display_valid', data.get('visible')) is True
    stamp = data.get('stamp_ns')
    return bool(allowed and type(stamp) is int and 0 <= now-received <= limit
                and 0 <= ros_now-stamp*1e-9 <= limit)


def matched_cut_frame(history, detail, status, now, ros_now):
    if not current_cut_display(detail, now, ros_now) or not observing_cut(status, now):
        return None
    data = detail[1]
    for frame_received, frame in reversed(history):
        h = frame.header
        if h.stamp.sec*1_000_000_000+h.stamp.nanosec == data['stamp_ns'] and h.frame_id == data.get('frame_id'):
            return frame_received, frame, data
    return None


def draw_cut(bgr, detail, localized=False):
    canvas = bgr.copy()
    h, w = canvas.shape[:2]
    center_mode = detail.get('target_id') == 'watermelon_center'
    def pixel(value):
        value = np.asarray(value, float)
        if value.shape != (2,) or not np.isfinite(value).all() or not 0 <= value[0] <= w or not 0 <= value[1] <= h:
            raise ValueError('Overlay pixel outside original image')
        return tuple(np.clip(np.rint(value).astype(int), [0, 0], [w-1, h-1]))
    def text(label, pos, color, size=.45):
        pos = (int(max(0, min(pos[0], w-15))), int(max(15, min(pos[1], h-3))))
        cv2.putText(canvas, label, pos, cv2.FONT_HERSHEY_SIMPLEX, size, (10, 10, 10), 3, cv2.LINE_AA)
        cv2.putText(canvas, label, pos, cv2.FONT_HERSHEY_SIMPLEX, size, color, 1, cv2.LINE_AA)
    rows = detail.get('boxes')
    if rows is None:
        rows = [dict(box=detail['box'])] if detail.get('box') is not None else []
    for row in rows:
        box = np.asarray(row['box'], float)
        if box.shape != (4,):
            continue
        top, bottom = pixel(box[:2]), pixel(box[2:])
        color = (255, 180, 40) if len(rows) == 1 else (0, 100, 255)
        cv2.rectangle(canvas, top, bottom, color, 2)
        label = 'watermelon'+(' %.2f' % row['confidence'] if 'confidence' in row else '')
        text(label, (top[0], top[1]-6), color)
    roi = detail.get('roi')
    if roi is not None:
        cv2.rectangle(canvas, pixel(roi[:2]), pixel(roi[2:]), (130, 100, 180), 1)
    for polygon in detail.get('cut_polygons', []):
        if len(polygon) >= 3:
            poly = np.array([pixel(p) for p in polygon], np.int32)
            cv2.polylines(canvas, [poly], True, (40, 220, 100), 1, cv2.LINE_AA)
    root = detail.get('root_pixel')
    if root is not None:
        uv = pixel(root)
        cv2.drawMarker(canvas, uv, (255, 220, 0), cv2.MARKER_CROSS, 12, 2)
        text('root', (uv[0]+7, uv[1]-7), (255, 220, 0))
    cut = detail.get('pixel')
    point = detail.get('point')
    measured = point is not None and detail.get('measurement_valid', detail.get('visible', True))
    if cut is not None:
        uv = pixel(cut)
        color = (50, 240, 80) if measured and localized else (0, 210, 255)
        cv2.circle(canvas, uv, 7, color, 2)
        target_label = 'FRUIT CENTER' if center_mode else 'CUT XYZ'
        label = (target_label+' history' if detail.get('age_ms', 0) > 300 else target_label) if measured else ('2D box center' if center_mode else '2D cut only')
        if measured:
            p = np.asarray(point, float)*1000
            if p.shape != (3,) or not np.isfinite(p).all():
                raise ValueError('Bad cut XYZ')
            label += ' mm %.0f %.0f %.0f' % tuple(p)
        text(label, (max(0, uv[0]-40), uv[1]+23), color)
    elif detail.get('raw_cut_pixel') is not None:
        uv = pixel(detail['raw_cut_pixel'])
        cv2.drawMarker(canvas, uv, (230, 80, 230), cv2.MARKER_TILTED_CROSS, 12, 1)
        text('raw peak (below gate)', (max(0, uv[0]-60), uv[1]+23), (230, 80, 230))
    if not center_mode and detail.get('movej_center_pixel') is not None:
        uv = pixel(detail['movej_center_pixel'])
        cv2.drawMarker(canvas, uv, (50, 240, 80), cv2.MARKER_CROSS, 18, 2)
        text('MoveJ box center', (max(0, uv[0]-50), uv[1]-12), (50, 240, 80))
    stage = detail.get('stage', 'measured' if measured else 'prediction')
    banner = stage+' | age %.0fms' % detail.get('age_ms', 0)
    if detail.get('age_ms', 0) > 300:
        banner += ' | DISPLAY ONLY'
    text(banner, (8, 20), (240, 240, 240), .50)
    if 'cut_peak' in detail:
        scores = 'cut vis %.2f/0.50 heat %.2f/%.2f | root vis %.2f heat %.2f' % (
            detail['cut_visibility'], detail['cut_peak'], detail['cut_threshold'],
            detail['root_visibility'], detail['root_peak'])
        text(scores, (8, h-9), (240, 240, 240), .42)
    return canvas
