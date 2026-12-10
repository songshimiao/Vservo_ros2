"""Watermelon-weight RGB-D cut point inference, deliberately separate from 6D plugins."""
import hashlib
from pathlib import Path
import cv2
import numpy as np
from .rgbd_geometry import depth_sample, box_center_pixel, measured_box_center


def model_directory():
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('vservo_ros2'))/'models/watermelon'


def verify_weights(folder):
    folder = Path(folder)
    # Pinned approved assets, not an arbitrary replacement manifest/checkpoint.
    expected = {'fruit.pt': 'aab0f918d67761452f69daec6ecd264b871d3afe1df178b6268e2fa3691329f4',
                'joint.pt': '336e24c9aa3b08ca121708ee77418dc9c9a8530b99d447c740f9593361e6ae14'}
    for name, digest in expected.items():
        if hashlib.sha256((folder/name).read_bytes()).hexdigest() != digest:
            raise ValueError('Watermelon weight checksum mismatch: '+name)
    return folder


def deproject(uv, z, K, D):
    ray = cv2.undistortPoints(np.asarray(uv, float).reshape(1, 1, 2), K, D).reshape(2)
    return [float(ray[0]*z), float(ray[1]*z), float(z)]


def measured_cut(depth, prob, roi, box, root, visible, threshold, K, D):
    """Rank current cut-mask components and validate native aligned depth in metres."""
    if visible < .5 or float(prob.max()) < threshold:
        raise ValueError('No visible cut region')
    h, w = depth.shape
    if depth.ndim != 2 or depth.dtype.kind != 'f' or prob.shape != (320, 320) or not np.isfinite(prob).all():
        raise ValueError('Invalid depth/probability')
    a, b, c, d = roi
    x, y, X, Y = box
    crop = depth[int(y+.3*(Y-y)):int(Y-.3*(Y-y)), int(x+.3*(X-x)):int(X-.3*(X-x))]
    good = np.isfinite(crop) & (crop >= .15) & (crop <= 1.5)
    if good.sum() < 12 or good.mean() < .6:
        raise ValueError('Fruit depth reference unavailable')
    reference = float(np.median(crop[good]))
    if (np.abs(crop[good]-reference) <= .03).mean() < .75:
        raise ValueError('Fruit depth reference inconsistent')
    sine = np.sin(np.arctan((X-x)/(2*K[0, 0])))
    radius = reference*sine/max(1e-6, 1-sine)
    if not .01 <= radius <= .25:
        raise ValueError('Fruit size prior outside range')
    low, high = max(.15, reference-.03), min(1.5, reference+2.8*radius+.03)
    _, labels = cv2.connectedComponents((prob >= threshold).astype(np.uint8), connectivity=8)
    native = depth[b:d, a:c]
    # Rank once at network resolution; bound full-resolution allocations to four
    # components even for noisy fragmented heatmaps on the Jetson.
    coarse_depth = cv2.resize(native, (320, 320), interpolation=cv2.INTER_NEAREST)
    supported = (labels > 0) & np.isfinite(coarse_depth) & (coarse_depth >= low) & (coarse_depth <= high)
    scores = np.full(int(labels.max())+1, -np.inf)
    np.maximum.at(scores, labels[supported], prob[supported])
    ranked = sorted((label for label in range(1, len(scores)) if np.isfinite(scores[label])),
                    key=lambda label: scores[label], reverse=True)[:4]
    components = []
    confidence = cv2.resize(prob, (c-a, d-b), interpolation=cv2.INTER_NEAREST)
    for label in ranked:
        support = cv2.resize((labels == label).astype(np.uint8), (c-a, d-b), interpolation=cv2.INTER_NEAREST).astype(bool)
        usable = support & np.isfinite(native) & (native >= low) & (native <= high)
        components.append((float(scores[label]), support, usable, confidence))
    root_z = None
    if root is not None:
        rx, ry = np.rint(root).astype(int)
        root_z = depth_sample(depth, rx, ry)
    for _, support, usable, confidence in components[:4]:
        interior = cv2.distanceTransform(support.astype(np.uint8), cv2.DIST_L2, 3)
        score = confidence+.05*np.minimum(interior, 3)/3
        yy, xx = np.nonzero(usable)
        order = np.argsort(-score[yy, xx], kind='stable')
        full = np.zeros((h, w), bool)
        full[b:d, a:c] = support
        tested = []
        for i in order:
            u, v = int(xx[i]+a), int(yy[i]+b)
            if any((u-U)**2+(v-V)**2 < 4 for U, V in tested):
                continue
            tested.append((u, v))
            z = depth_sample(depth, u, v, full)
            if z is not None and low <= z <= high:
                transverse = 0. if root_z is None else np.linalg.norm(np.array([u, v])-root)*(z+root_z)/2/K[0, 0]
                if root_z is None or abs(z-root_z) <= min(.10, .02+transverse*np.tan(np.deg2rad(60))):
                    return deproject([u, v], z, K, D), [u, v]
            if len(tested) >= 64:
                break
    raise ValueError('No current cut pixel with consistent measured depth')


def cut_prediction(prob, visible, heat, root_visible, threshold, roi):
    """Keep raw image evidence even when metric measurement is impossible.

    Raw heatmap peaks are explicitly labelled unqualified; they never become XYZ.
    Root confidence is diagnostic/optional depth support, not a prerequisite for
    the independent cut head to produce a measured point.
    """
    a, b, c, d = roi
    def original_peak(array):
        row, col = np.unravel_index(np.argmax(array), array.shape)
        return [float(a+(col+.5)*(c-a)/array.shape[1]), float(b+(row+.5)*(d-b)/array.shape[0])]
    cut_peak, root_peak = float(prob.max()), float(heat.max())
    cut_ok = bool(visible >= .5 and cut_peak >= threshold)
    root_ok = bool(root_visible >= .5 and root_peak >= .5)
    polygons = []
    selected = None
    if cut_ok:
        _, labels = cv2.connectedComponents((prob >= threshold).astype(np.uint8), connectivity=8)
        label = labels[np.unravel_index(np.argmax(prob), prob.shape)]
        component = (labels == label).astype(np.uint8)
        distance = cv2.distanceTransform(component, cv2.DIST_L2, 3)
        score = prob+.05*np.minimum(distance, 3)/3
        score[component == 0] = -1
        selected = original_peak(score)
        contours, _ = cv2.findContours(component, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours[:16]:
            contour = cv2.approxPolyDP(contour, 1.5, True)[:, 0, :].astype(float)
            contour[:, 0] = a+(contour[:, 0]+.5)*(c-a)/320
            contour[:, 1] = b+(contour[:, 1]+.5)*(d-b)/320
            polygons.append(contour[:128].tolist())
    return dict(raw_cut_pixel=original_peak(prob), raw_root_pixel=original_peak(heat),
                pixel=selected, root_pixel=original_peak(heat) if root_ok else None,
                region_valid=cut_ok, root_valid=root_ok, cut_polygons=polygons,
                cut_visibility=float(visible), cut_peak=cut_peak, cut_threshold=float(threshold),
                root_visibility=float(root_visible), root_peak=root_peak,
                visibility_threshold=.5, root_threshold=.5,
                point=None, measurement_valid=False, stage='cut_region' if cut_ok else 'no_cut_region',
                reason='' if cut_ok else 'Cut visibility or heatmap below threshold', unit='m')


class WatermelonPointAdapter:
    def __init__(self, folder=None, device='auto', target='watermelon_cut'):
        import torch
        from ultralytics import YOLO
        if target not in ('watermelon_cut', 'watermelon_center'):
            raise ValueError('Unsupported Watermelon target')
        self.target = target
        folder = verify_weights(folder or model_directory())
        torch.set_num_threads(1)
        self.torch = torch
        self.device = ('cuda:0' if torch.cuda.is_available() else 'cpu') if device == 'auto' else device
        self.detector = YOLO(str(folder/'fruit.pt'), task='detect')
        if set(self.detector.names.values()) != {'watermelon'}:
            raise ValueError('Unexpected fruit classes')
        self.net = None
        if self.target == 'watermelon_cut':
            from .watermelon_model import JointNet
            checkpoint = torch.load(folder/'joint.pt', map_location='cpu', weights_only=False)
            self.threshold = float(checkpoint['threshold'])
            if not 0 < self.threshold <= 1:
                raise ValueError('Invalid cut threshold')
            self.net = JointNet().eval()
            self.net.load_state_dict(checkpoint['state_dict'], strict=True)
            self.net.to(self.device)
        # Warm up before subscribing/accepting useful frames.
        self.detect(np.zeros((480, 640, 3), np.uint8), np.zeros((480, 640), np.float32),
                    np.array([[600., 0, 320], [0, 600., 240], [0, 0, 1]]), np.zeros(5), warmup=True)

    def predict_boxes(self, bgr):
        result = self.detector.predict(bgr, imgsz=640, conf=.25, iou=.5, device=self.device,
                                       half=False, rect=False, verbose=False, max_det=30)[0]
        return result.boxes.xyxy.cpu().numpy(), result.boxes.conf.cpu().numpy()

    def predict_cut(self, bgr, box):
        torch = self.torch
        x, y, X, Y = box
        h, w = bgr.shape[:2]
        bw, bh = X-x, Y-y
        a, b, c, d = max(0, int(np.floor(x-.3*bw))), max(0, int(np.floor(y-max(96., bh)))), min(w, int(np.ceil(X+.3*bw))), min(h, int(np.ceil(Y+.05*bh)))
        rgb = cv2.resize(bgr[b:d, a:c], (320, 320))[:, :, ::-1].copy()
        axis = np.arange(320)+.5
        u, v = a+axis[None, :]*(c-a)/320, b+axis[:, None]*(d-b)/320
        mask = ((u >= x) & (u < X) & (v >= y) & (v < Y)).astype(np.uint8)*255
        array = np.dstack((rgb, mask))
        with torch.inference_mode():
            tensor = torch.from_numpy(array).permute(2, 0, 1)[None].to(self.device, dtype=torch.float32)/255.
            prob, vis, heat, root_vis = [t.float().sigmoid().cpu().numpy() for t in self.net(tensor)]
        roi = [a, b, c, d]
        return roi, prob[0], float(vis[0]), cut_prediction(
            prob[0], float(vis[0]), heat[0], float(root_vis[0]), self.threshold, roi)

    def detect(self, bgr, depth, K, D, warmup=False):
        torch = self.torch
        boxes, confidences = self.predict_boxes(bgr)
        if warmup:
            if self.net is not None:
                with torch.inference_mode():
                    self.net(torch.zeros((1, 4, 320, 320), device=self.device))
            return None
        detail = dict(boxes=[dict(box=b.tolist(), confidence=float(conf)) for b, conf in zip(boxes, confidences)],
                      fruit_count=len(boxes), box=None, pixel=None, point=None, root_pixel=None,
                      raw_cut_pixel=None, cut_polygons=[], measurement_valid=False, region_valid=False,
                      stage='no_fruit' if not len(boxes) else 'multiple_fruits', unit='m',
                      reason='No watermelon' if not len(boxes) else 'Multiple watermelons: isolate one target')
        if len(boxes) != 1:
            return detail
        box = boxes[0]
        x, y, X, Y = box
        h, w = bgr.shape[:2]
        if not 0 <= x < X <= w or not 0 <= y < Y <= h:
            raise ValueError('Fruit box outside image')
        detail.update(target_id=self.target, box=box.tolist())
        if self.target == 'watermelon_center':
            pixel = box_center_pixel(box, w, h)
            detail.update(pixel=pixel, box_center_uv=[float((x+X)/2), float((y+Y)/2)],
                          stage='fruit_center_2d', reason='BBox centre found; current depth required')
            if depth is None:
                return dict(detail, stage='no_depth', reason='BBox centre found; exact-frame depth unavailable')
            try:
                pixel, z = measured_box_center(depth, box)
                point = deproject(pixel, z, K, D)
            except ValueError as exc:
                return dict(detail, stage='fruit_center_depth_rejected', reason=str(exc))
            return dict(detail, point=point, pixel=pixel, stage='fruit_center_measured',
                        measurement_valid=True, reason='', source='bbox_centre_7x7_valid_depth_mean',
                        depth_method='mean_valid_7x7', depth_window_px=7,
                        geometric_fruit_center_measured=False)
        roi, prob, visible, prediction = self.predict_cut(bgr, box)
        detail.update(roi=roi)
        detail.update(prediction)
        if not detail['region_valid']:
            return detail
        if depth is None:
            return dict(detail, stage='no_depth', reason='No paired depth; 2D prediction only')
        try:
            point, pixel = measured_cut(depth, prob, roi, box,
                                        detail['root_pixel'], visible, self.threshold, K, D)
        except ValueError as exc:
            return dict(detail, stage='depth_rejected', reason=str(exc))
        return dict(detail, point=point, pixel=pixel, stage='measured', measurement_valid=True,
                    reason='', source='current_aligned_depth')


class YoloPoseAdapter:
    # Retain explicit failure for old external 6D plugin users; XYZ uses target_point.
    def detect(self, bgr, K, D):
        raise ValueError('XYZ-only Watermelon uses target_id:=watermelon_cut and the RGB-D point channel')
