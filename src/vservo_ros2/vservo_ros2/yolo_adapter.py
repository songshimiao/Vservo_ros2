"""Watermelon-weight RGB-D cut point inference, deliberately separate from 6D plugins."""
import hashlib
from pathlib import Path
import cv2
import numpy as np
from .rgbd_geometry import depth_sample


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
    if root is None or visible < .5 or float(prob.max()) < threshold:
        raise ValueError('No visible root/cut region')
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
                transverse = np.linalg.norm(np.array([u, v])-root)*(z+(root_z or z))/2/K[0, 0]
                if root_z is None or abs(z-root_z) <= min(.10, .02+transverse*np.tan(np.deg2rad(60))):
                    return deproject([u, v], z, K, D), [u, v]
            if len(tested) >= 64:
                break
    raise ValueError('No current cut pixel with consistent measured depth')


class WatermelonPointAdapter:
    def __init__(self, folder=None, device='auto'):
        import torch
        from ultralytics import YOLO
        from .watermelon_model import JointNet
        folder = verify_weights(folder or model_directory())
        torch.set_num_threads(1)
        self.torch = torch
        self.device = ('cuda:0' if torch.cuda.is_available() else 'cpu') if device == 'auto' else device
        self.detector = YOLO(str(folder/'fruit.pt'), task='detect')
        if set(self.detector.names.values()) != {'watermelon'}:
            raise ValueError('Unexpected fruit classes')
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

    def detect(self, bgr, depth, K, D, warmup=False):
        torch = self.torch
        result = self.detector.predict(bgr, imgsz=640, conf=.25, iou=.5, device=self.device,
                                       half=False, rect=False, verbose=False, max_det=30)[0]
        boxes = result.boxes.xyxy.cpu().numpy()
        if warmup:
            with torch.inference_mode():
                self.net(torch.zeros((1, 4, 320, 320), device=self.device))
            return None
        if len(boxes) != 1:
            raise ValueError('No watermelon' if not len(boxes) else 'Multiple watermelons: isolate one target')
        box = boxes[0]
        x, y, X, Y = box
        h, w = bgr.shape[:2]
        if not 0 <= x < X <= w or not 0 <= y < Y <= h:
            raise ValueError('Fruit box outside image')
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
        row, col = np.unravel_index(np.argmax(heat[0]), (320, 320))
        root = np.array([a+(col+.5)*(c-a)/320, b+(row+.5)*(d-b)/320]) if root_vis[0] >= .5 and heat[0].max() >= .5 else None
        point, pixel = measured_cut(depth, prob[0], [a, b, c, d], box, root, float(vis[0]), self.threshold, K, D)
        return dict(point=point, pixel=pixel, root_pixel=root.tolist(), box=box.tolist(), source='current_aligned_depth', unit='m')


class YoloPoseAdapter:
    # Retain explicit failure for old external 6D plugin users; XYZ uses target_point.
    def detect(self, bgr, K, D):
        raise ValueError('XYZ-only Watermelon uses target_id:=watermelon_cut and the RGB-D point channel')
