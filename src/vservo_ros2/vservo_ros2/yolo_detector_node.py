"""Latest-pair RGB-D inference worker. ROS callbacks never wait for model execution."""
import json
import threading
import time
from collections import OrderedDict
import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String
from cv_bridge import CvBridge
from .ros_utils import param, spin, fresh, LATCHED
from .yolo_adapter import WatermelonPointAdapter


class YoloDetectorNode(Node):
    def __init__(self):
        super().__init__('detector')
        cv2.setNumThreads(1)
        self.role = param(self, 'role', 'eih')
        if self.role not in ('eih', 'eth'):
            raise ValueError('Invalid camera role')
        self.info = self.meta = None
        self.bridge = CvBridge()
        self.point_pub = self.create_publisher(PointStamped, f'/{self.role}/target_point', 1)
        self.status = self.create_publisher(String, f'/{self.role}/detector_status', 5)
        self.visibility = self.create_publisher(String, f'/{self.role}/target_visibility', 1)
        self.detail = self.create_publisher(String, f'/{self.role}/cut_detail', 1)
        self.model = WatermelonPointAdapter(device=param(self, 'yolo_device', 'auto'))
        self.condition = threading.Condition()
        self.colors, self.depths = OrderedDict(), OrderedDict()
        self.pending = None
        self.last_stamp = -1
        self.stopping = False
        for kind, topic in [('color', 'image_raw'), ('depth', 'depth_aligned')]:
            self.create_subscription(Image, f'/{self.role}/{topic}', lambda m, k=kind: self.pair(k, m), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, f'/{self.role}/camera_info', lambda m: setattr(self, 'info', m), LATCHED)
        self.create_subscription(String, f'/{self.role}/metadata', lambda m: setattr(self, 'meta', json.loads(m.data)), LATCHED)
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()

    def pair(self, kind, msg):
        if msg.header.frame_id != f'{self.role}_optical_frame' or not fresh(self, msg.header.stamp, .3):
            return
        key = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        with self.condition:
            if key <= self.last_stamp:
                return
            cache = self.colors if kind == 'color' else self.depths
            cache[key] = msg
            while len(cache) > 4:
                cache.popitem(last=False)
            if key in self.colors and key in self.depths:
                self.pending = (self.colors.pop(key), self.depths.pop(key))
                self.last_stamp = key
                self.condition.notify()

    def run(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.stopping or self.pending is not None)
                if self.stopping:
                    return
                color, depth_msg = self.pending
                self.pending = None
            visible, reason, detail = False, '', {}
            try:
                info, meta = self.info, self.meta
                if info is None or not meta or not meta.get('validated'):
                    raise ValueError('Validated camera intrinsics required')
                if meta.get('depth_contract') != '32FC1_m_D2C_no_fill_host_receipt_stamp':
                    raise ValueError('Missing aligned metric depth contract')
                if info.header.frame_id != color.header.frame_id or depth_msg.encoding != '32FC1':
                    raise ValueError('RGB-D / CameraInfo frame or encoding mismatch')
                if (color.width, color.height) != (info.width, info.height) or (depth_msg.width, depth_msg.height) != (info.width, info.height):
                    raise ValueError('RGB-D dimensions differ from calibrated intrinsics')
                if not fresh(self, color.header.stamp, .3):
                    raise ValueError('RGB-D expired before inference')
                image = self.bridge.imgmsg_to_cv2(color, 'bgr8')
                depth = self.bridge.imgmsg_to_cv2(depth_msg, '32FC1')
                K, D = np.array(info.k).reshape(3, 3), np.array(info.d)
                if not np.isfinite(K).all() or not np.isfinite(D).all() or min(K[0, 0], K[1, 1]) <= 0:
                    raise ValueError('Invalid calibrated intrinsics')
                started = time.monotonic()
                detail = self.model.detect(image, depth, K, D)
                if not fresh(self, color.header.stamp, .3):
                    raise ValueError('RGB-D expired during inference')
                p = np.asarray(detail['point'])
                if p.shape != (3,) or not np.isfinite(p).all() or p[2] <= 0:
                    raise ValueError('Invalid measured cut point')
                msg = PointStamped()
                msg.header = color.header
                msg.point.x, msg.point.y, msg.point.z = map(float, p)
                self.point_pub.publish(msg)
                visible = True
                detail['inference_ms'] = (time.monotonic()-started)*1000
                self.status.publish(String(data='TRACKING watermelon_cut (XYZ measured; base stability pending)'))
            except Exception as exc:
                reason = str(exc)
                detail = {}  # Never expose old/failed candidates as a usable solution.
                self.status.publish(String(data='INVALID: '+reason))
            stamp_ns = color.header.stamp.sec*1_000_000_000+color.header.stamp.nanosec
            packet = dict(frame_id=color.header.frame_id, stamp_ns=stamp_ns, visible=visible,
                          target_id='watermelon_cut', reason=reason, **detail)
            self.detail.publish(String(data=json.dumps(packet, allow_nan=False)))
            self.visibility.publish(String(data=json.dumps({k: packet[k] for k in
                ('frame_id', 'stamp_ns', 'visible', 'target_id', 'reason')})))

    def destroy_node(self):
        with self.condition:
            self.stopping = True
            self.condition.notify_all()
        self.worker.join(timeout=10)
        return super().destroy_node()


def main(args=None):
    spin(YoloDetectorNode, args)
