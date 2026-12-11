"""Latest-pair RGB-D inference worker. ROS callbacks never wait for model execution."""
import json
import os
import threading
import time
from collections import OrderedDict
import cv2
import numpy as np
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String
from cv_bridge import CvBridge
from .ros_utils import param, spin, fresh, LATCHED
from .yolo_adapter import WatermelonPointAdapter, deproject
from .rgbd_geometry import measured_box_center


class YoloDetectorNode(Node):
    def __init__(self):
        super().__init__('detector')
        cv2.setNumThreads(1)
        self.role = param(self, 'role', 'eih')
        if self.role not in ('eih', 'eth'):
            raise ValueError('Invalid camera role')
        self.target_id = param(self, 'target_id', 'watermelon_cut')
        if self.target_id not in ('watermelon_cut', 'watermelon_center'):
            raise ValueError('Unsupported Watermelon target')
        self.max_hz = float(param(self, 'yolo_max_hz', 8.0))
        if not np.isfinite(self.max_hz) or not 2 <= self.max_hz <= 30:
            raise ValueError('yolo_max_hz must be between 2 and 30')
        nice = param(self, 'yolo_nice', 5)
        if type(nice) is not int or not 0 <= nice <= 19:
            raise ValueError('yolo_nice must be an integer in 0..19')
        try:
            os.nice(nice)  # background inference threads inherit lower CPU priority
        except OSError as exc:
            self.get_logger().warning('Cannot lower inference CPU priority: '+str(exc))
        self.info = self.meta = None
        self.bridge = CvBridge()
        self.point_pub = self.create_publisher(PointStamped, f'/{self.role}/target_point', 1)
        self.center_pub = (self.create_publisher(PointStamped, f'/{self.role}/movej_center', 5)
                           if param(self, 'movej_center', False) else None)
        self.status = self.create_publisher(String, f'/{self.role}/detector_status', 5)
        self.visibility = self.create_publisher(String, f'/{self.role}/target_visibility', 1)
        self.detail = self.create_publisher(String, f'/{self.role}/cut_detail', 1)
        self.model = WatermelonPointAdapter(device=param(self, 'yolo_device', 'auto'), target=self.target_id)
        self.condition = threading.Condition()
        self.colors, self.depths = OrderedDict(), OrderedDict()
        self.pending = None
        self.last_stamp = -1
        self.stopping = False
        self.last_log = 0.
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
            cache[key] = (time.monotonic(), msg)
            while len(cache) > 4:
                cache.popitem(last=False)
            self.condition.notify()

    def next_pair(self):
        # Missing depth must not hide RGB predictions. Wait briefly for an exact
        # mate, then infer RGB-only; never substitute another frame's depth.
        with self.condition:
            while not self.stopping:
                common = self.colors.keys() & self.depths.keys()
                if common:
                    key = max(common)
                    color, depth = self.colors[key][1], self.depths[key][1]
                elif self.colors and time.monotonic()-next(iter(self.colors.values()))[0] >= .06:
                    key = max(self.colors)
                    color, depth = self.colors[key][1], None
                else:
                    self.condition.wait(timeout=.02)
                    continue
                self.last_stamp = key
                for cache in (self.colors, self.depths):
                    for old in list(cache):
                        if old <= key:
                            cache.pop(old)
                return color, depth
        return None

    def run(self):
        try:
            self.process_frames()
        except rclpy_implementation.RCLError:
            # ROS signal handling can invalidate publishers before destroy_node
            # joins a worker that was already processing a frame.
            if self.context.ok():
                raise

    def process_frames(self):
        while True:
            pair = self.next_pair()
            if pair is None:
                return
            color, depth_msg = pair
            visible, reason, detail = False, '', {}
            started = time.monotonic()
            try:
                info, meta = self.info, self.meta
                image = self.bridge.imgmsg_to_cv2(color, 'bgr8')
                calibrated = bool(info is not None and meta and meta.get('validated')
                                  and info.header.frame_id == color.header.frame_id
                                  and (info.width, info.height) == (color.width, color.height))
                depth_contract = bool(meta and meta.get('depth_contract') == '32FC1_m_D2C_no_fill_host_receipt_stamp')
                K = np.array(info.k).reshape(3, 3) if calibrated else None
                D = np.array(info.d) if calibrated else None
                calibrated = bool(calibrated and np.isfinite(K).all() and np.isfinite(D).all()
                                  and min(K[0, 0], K[1, 1]) > 0)
                depth = None
                if (calibrated and depth_contract and depth_msg is not None and depth_msg.encoding == '32FC1'
                        and (depth_msg.width, depth_msg.height) == (color.width, color.height)):
                    depth = self.bridge.imgmsg_to_cv2(depth_msg, '32FC1')
                detail = self.model.detect(image, depth, K, D)
                if not calibrated:
                    detail.update(stage='intrinsics_unavailable', reason='2D only: validated calibrated intrinsics unavailable', point=None, measurement_valid=False)
                elif depth is None and detail.get('region_valid'):
                    detail.update(stage='no_depth', reason='2D cut found; exact-frame aligned metric depth unavailable')
                if detail.get('measurement_valid'):
                    p = np.asarray(detail['point'])
                    if p.shape != (3,) or not np.isfinite(p).all() or p[2] <= 0:
                        raise ValueError('Invalid measured cut point')
                    if fresh(self, color.header.stamp, .3):
                        msg = PointStamped()
                        msg.header = color.header
                        msg.point.x, msg.point.y, msg.point.z = map(float, p)
                        self.point_pub.publish(msg)
                        visible = True
                if self.center_pub is not None and detail.get('box') is not None:
                    try:
                        if depth is None or not fresh(self, color.header.stamp, .3):
                            raise ValueError('Fresh exact-frame calibrated depth unavailable')
                        if self.target_id == 'watermelon_center' and visible:
                            pixel, center = detail['pixel'], detail['point']
                        else:
                            pixel, z = measured_box_center(depth, detail['box'])
                            center = deproject(pixel, z, K, D)
                        point = PointStamped(header=color.header)
                        point.point.x, point.point.y, point.point.z = map(float, center)
                        self.center_pub.publish(point)
                        detail.update(movej_center_xyz_m=list(map(float, center)),
                                      movej_center_pixel=list(map(int, pixel)))
                    except ValueError as exc:
                        detail['movej_center_error'] = str(exc)
                if not fresh(self, color.header.stamp, .3):
                    detail.update(point=None, measurement_valid=False, stage='stale_rgbd',
                                  reason='RGB-D older than 300 ms; prediction display only')
                reason = detail.get('reason', '')
            except Exception as exc:
                reason = str(exc)
                detail = dict(stage='inference_error', measurement_valid=False, point=None, reason=reason)
            stamp_ns = color.header.stamp.sec*1_000_000_000+color.header.stamp.nanosec
            age_ms = (self.get_clock().now().nanoseconds-stamp_ns)/1e6
            detail.update(inference_ms=(time.monotonic()-started)*1000, age_ms=age_ms)
            stage = detail.get('stage', 'unknown')
            score = ''
            if 'cut_peak' in detail:
                score = ' cut_vis=%.3f/0.5 cut_peak=%.3f/%.3f root_vis=%.3f root_peak=%.3f' % (
                    detail['cut_visibility'], detail['cut_peak'], detail['cut_threshold'],
                    detail['root_visibility'], detail['root_peak'])
            status = ('TRACKING' if visible else 'OBSERVING')+' '+self.target_id+' ('+stage+')'+score
            if 'movej_center_xyz_m' in detail:
                status += ' | MoveJ box XYZ m=' + str([round(v, 4) for v in detail['movej_center_xyz_m']])
            elif 'movej_center_error' in detail:
                status += ' | MoveJ box XYZ unavailable: ' + detail['movej_center_error']
            if reason:
                status += ': '+reason
            self.status.publish(String(data=status))
            packet = dict(detail, frame_id=color.header.frame_id, stamp_ns=stamp_ns, visible=visible,
                          display_valid=bool(0 <= age_ms <= 1200), target_id=self.target_id, reason=reason)
            self.detail.publish(String(data=json.dumps(packet, allow_nan=False)))
            self.visibility.publish(String(data=json.dumps({k: packet[k] for k in
                ('frame_id', 'stamp_ns', 'visible', 'target_id', 'reason')})))
            if time.monotonic()-self.last_log >= 2:
                self.get_logger().info(status+' age_ms=%.0f infer_ms=%.0f' % (age_ms, detail['inference_ms']))
                self.last_log = time.monotonic()
            # Cap work rate while still selecting the newest frame at each start.
            with self.condition:
                self.condition.wait_for(lambda: self.stopping, timeout=max(0., 1/self.max_hz-(time.monotonic()-started)))

    def destroy_node(self):
        with self.condition:
            self.stopping = True
            self.condition.notify_all()
        self.worker.join(timeout=10)
        return super().destroy_node()


def main(args=None):
    spin(YoloDetectorNode, args)
