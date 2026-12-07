"""Actual point/localizer/servo node methods with synthetic TF, no physical devices."""
import json
import time
from copy import deepcopy
import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import PointStamped, TransformStamped
from std_msgs.msg import String
from vservo_ros2.geometry import fill_tf, transform, write_json, pose_matrix
from vservo_ros2.localizer_node import LocalizerNode
from vservo_ros2.servo_node import ServoNode


class Capture:
    def __init__(self): self.rows = []
    def publish(self, msg): self.rows.append(deepcopy(msg))
    def get_subscription_count(self): return 1


@pytest.mark.parametrize('target', ['watermelon_cut', 'watermelon_center'])
@pytest.mark.parametrize('first,second', [('eih', 'eth'), ('eth', 'eih')])
def test_xyz_stability_first_seen_both_handoff_orders_loss_and_wrong_fruit(tmp_path, first, second, target):
    path = tmp_path/'handeye.json'
    write_json(path, dict(mode='eih', validated=True, matrix=np.eye(4).tolist()))
    rclpy.init(args=['--ros-args', '-p', f'target_id:={target}', '-p', f'eih_handeye:={path}',
                    '-p', 'workspace_min:=[-2.0,-2.0,-2.0]', '-p', 'workspace_max:=[2.0,2.0,2.0]'])
    node, servo = LocalizerNode(), ServoNode()
    node.pub, node.status, node.diagnostics = Capture(), Capture(), Capture()
    node.mode_targets = {'FINE': Capture(), 'COARSE': Capture()}
    servo.pub, servo.desired_pub, servo.status = Capture(), Capture(), Capture()
    eih_camera = transform(t=[.05, 0, 0])
    eth_camera = transform(t=[-.10, .05, 0])
    transforms = {'eih_optical_frame': eih_camera, 'eth_optical_frame': eth_camera, 'flange': np.eye(4)}
    requested_times = []
    unavailable = set()
    def lookup(base, child, stamp):
        if child in unavailable:
            raise ValueError('Synthetic image-time TF unavailable')
        requested_times.append(stamp.nanoseconds)
        msg = TransformStamped()
        msg.header.frame_id, msg.child_frame_id = 'base', child
        msg.header.stamp = node.get_clock().now().to_msg()
        return fill_tf(msg, transforms[child])
    node.tf.lookup_transform = lookup
    node.tf.can_transform = lambda *args: True
    servo.tf.lookup_transform = lookup
    messages = {}
    def observe(role, p=(0., 0., .5)):
        time.sleep(.002)
        msg = PointStamped()
        msg.header.frame_id = role+'_optical_frame'
        msg.header.stamp = node.get_clock().now().to_msg()
        q = np.array(p)-transforms[msg.header.frame_id][:3, 3]
        msg.point.x, msg.point.y, msg.point.z = map(float, q)
        node.observe_point(role, msg)
        node.tick()
        messages[role] = msg
        return msg
    def lose(role):
        stamp = node.get_clock().now().nanoseconds
        packet = dict(stamp_ns=stamp, visible=False, frame_id=role+'_optical_frame', reason='synthetic loss')
        node.on_visibility(role, String(data=json.dumps(packet)))
        node.tick()
    try:
        observe(first)
        observe(first)
        assert not node.pub.rows
        observe(first)
        assert node.selector.active_source == first
        for _ in range(3): observe(second)
        assert node.selector.active_source == first
        np.testing.assert_allclose(pose_matrix(node.pub.rows[-1].pose)[:3, 3], [0, 0, .5])
        assert messages[second].header.stamp.sec*10**9+messages[second].header.stamp.nanosec in requested_times
        servo.on_state(node.status.rows[-1])
        servo.targets[node.status.rows[-1].data] = node.pub.rows[-1]
        servo.tick()
        goal = pose_matrix(servo.desired_pub.rows[-1].pose)
        np.testing.assert_allclose(goal[:3, 3], [0, 0, .2])
        lose(first)
        assert node.selector.active_source == second
        servo.on_state(node.status.rows[-1])
        servo.targets[node.status.rows[-1].data] = node.pub.rows[-1]
        servo.tick()
        np.testing.assert_allclose(pose_matrix(servo.desired_pub.rows[-1].pose), goal)
        for _ in range(3): observe(first)
        assert node.selector.active_source == second  # recovered camera cannot steal
        lose(second)
        assert node.selector.active_source == first
        lose(first)
        assert node.status.rows[-1].data == 'HOLD'
        before = len(servo.desired_pub.rows)
        servo.on_state(node.status.rows[-1]); servo.tick()
        assert len(servo.desired_pub.rows) == before
        for _ in range(3): observe(second, (.2, 0, .5))
        assert node.status.rows[-1].data == 'HOLD'  # retained lock rejects a different fruit
        unavailable.add(first+'_optical_frame')
        observe(first)
        assert node.status.rows[-1].data == 'WAITING_TF'
    finally:
        servo.destroy_node(); node.destroy_node(); rclpy.shutdown()
