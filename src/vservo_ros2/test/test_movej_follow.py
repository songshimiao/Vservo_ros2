"""Exercise the frame gate and the ROS bridge with no hardware motion."""
import json
import time

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import SetBool
from vservo_ros2.geometry import fill_pose
from vservo_ros2.movej_follow import FrameGate, MotionTransport
from vservo_ros2.robot_node import RobotNode

from test_ros_bridge import fake_sdk


def test_processed_frames_gate_requires_current_camera_and_current_xyz():
    gate = FrameGate(20., 1.5)
    assert gate.required == 30
    gate.select('eih')
    for index in range(29):
        stamp = index*50_000_000
        assert gate.observe(stamp, index % 3 != 0)
        assert not gate.observe(stamp, True)
    assert not gate.ready(stamp, stamp)
    stamp += 50_000_000
    assert gate.observe(stamp, False)
    assert gate.count == 30 and not gate.ready(stamp, stamp)
    stamp += 50_000_000
    assert gate.observe(stamp, True)
    assert gate.ready(stamp, stamp)
    assert not gate.ready(stamp, stamp+301_000_000)
    gate.consume()
    assert not gate.ready(stamp, stamp) and gate.count == 0
    gate.select('eth')
    assert gate.last_stamp is None and not gate.matches(stamp, stamp)


def test_motion_transport_fails_without_replaying_a_lost_reply(monkeypatch):
    transport = MotionTransport()
    attempts = []

    def lost_reply(*args):
        attempts.append(args)
        raise ConnectionResetError('response was lost')

    monkeypatch.setattr(transport, 'single_request', lost_reply)
    with pytest.raises(RuntimeError, match='response was lost'):
        transport.request('localhost', '/RPC2', b'motion request')
    assert len(attempts) == 1


def test_bridge_dispatches_nonblocking_movej_and_stops_on_loss(fake_sdk):
    sdk, paths = fake_sdk
    rclpy.init(args=['--ros-args', '-p', f'sdk_file:={sdk}', '-p', 'execute:=true',
                     '-p', 'hardware_ready:=true', '-p', 'motion_backend:=movej',
                     '-p', 'target_id:=watermelon_cut', '-p', 'movej_reference_fps:=2.0',
                     '-p', 'eih_handeye:='+str(paths['eih']), '-p', 'eth_handeye:='+str(paths['eth']),
                     '-p', 'workspace_min:=[-2.0,-2.0,-2.0]', '-p', 'workspace_max:=[2.0,2.0,2.0]'])
    node = RobotNode()
    rpc = node.rpc
    motion = dict(done=True, goal=None)

    def move(positions, *, tool, user, desc_pos, vel, blendT):
        assert tool == user == 0 and vel == 5. and blendT == 0.
        assert desc_pos == [100., 200., 300., 0., 0., 0.]
        assert motion['done']
        motion.update(done=False, goal=positions)
        rpc.calls.append('movej')
        return 0

    def stop():
        motion['done'] = True
        rpc.calls.append('stop')
        return 0

    rpc.MoveJ, rpc.StopMotion = move, stop
    rpc.GetForwardKin = lambda joints: (0, [100., 200., 300., 0., 0., 0.])
    rpc.GetRobotMotionDone = lambda: (0, int(motion['done']))
    rpc.GetRobotErrorCode = lambda: (0, [0, 0])
    heartbeat = String(data='COARSE')
    start = SetBool.Request(data=True)
    stop_request = SetBool.Request(data=False)

    def frame(role='eth', visible=True):
        msg = PoseStamped()
        msg.header.frame_id = 'base'
        stamp = node.get_clock().now()
        msg.header.stamp = stamp.to_msg()
        packet = String(data=json.dumps(dict(stamp_ns=stamp.nanoseconds, visible=visible,
                                             frame_id=f'{role}_optical_frame', target_id='watermelon_cut')))
        node.on_movej_frame(role, packet)
        node.on_movej_frame(role, packet)  # duplicate cannot increment
        if visible:
            fill_pose(msg.pose, target)
            node.on_desired(msg)
            node.on_desired(msg)
        return msg

    def await_moves(count):
        deadline = time.monotonic()+.7
        while time.monotonic() < deadline and node.movej_sent < count and node.fault is None:
            node.on_localization(heartbeat)
            node.tick()
            time.sleep(.003)
        assert node.fault is None and node.movej_sent == count, node.fault

    try:
        node.tick()
        target = node.model.fk(node.q)
        target[0, 3] += .014
        node.on_localization(heartbeat)
        frame()
        assert node.movej_gate.count == 0
        assert node.arm(start, SetBool.Response()).success
        for _ in range(2):
            frame()
            node.tick()
        assert node.movej_gate.count == 2 and not rpc.calls
        frame(role='eih')
        node.tick()
        assert node.movej_gate.count == 2 and not rpc.calls
        frame()
        await_moves(1)
        initial = np.asarray(rpc.positions)
        assert 0 < np.max(np.abs(np.asarray(motion['goal'])-initial)) < 5
        assert rpc.calls == ['movej']
        for _ in range(5):
            frame()
            node.tick()
        assert rpc.calls == ['movej'] and node.movej_gate.count == 3
        rpc.positions = motion['goal']
        motion['done'] = True
        time.sleep(.085)
        node.tick()
        assert not node.armed and rpc.calls == ['movej']
        frame()
        node.tick()
        assert node.movej_plan is None  # wall-clock floor even with a full counter
        target[0, 3] += .012
        node.movej_last -= node.movej_interval
        frame()
        await_moves(2)
        frame(visible=False)
        node.tick()
        assert rpc.calls == ['movej', 'movej', 'stop'] and not node.armed
        assert node.follow_requested
        node.on_localization(String(data='HOLD'))
        node.tick()
        assert node.mode == 'WAITING_TARGET' and node.home_future is None
        assert node.arm(stop_request, SetBool.Response()).success
        assert node.movej_gate.count == 0
        node.on_localization(heartbeat)
        assert node.arm(start, SetBool.Response()).success
        node.movej_last -= node.movej_interval
        for _ in range(3):
            frame()
        await_moves(3)
        assert node.arm(stop_request, SetBool.Response()).success
        assert rpc.calls == ['movej', 'movej', 'stop', 'movej', 'stop']
        assert not node.follow_requested

        invalidated_during_fk = []

        def losing_visibility(joints):
            frame(visible=False)
            invalidated_during_fk.append(True)
            return 0, [100., 200., 300., 0., 0., 0.]

        rpc.GetForwardKin = losing_visibility
        assert node.arm(start, SetBool.Response()).success
        node.movej_last -= node.movej_interval
        for _ in range(3):
            frame()
        deadline = time.monotonic()+.7
        while not invalidated_during_fk and time.monotonic() < deadline:
            node.on_localization(heartbeat)
            node.tick()
            time.sleep(.003)
        assert invalidated_during_fk and node.movej_sent == 3 and node.fault is None
    finally:
        node.destroy_node()
        rclpy.shutdown()
