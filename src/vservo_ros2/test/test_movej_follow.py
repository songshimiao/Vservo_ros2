"""Exercise the one-second handoff cycle with no hardware motion."""
import time

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from vservo_ros2.harvest import TCP_Z_M
from vservo_ros2.kinematics import Kinematics, plan_movej_worker
from vservo_ros2.movej_follow import (
    APPROACH_M, HOVER_PITCH_MARGIN, MotionTransport, MoveJObservations, pitch_clearance,
)
from vservo_ros2.robot_node import RobotNode

from test_ros_bridge import fake_sdk


def test_one_box_per_window_and_sticky_eih_takeover():
    observations = MoveJObservations()
    p = np.zeros(3)
    assert observations.push('eth', 20, p)
    assert not observations.push('eth', 20, p+1)
    assert observations.latest(1_000_000_019)[0] == 20
    assert observations.latest(1_000_000_021) is None
    assert observations.push('eih', 60, p)
    assert not observations.push('eth', 1_000_000_080, p)
    assert observations.latest(1_000_000_080) is None
    assert observations.role == 'eih'
    observations.reset()
    assert observations.push('eth', 1_000_000_090, p)


@pytest.mark.parametrize('excursion, gap, expected', [(.049, False, True), (.051, False, False), (.01, True, False)])
def test_eih_dwell_uses_distinct_continuous_xy_samples(excursion, gap, expected):
    observations = MoveJObservations()
    for step in range(21):
        if gap and 4 < step < 10:
            continue
        # Final sample returns to its starting XY. The full history must detect an excursion.
        observations.push('eih', step*100_000_000, np.asarray([excursion if step == 10 else 0., 0., step*.1]))
    assert not observations.still_at_hover(2_000_000_000, 1)
    assert observations.still_at_hover(2_000_000_000, 0) == expected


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


def test_hover_uses_recent_median_without_hiding_raw_observation():
    observations = MoveJObservations()
    for stamp, y in [(0, .1), (100_000_000, .101), (200_000_000, .108)]:
        observations.push('eih', stamp, np.array([0., y, 0.]))
    assert observations.latest(200_000_000)[1][1] == .108
    assert observations.eih_hover_sample(200_000_000)[1][1] == .101
    assert observations.eih_hover_sample(500_000_001) is None


def test_point_on_home_ray_can_avoid_euler_pole_by_rolling():
    model = Kinematics()
    start = np.deg2rad([90., -110., 110., -180., -90., 90.])
    origin = model.fk(start)
    assert pitch_clearance(origin[:3, :3]) < 1e-5
    distance = TCP_Z_M+APPROACH_M
    point = origin[:3, 3]+(distance+.05)*origin[:3, 2]
    joints = plan_movej_worker(start, point, distance, [-2.]*3, [2.]*3, .1, 1.,
                               model.limits, APPROACH_M)
    hover = model.fk(joints)
    assert pitch_clearance(hover[:3, :3]) >= HOVER_PITCH_MARGIN
    np.testing.assert_allclose(hover[:3, 2], origin[:3, 2], atol=1e-4)
    np.testing.assert_allclose(hover[:3, 3]+distance*hover[:3, 2], point, atol=1e-4)


@pytest.fixture
def movej_bridge(fake_sdk, request):
    sdk, paths = fake_sdk
    target = getattr(request, 'param', 'watermelon_cut')
    rclpy.init(args=['--ros-args', '-p', f'sdk_file:={sdk}', '-p', 'execute:=true',
                     '-p', 'hardware_ready:=true', '-p', 'motion_backend:=movej',
                     '-p', 'target_id:='+target,
                     '-p', 'eih_handeye:='+str(paths['eih']), '-p', 'eth_handeye:='+str(paths['eth']),
                     '-p', 'workspace_min:=[-2.0,-2.0,-2.0]', '-p', 'workspace_max:=[2.0,2.0,2.0]'])
    node = RobotNode()
    rpc = node.rpc
    motion = dict(done=True, goal=None, commands=[])

    def dispatch(command, positions, tool, user, desc_pos, vel, blend):
        assert tool == user == 0 and vel == 5. and blend == 0.
        assert desc_pos == [100., 200., 300., 0., 0., 0.]
        assert motion['done']
        motion.update(done=False, goal=positions)
        motion['commands'].append((command, time.monotonic(), np.array(positions)))
        return 0

    def stop():
        motion['done'] = True
        motion['commands'].append(('stop', time.monotonic(), None))
        return 0

    rpc.MoveJ = lambda positions, *, tool, user, desc_pos, vel, blendT: dispatch(
        'MoveJ', positions, tool, user, desc_pos, vel, blendT)
    rpc.MoveL = lambda desc_pos, *, tool, user, joint_pos, vel, blendR: dispatch(
        'MoveL', joint_pos, tool, user, desc_pos, vel, blendR)
    rpc.StopMotion = stop

    def describe(joints):
        motion['described'] = joints
        return 0, [100., 200., 300., 0., 0., 0.]

    rpc.GetForwardKin = describe
    rpc.GetInverseKinRef = lambda kind, pose, reference: (0, motion['described'])
    rpc.GetJointSoftLimitDeg = lambda flag: (0, [-265., 265.]*6)
    rpc.GetRobotMotionDone = lambda: (0, int(motion['done']))
    rpc.GetRobotErrorCode = lambda: (0, [0, 0])
    rpc.GetSafetyCode = lambda: 0
    rpc.GetRobotEmergencyStopState = lambda: (0, 0)
    rpc.GetProgramState = lambda: (0, 1)
    rpc.IsInDragTeach = lambda: (0, 0)
    rpc.positions = np.rad2deg(node.home).tolist()
    assert node.arm(SetBool.Request(data=True), SetBool.Response()).success
    try:
        yield node, motion
    finally:
        node.destroy_node()
        rclpy.shutdown()


def tick(node):
    # Cut localization can legitimately remain HOLD while box center XYZ is usable.
    node.on_localization(String(data='HOLD'))
    node.tick()
    assert node.fault is None, node.fault


def center(node, role, xyz, stamp=None):
    msg = PointStamped()
    msg.header.frame_id = 'base'
    msg.header.stamp = (node.get_clock().now() if stamp is None else Time(nanoseconds=stamp)).to_msg()
    msg.point.x, msg.point.y, msg.point.z = map(float, xyz)
    node.on_movej_center(role, msg)


def run_until(node, condition, seconds=2., between_ticks=None):
    deadline = time.monotonic()+seconds
    while time.monotonic() < deadline and not condition():
        if between_ticks is not None:
            between_ticks()
        tick(node)
        time.sleep(.01)
    assert condition(), (node.mode, node.command_error)


def test_sparse_eth_frame_does_not_cancel_dispatch_and_handoff_is_one_way(movej_bridge):
    node, motion = movej_bridge
    at_reset = node.model.fk(node.home)
    eth = at_reset[:3, 3]+.3*at_reset[:3, 2]+[0., .02, 0.]
    eih = at_reset[:3, 3]+(TCP_Z_M+APPROACH_M)*at_reset[:3, 2]+[0., .03, 0.]
    time.sleep(.10)
    center(node, 'eth', eth)
    tick(node)
    assert not motion['commands']
    run_until(node, lambda: node.movej_sent == 1)
    assert node.armed
    tick(node)  # the sole sample is now older than the 1 s input window
    assert node.armed
    center(node, 'eih', eih)
    tick(node)
    assert [c[0] for c in motion['commands']] == ['MoveJ', 'stop']
    center(node, 'eth', eth)
    assert node.movej_observations.role == 'eih'
    run_until(node, lambda: node.movej_sent == 2, between_ticks=lambda: center(node, 'eih', eih))
    first, _, second = motion['commands']
    assert second[1]-first[1] >= 1.
    assert node.arm(SetBool.Request(data=False), SetBool.Response()).success
    assert not node.follow_requested and not node.armed
    assert motion['commands'][-1][0] == 'stop'


def test_handoff_while_controller_fk_is_pending_discards_old_plan(movej_bridge):
    node, motion = movej_bridge
    at_reset = node.model.fk(node.home)
    eth = at_reset[:3, 3]+.3*at_reset[:3, 2]+[0., .02, 0.]
    eih = at_reset[:3, 3]+(TCP_Z_M+APPROACH_M)*at_reset[:3, 2]
    calls = []
    describe = node.rpc.GetForwardKin

    def switch_camera(joints):
        calls.append(joints)
        center(node, 'eih', eih)
        return describe(joints)

    node.rpc.GetForwardKin = switch_camera
    run_until(node, lambda: bool(calls), between_ticks=lambda: center(node, 'eth', eth))
    assert node.movej_observations.role == 'eih'
    assert not motion['commands']


def test_movej_skips_goal_beyond_live_controller_limits_then_resumes(movej_bridge):
    node, motion = movej_bridge
    home_deg = np.rad2deg(node.home)
    half_range = np.array([2., 7., 7., 7., 4., 5.])
    limits = np.column_stack((home_deg-half_range, home_deg+half_range)).ravel().tolist()
    node.rpc.GetJointSoftLimitDeg = lambda flag: (0, limits)
    home = node.model.fk(node.home)
    eth = home[:3, 3]+.3*home[:3, 2]
    blocked = eth+[.09, .01, 0.]
    valid = eth+[0., .02, 0.]

    run_until(node, lambda: node.mode == 'WAITING_COMMAND',
              between_ticks=lambda: center(node, 'eth', blocked))
    assert 'IK' in node.command_error
    assert node.follow_requested and not node.armed and not motion['commands']
    tick(node)
    assert node.mode == 'WAITING_COMMAND'
    run_until(node, lambda: node.movej_sent == 1, between_ticks=lambda: center(node, 'eth', valid))
    assert node.command_error == ''
    assert motion['commands'][0][2][0] < limits[1]


def test_target_ray_can_reach_same_point_under_tighter_axis_one_limit(movej_bridge):
    node, motion = movej_bridge
    limits = [-265., 265.]*6
    limits[1] = 92.
    node.rpc.GetJointSoftLimitDeg = lambda flag: (0, limits)
    home = node.model.fk(node.home)
    point = home[:3, 3]+.3*home[:3, 2]+[.09, .01, 0.]
    run_until(node, lambda: node.movej_sent == 1, between_ticks=lambda: center(node, 'eth', point))
    goal = motion['commands'][0][2]
    flange = node.model.fk(np.deg2rad(goal))
    assert goal[0] < limits[1]
    np.testing.assert_allclose(flange[:3, 3]+.30*flange[:3, 2], point, atol=1e-4)


def test_eih_rejects_hover_when_next_approach_would_exceed_workspace(movej_bridge):
    node, motion = movej_bridge
    home = node.model.fk(node.home)
    target = home[:3, 3]+(TCP_Z_M+APPROACH_M)*home[:3, 2]+[0., -.01, 0.]
    node.minimum[1] = home[1, 3]-.025
    run_until(node, lambda: node.mode == 'WAITING_COMMAND',
              between_ticks=lambda: center(node, 'eih', target))
    assert 'approach endpoint outside workspace' in node.command_error
    assert node.follow_requested and not motion['commands']


def test_controller_ik_mismatch_holds_without_motion(movej_bridge):
    node, motion = movej_bridge
    home = node.model.fk(node.home)
    eth = home[:3, 3]+.3*home[:3, 2]+[0., .02, 0.]
    node.rpc.GetInverseKinRef = lambda kind, pose, reference: (0, np.asarray(motion['described'])+1.)
    run_until(node, lambda: node.mode == 'WAITING_COMMAND',
              between_ticks=lambda: center(node, 'eth', eth))
    assert 'different joint angles' in node.command_error
    assert node.follow_requested and not motion['commands']


def test_operator_recovery_checks_alarm_and_runs_home_once(movej_bridge):
    node, motion = movej_bridge
    node.rpc.positions = np.rad2deg(node.home+0.02).tolist()
    home = node.model.fk(node.home)
    eth = home[:3, 3]+.3*home[:3, 2]+[0., .02, 0.]
    alarm = [0, 0]
    resets = []
    node.rpc.GetRobotErrorCode = lambda: (0, alarm)
    move = node.rpc.MoveJ

    def fail_move(*args, **kwargs):
        alarm[:] = [1, 1]
        return 154

    def clear():
        resets.append(tuple(alarm))
        return 0

    node.rpc.ResetAllError = clear
    node.rpc.MoveJ = fail_move
    deadline = time.monotonic()+2.
    while not node.fault and time.monotonic() < deadline:
        center(node, 'eth', eth)
        node.on_localization(String(data='HOLD'))
        node.tick()
        time.sleep(.01)
    assert node.fault and '154' in node.fault
    assert not node.follow_requested
    node.rpc.MoveJ = move
    request = Trigger.Request()
    alarm[:] = [4, 1]
    assert not node.recover_movej(request, Trigger.Response()).success
    assert not resets
    alarm[:] = [1, 1]
    node.rpc.GetRobotEmergencyStopState = lambda: (0, 1)
    assert not node.recover_movej(request, Trigger.Response()).success
    assert not resets
    node.rpc.GetRobotEmergencyStopState = lambda: (0, 0)
    assert node.recover_movej(request, Trigger.Response()).success
    tick(node)
    assert node.mode == 'MOVEJ_CLEARING_ALARM'
    assert resets == [(1, 1)] and node.movej_sent == 0
    alarm[:] = [0, 0]
    run_until(node, lambda: node.movej_sent == 1)
    np.testing.assert_allclose(np.deg2rad(motion['goal']), node.home)
    node.rpc.positions = motion['goal']
    motion['done'] = True
    run_until(node, lambda: not node.follow_requested)
    assert node.mode == 'DISARMED' and node.movej_cycles == 0 and not node.armed


@pytest.mark.parametrize('movej_bridge', ['watermelon_center', 'watermelon_cut'], indirect=True)
def test_eih_hover_approach_retract_reset_and_fresh_cycle(movej_bridge):
    node, motion = movej_bridge
    reset = node.model.fk(node.home)
    offset = np.asarray([.016, .018, .007])
    fruit = reset[:3, 3]+(TCP_Z_M+APPROACH_M)*reset[:3, 2]+offset

    def feed():
        center(node, 'eih', fruit)

    def finish_segment():
        node.rpc.positions = motion['goal']
        motion['done'] = True

    run_until(node, lambda: node.movej_sent == 1, between_ticks=feed)
    hover = node.model.fk(np.deg2rad(motion['goal']))
    assert not np.allclose(hover[:3, 2], reset[:3, 2], atol=.01)
    np.testing.assert_allclose(hover[:3, 3]+(TCP_Z_M+APPROACH_M)*hover[:3, 2], fruit, atol=1e-4)
    finish_segment()
    run_until(node, lambda: not node.armed, between_ticks=feed)
    hover[:3, 3] -= .001*hover[:3, 2]  # Simulate settling 1 mm short of nominal hover.
    node.rpc.positions = np.rad2deg(node.model.ik(hover, np.deg2rad(node.rpc.positions))).tolist()
    run_until(node, lambda: node.movej_linear_sent == 1, seconds=4., between_ticks=feed)
    command_time = motion['commands'][1][1]
    assert command_time-motion['commands'][0][1] >= 2.
    approach = node.model.fk(np.deg2rad(motion['goal']))
    np.testing.assert_allclose(approach[:3, 3]-hover[:3, 3], (APPROACH_M+.001)*hover[:3, 2], atol=1e-4)
    np.testing.assert_allclose(approach[:3, 3]+TCP_Z_M*approach[:3, 2], fruit, atol=1e-4)
    finish_segment()
    run_until(node, lambda: node.movej_linear_sent == 2)
    retract = node.model.fk(np.deg2rad(motion['goal']))
    np.testing.assert_allclose(retract, hover, atol=1e-4)
    finish_segment()
    run_until(node, lambda: node.movej_sent == 2)
    finish_segment()
    run_until(node, lambda: node.movej_cycles == 1)
    assert node.movej_contact < .1
    assert node.follow_requested and node.movej_observations.role is None
    assert [c[0] for c in motion['commands']] == ['MoveJ', 'MoveL', 'MoveL', 'MoveJ']
    center(node, 'eih', fruit, stamp=node.movej_observe_after-1)
    assert node.movej_observations.role is None
    center(node, 'eth', fruit)
    assert node.movej_observations.role == 'eth'
