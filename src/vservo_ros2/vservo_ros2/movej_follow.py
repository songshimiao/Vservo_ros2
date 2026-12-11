"""Sampled visual following and non-overlapping MoveJ transport."""
from collections import deque
from dataclasses import dataclass
from itertools import islice
from math import isfinite
from time import monotonic
from xmlrpc.client import ServerProxy, Transport

import numpy as np

FEEDBACK_TIMEOUT_S = .3
MOVEJ_TIMEOUT_S = 5.
HOME_TIMEOUT_S = 120.
MOVEJ_SPEED_PERCENT = 5.
FRAME_AGE_NS = 300_000_000
INTERVAL_S = 1.
WINDOW_NS = 1_000_000_000
STILL_NS = 2_000_000_000
STILL_XY_M = .050
APPROACH_M = .030
HOVER_TOLERANCE_M = .003
HOVER_TOLERANCE_RAD = np.deg2rad(.5)
HOVER_PITCH_MARGIN = np.sin(np.deg2rad(5.))
COMMAND_PITCH_MARGIN = np.sin(np.deg2rad(.5))
WATERMELON_TARGETS = ('watermelon_cut', 'watermelon_center')
RESETTABLE_COMMAND_ALARMS = ((1, 1), (1, 17), (1, 19))


@dataclass
class MoveJPlan:
    future: object
    phase: str
    epoch: int
    started: float
    start: np.ndarray
    profile: tuple
    limits: np.ndarray
    sample: tuple | None


class MoveJObservations:
    def __init__(self):
        self.reset()

    def reset(self):
        self.role = None
        self.samples = {}
        self.eih_history = deque()

    def push(self, role, stamp, point):
        previous = self.samples.get(role)
        if previous is not None and stamp <= previous[0]:
            return False
        self.samples[role] = (stamp, point)
        changed = self.role != 'eih' and self.role != role
        if changed:
            self.role = role
        if role == 'eih':
            history = self.eih_history
            if history and stamp-history[-1][0] > FRAME_AGE_NS:
                history.clear()
            history.append((stamp, point))
            while len(history) > 1 and history[1][0] <= stamp-STILL_NS:
                history.popleft()
        return changed

    def latest(self, now, max_age=WINDOW_NS):
        sample = self.samples.get(self.role)
        if sample is not None and 0 <= now-sample[0] <= max_age:
            return sample
        return None

    def eih_hover_sample(self, now):
        sample = self.latest(now, FRAME_AGE_NS)
        if sample is None or self.role != 'eih':
            return None
        recent = [point for stamp, point in islice(reversed(self.eih_history), 3)
                  if 0 <= now-stamp <= 2*FRAME_AGE_NS]
        return (sample[0], np.median(recent, axis=0)) if len(recent) == 3 else sample

    def still_at_hover(self, now, hover_since):
        sample = self.latest(now, FRAME_AGE_NS)
        if self.role != 'eih' or sample is None or hover_since is None:
            return False
        end = sample[0]
        history = self.eih_history
        if end-hover_since < STILL_NS or end-history[0][0] < STILL_NS:
            return False
        points = np.asarray([point[:2] for _, point in history])
        delta = points[:, None, :] - points[None, :, :]
        return bool(np.max(np.linalg.norm(delta, axis=2)) <= STILL_XY_M)


def hover_pose(rotation, point, distance):
    pose = np.eye(4)
    pose[:3, :3] = rotation
    pose[:3, 3] = point-distance*rotation[:, 2]
    return pose


def pitch_clearance(rotation):
    # The horizontal projection of flange X is abs(cos(Ry)) in Fairino's XYZ Euler pose.
    return float(np.hypot(rotation[0, 0], rotation[1, 0]))


class MotionTransport(Transport):
    """A lost reply must never cause an automatic replay of a motion RPC."""
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = .5
        return connection

    def request(self, host, handler, request_body, verbose=False):
        try:
            return self.single_request(host, handler, request_body, verbose)
        except OSError as exc:
            # The installed SDK retries socket.error inside MoveJ/StopMotion.
            raise RuntimeError(f'Motion RPC transport failure: {exc}') from exc


class MoveJDrive:
    def __init__(self, rpc, ip):
        self.rpc = rpc
        self.proxy = None
        if isinstance(getattr(rpc, 'robot', None), ServerProxy):
            self.proxy = ServerProxy(f'http://{ip}:20003', transport=MotionTransport())
            rpc.robot = self.proxy
        self.frame = self.frame_time = None

    def check_feedback(self, now):
        if self.proxy is not None:
            frame = getattr(self.rpc.robot_state_pkg, 'frame_cnt', None)
            if type(frame) is int and frame != self.frame:
                self.frame, self.frame_time = frame, now
            if (getattr(self.rpc, 'reconnect_flag', False) or self.frame_time is None
                    or now-self.frame_time > FEEDBACK_TIMEOUT_S):
                raise RuntimeError('Fairino state stream disconnected or stale')

    def alarm(self):
        code, errors = self.rpc.GetRobotErrorCode()
        if code != 0 or errors is None or len(errors) != 2:
            raise RuntimeError(f'Invalid Fairino alarm feedback: {code}, {errors}')
        return tuple(errors)

    def idle(self):
        code, done = self.rpc.GetRobotMotionDone()
        if code != 0 or done not in (0, 1):
            raise RuntimeError(f'Invalid Fairino motion status: {code}, {done}')
        return bool(done)

    def done(self):
        errors = self.alarm()
        if errors != (0, 0):
            raise RuntimeError(f'Fairino controller alarm: {errors}')
        return self.idle()

    def check_recovery_idle(self):
        self.check_feedback(monotonic())
        if (self.rpc.GetSafetyCode() != 0 or self.rpc.GetRobotEmergencyStopState() != (0, 0)
                or self.rpc.GetProgramState() != (0, 1) or not self.idle()):
            raise ValueError('控制器有安全告警、运行中的程序或未停止的运动')
        if self.proxy is None:
            drag = self.rpc.IsInDragTeach()
        else:
            drag = self.proxy.IsInDragTeach()
        if tuple(drag) != (0, 0):
            raise ValueError('请退出拖动示教后再复位')

    def clear_command_alarm(self):
        alarm = self.alarm()
        if alarm not in RESETTABLE_COMMAND_ALARMS:
            raise ValueError(f'控制器无可清除的指令点报警，当前报警 {alarm}')
        code = self.proxy.ResetAllError() if self.proxy is not None else self.rpc.ResetAllError()
        if code != 0:
            raise RuntimeError(f'ResetAllError returned {code}')
        return alarm

    def soft_limits(self):
        if self.proxy is None:
            code, values = self.rpc.GetJointSoftLimitDeg(1)
        else:
            code, *values = self.proxy.GetJointSoftLimitDeg(1)
        if code != 0:
            raise ValueError(f'Controller joint soft limits unavailable ({code})')
        limits = np.asarray(values, dtype=float)
        if limits.shape != (12,) or not np.isfinite(limits).all():
            raise ValueError('Invalid controller joint soft limits')
        limits = np.deg2rad(limits.reshape(6, 2))
        if np.any(limits[:, 0] >= limits[:, 1]):
            raise ValueError('Invalid controller joint soft limit order')
        return limits

    def check_goal(self, pose, start_deg, goal_deg):
        if self.proxy is None:
            code, values = self.rpc.GetInverseKinRef(0, pose, start_deg)
        else:
            code, *values = self.proxy.GetInverseKinRef(0, pose, start_deg)
        if code != 0:
            raise ValueError(f'Controller cannot confirm the target joints (IK {code})')
        joints = np.asarray(values, dtype=float)
        if joints.shape != (6,) or not np.isfinite(joints).all():
            raise ValueError('Invalid controller IK feedback')
        if np.max(np.abs(joints-goal_deg)) > .5:
            raise ValueError('Controller IK selects different joint angles')

    def describe(self, joint_deg):
        if self.proxy is None:
            code, pose = self.rpc.GetForwardKin(joint_deg)
        else:
            code, *pose = self.proxy.GetForwardKin(joint_deg)
        if code != 0 or len(pose) != 6 or not all(map(isfinite, pose)) or not any(pose):
            raise RuntimeError(f'Invalid controller forward kinematics: {code}, {pose}')
        return list(pose)

    def move(self, joint_deg, pose, scale):
        if getattr(self.rpc, 'reconnect_flag', False):
            raise RuntimeError('Fairino state stream reconnecting')
        # blendT=0 uses the nonblocking SDK variant. Completion is polled before
        # another dispatch. Tool/user 0 are the controller base/flange setup.
        code = self.rpc.MoveJ(joint_deg, tool=0, user=0, desc_pos=pose,
                              vel=MOVEJ_SPEED_PERCENT*scale, blendT=0.)
        if code != 0:
            raise RuntimeError(f'MoveJ returned {code}')

    def move_linear(self, joint_deg, pose, scale):
        if getattr(self.rpc, 'reconnect_flag', False):
            raise RuntimeError('Fairino state stream reconnecting')
        code = self.rpc.MoveL(pose, tool=0, user=0, joint_pos=joint_deg,
                              vel=MOVEJ_SPEED_PERCENT*scale, blendR=0.)
        if code != 0:
            raise RuntimeError(f'MoveL returned {code}')

    def stop(self):
        # The SDK StopMotion wrapper waits for the feedback socket to reconnect.
        # Use the same controller RPC directly so loss of feedback can stop it.
        code = self.proxy.StopMotion() if self.proxy is not None else self.rpc.StopMotion()
        if code != 0:
            raise RuntimeError(f'StopMotion returned {code}')

    def close(self):
        if self.proxy is not None:
            self.proxy('close')()
