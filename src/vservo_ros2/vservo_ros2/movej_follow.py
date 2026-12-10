"""Frame counting and controller transport for short, non-overlapping MoveJ segments."""
from collections import deque
from math import ceil, isfinite
from xmlrpc.client import ServerProxy, Transport

FEEDBACK_TIMEOUT_S = .3
MOVEJ_TIMEOUT_S = 5.
MOVEJ_SPEED_PERCENT = 5.
FRAME_AGE_NS = 300_000_000
ROLES = {'COARSE': 'eth', 'FINE': 'eih'}
WATERMELON_TARGETS = ('watermelon_cut', 'watermelon_center')


class FrameGate:
    def __init__(self, reference_fps, interval):
        if not (isfinite(reference_fps) and 1 <= reference_fps <= 30
                and isfinite(interval) and .5 <= interval <= 5):
            raise ValueError('MoveJ requires reference FPS in 1..30 and interval in 0.5..5 s')
        self.required = ceil(reference_fps*interval)
        self.role = None
        self.reset()

    def reset(self):
        self.count = 0
        self.last_stamp = self.threshold_stamp = None
        # More than the maximum number of frames in the 300 ms freshness window.
        self.valid = deque(maxlen=16)

    def select(self, role):
        if role is not None and role != self.role:
            self.role = role
            self.reset()

    def observe(self, stamp, visible):
        if self.last_stamp is not None:
            if stamp <= self.last_stamp:
                return False
            if stamp-self.last_stamp > FRAME_AGE_NS:
                self.reset()
        self.last_stamp = stamp
        if self.count < self.required:
            self.count += 1
            if self.count == self.required:
                self.threshold_stamp = stamp
        if visible:
            self.valid.append(stamp)
        else:
            self.valid.clear()
        return True

    def matches(self, stamp, now):
        return 0 <= now-stamp <= FRAME_AGE_NS and stamp in self.valid

    def ready(self, stamp, now):
        return (self.threshold_stamp is not None and stamp >= self.threshold_stamp
                and self.matches(stamp, now))

    def consume(self):
        self.count = 0
        self.threshold_stamp = None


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

    def done(self):
        code, errors = self.rpc.GetRobotErrorCode()
        if code != 0 or list(errors) != [0, 0]:
            raise RuntimeError(f'Fairino controller error: {code}, {errors}')
        code, done = self.rpc.GetRobotMotionDone()
        if code != 0 or done not in (0, 1):
            raise RuntimeError(f'Invalid Fairino motion status: {code}, {done}')
        return bool(done)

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

    def stop(self):
        # The SDK StopMotion wrapper waits for the feedback socket to reconnect.
        # Use the same controller RPC directly so loss of feedback can stop it.
        code = self.proxy.StopMotion() if self.proxy is not None else self.rpc.StopMotion()
        if code != 0:
            raise RuntimeError(f'StopMotion returned {code}')

    def close(self):
        if self.proxy is not None:
            self.proxy('close')()
