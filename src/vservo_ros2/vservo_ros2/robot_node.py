# 定位心跳/完整目标 → 异步 IK → Fairino ServoJ 或按秒采样瓜框中心的 MoveJ。
# follow_requested 表示跟随意图，armed 表示 ServoJ 已使能或有 MoveJ 段待结束。
# control_lock 串行控制与启停；command_lock 保护心跳/命令；planner_lock 保护规划任务。
# ROS 时间用于视觉时效与 TF，monotonic 用于控制间隔和 watchdog；SDK 边界将弧度换成度。
"""Persistent visual follow with ETH/EIH targets and bounded joint-space reset."""
import importlib.util
import json
from pathlib import Path
import time
import threading
import multiprocessing
from xmlrpc.client import Error as XMLRPCError
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor, TimeoutError as FutureTimeoutError
import numpy as np
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
import rclpy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped, PoseStamped, PointStamped
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from .geometry import fill_tf, read_json, validate, pose_matrix, error
from .kinematics import (
    Kinematics, solve_ik_worker, warmup_ik_worker,
    check_home_path_worker, plan_blind_path_worker, plan_movej_worker,
)
from .control import in_workspace, JointLimiter, cartesian_velocity_scale, validate_motion_limits
from .harvest import BlindTrajectory, blind_endpoint, BLIND_SPEED_M_S, TCP_Z_M
from .point_target import rotation_toward
from .scheduling import next_control_deadline
from .ros_utils import param, fresh, LATCHED
from .movej_follow import (
    APPROACH_M, COMMAND_PITCH_MARGIN, FRAME_AGE_NS, HOME_TIMEOUT_S, HOVER_PITCH_MARGIN,
    HOVER_TOLERANCE_M, HOVER_TOLERANCE_RAD,
    INTERVAL_S, MOVEJ_SPEED_PERCENT, MOVEJ_TIMEOUT_S, WATERMELON_TARGETS,
    RESETTABLE_COMMAND_ALARMS, MoveJDrive, MoveJObservations, MoveJPlan, hover_pose, pitch_clearance,
)

# 三个时间常量分别表示定位心跳保护、SDK 名义控制步长和实际指令/调用超时。
LOCALIZATION_TIMEOUT_S = 0.5
CONTROL_PERIOD_S = 0.01
CONTROL_TIMEOUT_S = 0.05


# 负责只读反馈、静态手眼 TF、持续跟随、丢失复位、动态调速及故障锁存。
class RobotNode(Node):
    # 校验参数与两路手眼元数据、连接 SDK、创建回调组；生产模式预热独立规划进程。
    def __init__(self, dedicated_control=False):
        super().__init__('robot_bridge')
        self.control_lock = threading.RLock()
        self.control_stop = threading.Event()
        self.control_thread = None
        self.dedicated_control = dedicated_control
        self.execute = param(self, 'execute', False)
        self.ack = param(self, 'hardware_ready', False)
        self.armed = False
        self.target_id = param(self, 'target_id', '')
        self.backend = param(self, 'motion_backend', 'servoj')
        self.use_movej = self.backend == 'movej'
        if self.backend not in ('servoj', 'movej') or (self.use_movej and self.target_id not in WATERMELON_TARGETS):
            raise ValueError('MoveJ backend requires a Watermelon target')
        self.harvest_enabled = self.target_id == 'watermelon_cut' and not self.use_movej
        self.movej_observations = MoveJObservations() if self.use_movej else None
        self.movej_pool = self.movej_plan = self.movej_goal = None
        self.movej_stop_requested = threading.Event()
        self.movej_last = self.movej_next = None
        self.movej_hover_since = self.movej_origin = self.movej_contact = None
        self.movej_observe_after = 0
        self.movej_phase = 'FOLLOW'
        self.movej_recovery_until = None
        self.movej_sent = self.movej_linear_sent = self.movej_cycles = 0
        self.harvest_requested = False
        self.harvest_phase = 'IDLE'
        self.harvest_future = self.harvest_pool = None
        self.harvest_candidate_data = None
        self.harvest_candidate_time = None
        self.harvest_plan_epoch = None
        self.harvest_origin = self.harvest_anchor = None
        self.harvest_trajectory = None
        self.harvest_last_time = self.harvest_start_time = 0.
        self.harvest_event = ''
        self.harvest_logged = None
        self.ip = param(self, 'robot_ip', '192.168.58.2')
        sdk = Path(param(self, 'sdk_file', '/home/jetson/fairino_ws/fr_visual_servo/scripts/robot/fairino/Robot.py')).expanduser()
        self.minimum = param(self, 'workspace_min', [-0.6, -0.6, 0.1])
        self.maximum = param(self, 'workspace_max', [0.6, 0.6, 0.8])
        self.max_joint_speed = param(self, 'max_joint_speed_rad_s', 2.0)
        self.max_joint_accel = param(self, 'max_joint_accel_rad_s2', 0.5)
        self.linear_speed = param(self, 'linear_speed_m_s', 0.1)
        self.angular_speed = param(self, 'angular_speed_rad_s', float(np.deg2rad(30)))
        validate_motion_limits(self.linear_speed, self.angular_speed, self.max_joint_accel)
        if (not np.isfinite([self.max_joint_speed, self.max_joint_accel]).all()
                or not 0 < self.max_joint_speed <= 2.0 or self.max_joint_accel <= 0):
            raise ValueError('Joint speed must be in (0, 2.0] rad/s and acceleration must be positive')
        self.speed_scale = param(self, 'speed_scale', 1.0)
        if not np.isfinite(self.speed_scale) or not 0.1 <= self.speed_scale <= 1.0:
            raise ValueError('speed_scale must be between 0.1 and 1.0')
        self.movej_eth_distance = param(self, 'yolo_distance_m', .30)
        if self.use_movej and (not np.isfinite(self.movej_eth_distance) or self.movej_eth_distance <= 0):
            raise ValueError('Invalid ETH hover distance')
        self.add_on_set_parameters_callback(self.validate_parameters)
        self.model = Kinematics()
        # 规划池及 Future 与 SDK 控制隔离；单个工作进程在 IK 和复位预检查之间复用。
        self.ik_pool = None
        self.ik_future = None
        self.planner_lock = threading.Lock()
        self.home_pool = None
        self.home_future = None
        self.home_anchor = None
        self.home_path_checker = check_home_path_worker
        self.home = np.deg2rad(np.asarray(param(self, 'home_joint_deg',
                             [90.0, -110.0, 110.0, -180.0, -90.0, 0.0]), float))
        self.home_delay = param(self, 'target_loss_home_delay_s', 0.5)
        if (self.home.shape != (6,) or not np.isfinite(self.home).all()
                or np.any(self.home <= self.model.limits[:, 0]) or np.any(self.home >= self.model.limits[:, 1])
                or not np.isfinite(self.home_delay) or self.home_delay < 0):
            raise ValueError('Invalid reset joint angles or target-loss delay')
        self.dynamic = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        self.calibrations = {}
        # 两路静态 TF 必须汇总后一次发送，保证晚加入监听者从 /tf_static 收到完整手眼树。
        static_transforms = []
        for role, default_serial in [('eih', 'CV27864000EE'), ('eth', 'CP08863000Z7')]:
            path = param(self, f'{role}_handeye', '')
            serial = param(self, f'{role}_serial', default_serial)
            if path:
                data = read_json(path)
                parent = 'flange' if role == 'eih' else 'base'
                if (data.get('mode') != role or not data.get('validated') or data.get('units') != 'm'
                        or data.get('parent_frame') != parent or data.get('child_frame') != f'{role}_optical_frame'
                        or data['camera']['serial'] != serial):
                    raise ValueError(f'{role} hand-eye metadata mismatch')
                self.calibrations[role] = data
                msg = TransformStamped()
                msg.header.frame_id, msg.child_frame_id = parent, f'{role}_optical_frame'
                msg.header.stamp = self.get_clock().now().to_msg()
                static_transforms.append(fill_tf(msg, data['matrix']))
        if static_transforms:
            # /tf_static retains one TFMessage. Publish the complete tree in
            # one sample so late DDS listeners receive both camera extrinsics.
            self.static.sendTransform(static_transforms)
        if self.execute and (not self.ack or len(self.calibrations) != 2):
            raise ValueError('execute requires hardware_ready and both validated hand-eye files')
        self.follow_requested = param(self, 'auto_start', False) and self.execute and self.ack
        spec = importlib.util.spec_from_file_location('vservo_fairino_sdk', sdk)
        if spec is None or spec.loader is None:
            raise ValueError(f'Cannot load Fairino SDK: {sdk}')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        self.rpc = module.RPC(self.ip)
        self.movej_drive = MoveJDrive(self.rpc, self.ip) if self.use_movej else None
        self.joints = self.create_publisher(JointState, '/robot/joint_states', 5)
        self.status = self.create_publisher(String, '/robot/status', 5)
        self.speed_status = self.create_publisher(String, '/robot/speed_status', LATCHED)
        self.follow_status = self.create_publisher(String, '/robot/servo_state', LATCHED)
        self.harvest_events = self.create_publisher(String, '/robot/harvest_event', LATCHED)
        self.command = None
        self.command_lock = threading.Lock()
        # 异步任务领取当前 epoch；切换来源、停止或故障后递增，使旧任务即便完成也不能提交。
        self.command_epoch = 0
        self.desired_seen = False
        self.last_ik_goal = None
        self.command_group = MutuallyExclusiveCallbackGroup()
        # SDK enable/end and ServoJ may wait for the controller. Receive the
        # watchdog heartbeat independently of both SDK and IK callback groups.
        self.localization_group = MutuallyExclusiveCallbackGroup()
        self.command_error = ''
        self.q = None
        self.limiter = None
        self.localization = None
        self.localization_received = None
        self.loss_since = None
        self.returning_home = self.home_complete = False
        self.fault = None
        self.mode = 'WAITING_TARGET' if self.follow_requested else 'DISARMED' if self.execute else 'READ_ONLY'
        self.last_tick = time.monotonic()
        self.last_servo_sent = None
        self.last_feedback = self.last_status = 0.0
        self.timing = dict(period_ms=0.0, work_ms=0.0, servoj_ms=0.0, enable_ms=0.0,
                           command_gap_ms=0.0, read_ms=0.0, control_lock_wait_ms=0.0, stage='idle', timeout_ms=CONTROL_TIMEOUT_S*1000)
        self.fault_timing = None
        if self.use_movej:
            for role in ('eth', 'eih'):
                self.create_subscription(PointStamped, f'/localization/{role}_movej_center',
                                         lambda msg, r=role: self.on_movej_center(r, msg), 5,
                                         callback_group=self.command_group)
        else:
            self.create_subscription(PoseStamped, '/servo/next_flange_pose', self.on_command, 1,
                                     callback_group=self.command_group)
            self.create_subscription(PoseStamped, '/servo/desired_flange_pose', self.on_desired, 1,
                                     callback_group=self.command_group)
        self.create_subscription(String, '/localization/state', self.on_localization, 1,
                                 callback_group=self.localization_group)
        self.create_service(SetBool, '~/arm', self.arm)
        if self.use_movej:
            self.create_service(Trigger, '~/recover_movej', self.recover_movej)
        self.create_service(SetBool, '~/harvest_cycle', self.harvest_cycle)
        self.create_subscription(String, '/servo/harvest_candidate', self.on_harvest_candidate, 1,
                                 callback_group=self.command_group)
        if not dedicated_control:
            self.create_timer(CONTROL_PERIOD_S, self.tick)
        self.create_timer(0.2, self.publish_speed)
        self.create_timer(0.2, self.publish_follow_state)
        self.publish_speed()
        self.publish_follow_state()
        if dedicated_control:
            # Numerical IK must not hold the control worker's Python GIL.
            # Spawn avoids forking an initialized ROS/DDS/SDK process.
            self.ik_pool = ProcessPoolExecutor(max_workers=1,
                                              mp_context=multiprocessing.get_context('spawn'))
            self.ik_future = self.ik_pool.submit(warmup_ik_worker)
        self.get_logger().info(f'FR5 bridge connected. execute={self.execute}; armed=False')

    # 独立回调组接收心跳；状态改变或非跟随状态时提升 epoch，令旧 IK 结果失效。
    def on_localization(self, msg):
        with self.command_lock:
            previous = self.localization
            self.localization, self.localization_received = msg.data, time.monotonic()
            if self.use_movej:
                return
            if self.harvest_phase not in ('BLIND_APPROACH', 'CUT_DRY_RUN', 'RETURN_HOME') and (msg.data != previous or msg.data not in ('COARSE', 'FINE')):
                self.command_epoch += 1
                self.command = None
                self.last_ik_goal = None

    # 发布跟随意图、SDK 使能、当前模式/故障、定位年龄和控制耗时，供 Web 展示。
    def publish_follow_state(self):
        harvest_log = (self.harvest_phase, self.harvest_event)
        if harvest_log != self.harvest_logged and self.harvest_phase != 'IDLE':
            self.get_logger().info('HARVEST '+json.dumps(dict(phase=self.harvest_phase, event=self.harvest_event, dry_run=True)))
        self.harvest_logged = harvest_log
        with self.command_lock:
            localization, received = self.localization, self.localization_received
            movej = None
            if self.use_movej:
                clock_ns = self.get_clock().now().nanoseconds
                sample = self.movej_observations.latest(clock_ns)
                movej = dict(role=self.movej_observations.role, phase=self.movej_phase,
                             sample_age_ms=None if sample is None else (clock_ns-sample[0])/1e6,
                             hover_s=None if self.movej_hover_since is None else
                             max(0., (clock_ns-self.movej_hover_since)/1e9),
                             recovering=self.movej_recovery_until is not None,
                             interval_s=INTERVAL_S, sent=self.movej_sent, linear_sent=self.movej_linear_sent,
                             cycles=self.movej_cycles, final_tip_error_mm=self.movej_contact,
                             eih_hover_mm=(TCP_Z_M+APPROACH_M)*1000, eth_hover_mm=self.movej_eth_distance*1000,
                             moving=self.armed, sdk_speed_percent=MOVEJ_SPEED_PERCENT*self.speed_scale)
        age = None if received is None else max(0.0, time.monotonic()-received)
        self.follow_status.publish(String(data=json.dumps(dict(
            enabled=self.follow_requested, drive_armed=self.armed, mode=self.mode,
            motion_backend=self.backend, movej=movej, fault=self.fault,
            reason=self.command_error if self.use_movej or self.mode == 'WAITING_COMMAND' else '',
            localization_state=localization, localization_age_s=age,
            localization_timeout_s=LOCALIZATION_TIMEOUT_S,
            control_timing=dict(self.timing), fault_timing=self.fault_timing,
            harvest=dict(phase=self.harvest_phase, requested=self.harvest_requested, dry_run=True,
                         progress_mm=0. if self.harvest_trajectory is None else self.harvest_trajectory.progress*1000,
                         last_event=self.harvest_event, cut_output_connected=False),
            home_joint_deg=np.rad2deg(self.home).tolist()))))

    # 先合并当前值与拟修改值，再检查整组运动参数；回调只验证，不提前提交状态。
    def validate_parameters(self, parameters):
        limits = {name: self.get_parameter(name).value for name in
                  ('linear_speed_m_s', 'angular_speed_rad_s', 'max_joint_accel_rad_s2')}
        for parameter in parameters:
            if parameter.name in ('motion_backend', 'yolo_distance_m'):
                return SetParametersResult(successful=False, reason='MoveJ configuration requires monitor reload')
            if parameter.name == 'speed_scale':
                value = parameter.value
                if type(value) is not float or not np.isfinite(value) or not 0.1 <= value <= 1.0:
                    return SetParametersResult(successful=False, reason='速度倍率应在 10%–100% 之间')
            if parameter.name in limits:
                if type(parameter.value) is not float:
                    return SetParametersResult(successful=False, reason='运动参数应为浮点数')
                limits[parameter.name] = parameter.value
        try:
            validate_motion_limits(limits['linear_speed_m_s'], limits['angular_speed_rad_s'],
                                   limits['max_joint_accel_rad_s2'])
        except ValueError as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    # 读取 ROS 已生效参数，发布倍率、原始与有效笛卡尔上限；倍率不缩放关节加速度。
    def publish_speed(self):
        self.speed_scale = self.get_parameter('speed_scale').value
        self.linear_speed = self.get_parameter('linear_speed_m_s').value
        self.angular_speed = self.get_parameter('angular_speed_rad_s').value
        self.max_joint_accel = self.get_parameter('max_joint_accel_rad_s2').value
        self.speed_status.publish(String(data=json.dumps(dict(
            percent=round(self.speed_scale*100, 3), max_joint_speed_rad_s=self.max_joint_speed*self.speed_scale,
            max_joint_accel_rad_s2=self.max_joint_accel, linear_speed_m_s=self.linear_speed,
            angular_speed_rad_s=self.angular_speed,
            effective_linear_mm_s=self.linear_speed*self.speed_scale*1000,
            effective_angular_deg_s=float(np.degrees(self.angular_speed)*self.speed_scale)))))

    # 旧 next_flange_pose 微步入口；收到过完整 desired 流后不再接受它覆盖完整目标。
    def on_command(self, msg):
        self.receive_pose(msg, desired=False)

    # 完整 desired_flange_pose 入口，允许桥接自己规划受限关节推进。
    def on_desired(self, msg):
        self.receive_pose(msg, desired=True)

    def on_movej_center(self, role, msg):
        if msg.header.frame_id != 'base' or not fresh(self, msg.header.stamp, FRAME_AGE_NS/1e9):
            return
        point = np.array([msg.point.x, msg.point.y, msg.point.z])
        if not np.isfinite(point).all():
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        with self.command_lock:
            if not self.follow_requested or self.movej_phase != 'FOLLOW' or stamp <= self.movej_observe_after:
                return
            if self.movej_observations.push(role, stamp, point):
                self.command_epoch += 1
                self.get_logger().info(f'MoveJ Handoff source={role} stamp_ns={stamp} base_xyz_m={point.tolist()}')

    def movej_profile(self):
        return tuple(self.get_parameter(name).value
                     for name in ('speed_scale', 'linear_speed_m_s', 'angular_speed_rad_s'))

    def movej_joint_limits(self):
        controller = self.movej_drive.soft_limits()
        limits = self.model.limits.copy()
        limits[:, 0] = np.maximum(limits[:, 0], controller[:, 0])
        limits[:, 1] = np.minimum(limits[:, 1], controller[:, 1])
        if np.any(limits[:, 0] >= limits[:, 1]):
            raise ValueError('Controller and model joint limits do not overlap')
        return limits

    def hold_movej_plan(self, phase, reason, sample):
        message = f'{phase}: {reason}'
        if self.command_error != message:
            xyz = '' if sample is None else f' stamp_ns={sample[0]} base_xyz_m={sample[1].tolist()}'
            self.get_logger().warning(f'MoveJ preflight hold: {message}{xyz}')
        self.command_error, self.mode = message, 'WAITING_COMMAND'

    def stop_movej(self, reason):
        if self.armed:
            self.movej_drive.stop()
            self.armed = False
            self.movej_goal = None
            self.get_logger().info(f'MoveJ stopped: {reason}')

    def finish_movej_cycle(self):
        if self.movej_recovery_until is not None:
            self.disarm()
            self.get_logger().info('MoveJ operator recovery complete; home reached and motion stopped')
            return
        self.movej_cycles += 1
        self.movej_origin = self.movej_hover_since = None
        self.command_error = ''
        with self.command_lock:
            self.movej_observations.reset()
            self.movej_observe_after = self.get_clock().now().nanoseconds
            self.movej_phase = 'FOLLOW'
            self.command_epoch += 1
        self.mode = 'WAITING_TARGET'
        self.get_logger().info(f'MoveJ cycle #{self.movej_cycles} complete; reset reached, waiting for new XYZ')

    def movej_motion_active(self, now, current, epoch, sample, done):
        if not self.armed:
            return False
        goal, goal_epoch, phase, origin, endpoint, used_sample = self.movej_goal
        elapsed = now-self.movej_last
        if phase == 'FOLLOW' and epoch != goal_epoch:
            self.stop_movej('EIH takeover')
            return True
        linear = phase in ('APPROACH', 'RETRACT')
        reached = np.max(np.abs(self.q-goal)) < np.deg2rad(.3)
        if linear:
            delta = current[:3, 3]-origin[:3, 3]
            axis = endpoint[:3, 3]-origin[:3, 3]
            axis /= np.linalg.norm(axis)
            if np.linalg.norm(delta-axis*np.dot(delta, axis)) > .005:
                raise RuntimeError(f'MoveL {phase} left the checked Cartesian corridor')
            translation, rotation = error(current, endpoint)
            reached = reached and translation < HOVER_TOLERANCE_M and rotation < HOVER_TOLERANCE_RAD
        if done and reached and elapsed > .08:
            self.armed, self.movej_goal = False, None
            self.get_logger().info(f'MoveJ cycle segment completed: {phase} elapsed_s={elapsed:.3f}')
            if phase == 'APPROACH':
                measured_tip = current[:3, 3]+TCP_Z_M*current[:3, 2]
                self.movej_contact = float(np.linalg.norm(measured_tip-used_sample[1])*1000)
                self.get_logger().info(f'MoveL nominal contact: tip_base_m={measured_tip.tolist()} '
                                       f'box_center_base_m={used_sample[1].tolist()} '
                                       f'tip_error_mm={self.movej_contact:.2f}')
                self.movej_phase = 'RETRACT'
            elif phase == 'RETRACT':
                self.movej_phase = 'RETURN_HOME'
            elif phase == 'RETURN_HOME':
                self.finish_movej_cycle()
            return True
        if phase == 'FOLLOW' and sample is None and elapsed >= INTERVAL_S:
            self.stop_movej('no XYZ in next window')
            return True
        timeout = MOVEJ_TIMEOUT_S if phase == 'FOLLOW' else HOME_TIMEOUT_S
        if elapsed > timeout:
            raise RuntimeError(f'MoveJ cycle {phase} timed out (controller_done={done}, within_tolerance={reached})')
        self.mode = 'MOVEJ_MOVING' if phase == 'FOLLOW' else f'MOVEJ_{phase}'
        return True

    def tick_movej(self, now, current):
        with self.command_lock:
            received, epoch = self.localization_received, self.command_epoch
            clock_ns = self.get_clock().now().nanoseconds
            role = self.movej_observations.role
            sample = self.movej_observations.latest(clock_ns)
            eih_hover_sample = self.movej_observations.eih_hover_sample(clock_ns)
        if received is None:
            self.mode = 'WAITING_LOCALIZATION'
            return
        if now-received > LOCALIZATION_TIMEOUT_S:
            raise RuntimeError('Localization heartbeat expired during MoveJ follow')
        if (np.any(self.q <= self.model.limits[:, 0]) or np.any(self.q >= self.model.limits[:, 1])
                or not in_workspace(current, self.minimum, self.maximum)):
            raise RuntimeError('MoveJ feedback outside configured joint/workspace limits')
        if self.movej_recovery_until:
            alarm = self.movej_drive.alarm()
            if alarm != (0, 0):
                if alarm not in RESETTABLE_COMMAND_ALARMS or now > self.movej_recovery_until:
                    raise RuntimeError(f'Controller alarm did not clear: {alarm}')
                self.mode = 'MOVEJ_CLEARING_ALARM'
                return
            self.movej_recovery_until = 0.
        done = self.movej_drive.done()
        if self.movej_motion_active(now, current, epoch, sample, done):
            self.movej_hover_since = None
            return

        phase = self.movej_phase
        aim = None
        distance = TCP_Z_M+APPROACH_M if role == 'eih' else self.movej_eth_distance
        at_hover = False
        still = False
        if phase == 'FOLLOW' and sample is not None:
            point = (eih_hover_sample if eih_hover_sample is not None else sample)[1]
            try:
                aim = rotation_toward(point, current)
            except ValueError:
                pass  # The window planner reports this observation as unreachable.
            if aim is not None:
                translation, rotation = error(current, hover_pose(aim, point, distance))
                at_hover = (translation < HOVER_TOLERANCE_M and rotation < HOVER_TOLERANCE_RAD
                            and pitch_clearance(aim) >= HOVER_PITCH_MARGIN)
            if done and eih_hover_sample is not None and at_hover:
                if self.movej_hover_since is None:
                    self.movej_hover_since = clock_ns
                with self.command_lock:
                    still = self.movej_observations.still_at_hover(clock_ns, self.movej_hover_since)
            else:
                self.movej_hover_since = None
        else:
            self.movej_hover_since = None

        if self.movej_plan is not None:
            self.complete_movej_plan(now, current, done, still)
            return
        if phase == 'FOLLOW':
            self.mode = ('MOVEJ_HOVER' if at_hover else
                         'MOVEJ_WAIT_WINDOW' if sample is not None else 'WAITING_TARGET')
        else:
            self.mode = f'MOVEJ_{phase}'
        if self.command_error:
            self.mode = 'WAITING_COMMAND'
        if not done:
            self.mode = 'MOVEJ_WAIT_IDLE'
            return
        if self.movej_next is None:
            self.movej_next = now+INTERVAL_S
        if now < self.movej_next:
            return
        self.movej_next = now+INTERVAL_S
        if phase == 'FOLLOW' and (sample is None or (at_hover and not still)):
            return
        if still:
            phase = 'APPROACH'
            sample = eih_hover_sample
        profile = self.movej_profile()
        scale, linear, angular = profile
        try:
            limits = self.movej_joint_limits()
            if np.any(self.q <= limits[:, 0]) or np.any(self.q >= limits[:, 1]):
                raise ValueError('Current joints outside the motion range')
        except (ValueError, RuntimeError, XMLRPCError) as exc:
            self.hold_movej_plan(phase, exc, sample)
            return
        if self.ik_pool is None and self.movej_pool is None:
            self.movej_pool = ThreadPoolExecutor(max_workers=1)
        pool = self.ik_pool or self.movej_pool
        start = self.q.copy()
        bounds = (self.minimum, self.maximum)
        if phase in ('APPROACH', 'RETRACT'):
            # Solve the 30 mm nominal stroke against the sampled point and the
            # actual hover, so the endpoint TCP lies on the observed surface.
            endpoint = hover_pose(aim, sample[1], TCP_Z_M) if phase == 'APPROACH' else self.movej_origin
            future = pool.submit(plan_blind_path_worker, start, endpoint, *bounds, APPROACH_M, limits)
        elif phase == 'RETURN_HOME':
            if np.max(np.abs(start-self.home)) < np.deg2rad(.3):
                self.finish_movej_cycle()
                return
            future = pool.submit(check_home_path_worker, start, self.home, *bounds, limits)
        else:
            future = pool.submit(plan_movej_worker, start, sample[1], distance, *bounds,
                                 linear*scale*INTERVAL_S, angular*scale*INTERVAL_S,
                                 limits, APPROACH_M if role == 'eih' else 0.)
        self.movej_plan = MoveJPlan(future, phase, epoch, now, start, profile, limits,
                                   sample if phase in ('FOLLOW', 'APPROACH') else None)
        if not self.command_error:
            self.mode = 'MOVEJ_PLANNING'

    def complete_movej_plan(self, now, current, done, still):
        plan = self.movej_plan
        if not plan.future.done():
            return
        self.movej_plan = None
        if (not done or not self.movej_plan_current(plan, now, still)
                or np.max(np.abs(self.q-plan.start)) > .005):
            return
        try:
            result = plan.future.result()
        except ValueError as exc:
            self.hold_movej_plan(plan.phase, exc, plan.sample)
            return
        if result is None:
            self.command_error = ''
            self.mode = 'MOVEJ_HOVER'
            return

        linear = plan.phase in ('APPROACH', 'RETRACT')
        goal = (np.asarray(result['joints'][-1]) if linear else
                self.home.copy() if plan.phase == 'RETURN_HOME' else result)
        endpoint = np.asarray(result['end']) if linear else None
        joints = np.rad2deg(goal).tolist()
        self.timing['stage'] = 'movej_controller_fk'
        try:
            if not np.array_equal(self.movej_joint_limits(), plan.limits):
                raise ValueError('Controller limits changed during planning')
            description = self.movej_drive.describe(joints)
            if (plan.phase != 'RETURN_HOME'
                    and abs(np.cos(np.deg2rad(description[4]))) < COMMAND_PITCH_MARGIN):
                raise ValueError('Controller reports flange pitch too close to ±90 degrees')
            self.movej_drive.check_goal(description, np.rad2deg(plan.start).tolist(), joints)
            if self.movej_recovery_until is not None:
                self.movej_drive.check_recovery_idle()
        except ValueError as exc:
            self.hold_movej_plan(plan.phase, exc, plan.sample)
            return
        self.movej_drive.check_feedback(time.monotonic())
        if not self.movej_drive.done():
            return
        code, angles = self.rpc.GetActualJointPosDegree()
        measured = np.deg2rad(np.asarray(angles, float))
        if code != 0 or measured.shape != (6,) or not np.isfinite(measured).all():
            raise RuntimeError(f'Invalid joint feedback before MoveJ: {code}')
        if np.max(np.abs(measured-plan.start)) > .005 or not self.movej_plan_current(plan, time.monotonic(), still):
            return

        self.timing['stage'] = 'movej_dispatch'
        self.armed = True  # StopMotion is required when command delivery is uncertain.
        self.movej_goal = (goal, plan.epoch, plan.phase, current.copy(), endpoint, plan.sample)
        started = time.monotonic()
        try:
            if linear:
                self.movej_drive.move_linear(joints, description, plan.profile[0])
                self.movej_linear_sent += 1
            else:
                self.movej_drive.move(joints, description, plan.profile[0])
                self.movej_sent += 1
        except Exception:
            xyz = None if plan.sample is None else plan.sample[1].tolist()
            self.get_logger().error(f'MoveJ cycle dispatch failed phase={plan.phase} base_xyz_m={xyz} '
                                    f'start_deg={np.rad2deg(measured).tolist()} goal_deg={joints} '
                                    f'controller_pose={description}')
            raise
        self.command_error = ''
        if plan.phase == 'APPROACH':
            self.movej_origin = current.copy()
            self.movej_contact = None
            with self.command_lock:
                self.movej_phase = 'APPROACH'
        self.movej_last = time.monotonic()
        self.movej_next = self.movej_last+INTERVAL_S
        self.mode = 'MOVEJ_MOVING' if plan.phase == 'FOLLOW' else f'MOVEJ_{plan.phase}'
        command = f'MoveL #{self.movej_linear_sent}' if linear else f'MoveJ #{self.movej_sent}'
        if plan.sample is not None:
            stamp, center = plan.sample
            vision = f' stamp_ns={stamp} base_xyz_m={center.tolist()}'
        else:
            vision = ''
        if plan.phase != 'RETURN_HOME':
            target_pose = self.model.fk(goal)
            vision += f' flange_z_base={target_pose[:3, 2].round(5).tolist()}'
        if linear:
            vision += f' stroke_mm={np.linalg.norm(endpoint[:3, 3]-current[:3, 3])*1000:.1f}'
        self.get_logger().info(f'{command} phase={plan.phase}{vision} '
                               f'joints_deg={joints} rpc_ms={(self.movej_last-started)*1000:.1f}')

    def movej_plan_current(self, plan, now, still):
        with self.command_lock:
            if (plan.epoch != self.command_epoch or now-self.localization_received > LOCALIZATION_TIMEOUT_S
                    or self.control_stop.is_set() or self.movej_stop_requested.is_set()
                    or plan.profile != self.movej_profile()):
                return False
            if plan.phase == 'APPROACH':
                clock_ns = self.get_clock().now().nanoseconds
                sample = self.movej_observations.latest(clock_ns, FRAME_AGE_NS)
                hover_sample = self.movej_observations.eih_hover_sample(clock_ns)
                return (still and sample is not None and hover_sample is not None
                        and self.movej_observations.still_at_hover(clock_ns, self.movej_hover_since)
                        and np.linalg.norm(hover_sample[1]-plan.sample[1]) <= HOVER_TOLERANCE_M
                        and np.linalg.norm(sample[1]-plan.sample[1]) <= HOVER_TOLERANCE_M)
            # A sample selected on the one-second boundary may finish IK/FK
            # after that boundary. Never deliver a backlogged window.
            return plan.phase != 'FOLLOW' or now-plan.started <= FRAME_AGE_NS/1e9

    # 检查坐标系、时效和工作空间，求 IK 后复核 epoch，作废来源切换前的结果。
    def receive_pose(self, msg, desired):
        if self.harvest_phase in ('PLANNING_BLIND', 'BLIND_APPROACH', 'CUT_DRY_RUN', 'RETURN_HOME'):
            return
        with self.command_lock:
            if not desired and self.desired_seen:
                return
            if desired:
                self.desired_seen = True
            epoch = self.command_epoch
            seed = self.last_ik_goal if desired and self.last_ik_goal is not None else self.q
        try:
            if msg.header.frame_id != 'base' or not fresh(self, msg.header.stamp, 0.3):
                raise ValueError('Invalid command stamp/frame')
            T = pose_matrix(msg.pose)
            current_q = self.q
            if current_q is None or not in_workspace(T, self.minimum, self.maximum):
                raise ValueError('Command outside workspace or no robot state')
            t, a = error(self.model.fk(current_q), T)
            if not desired and (t > 0.005 or a > np.deg2rad(3)):
                raise ValueError('Command step exceeds 5 mm / 3 degrees')
            goal = self.solve_ik(T, current_q if seed is None else seed)
            if not desired and np.max(np.abs(goal-current_q)) > np.deg2rad(5):
                raise ValueError('IK branch jump')
            if not fresh(self, msg.header.stamp, 0.3):
                raise ValueError('Target expired while solving IK')
            with self.command_lock:
                if epoch == self.command_epoch:
                    self.command = (msg.header.stamp, time.monotonic(), goal)
                    self.last_ik_goal = goal if desired else None
                    self.command_error = ''
        except Exception as exc:
            with self.command_lock:
                if epoch == self.command_epoch:
                    self.command = None
                    self.command_error = str(exc)
            self.status.publish(String(data=f'HOLD: {exc}'))

    # 单 worker 规划避免积压；生产模式最多等 IK 200 ms，复位预检查忙时不重复排队。
    def solve_ik(self, target, seed):
        if self.harvest_future is not None and not self.harvest_future.done():
            raise ValueError('Harvest path worker busy')
        if self.ik_pool is None:
            return self.model.ik(target, seed)
        with self.planner_lock:
            if self.home_future is not None and not self.home_future.done():
                raise ValueError('Reset path worker busy')
            if self.ik_future is not None and not self.ik_future.done():
                raise ValueError('IK worker busy / warming up')
            self.ik_future = self.ik_pool.submit(solve_ik_worker, target, seed)
            future = self.ik_future
        try:
            return future.result(timeout=0.2)
        except FutureTimeoutError:
            future.cancel()
            raise ValueError('IK worker exceeded 200 ms') from None

    def harvest_cycle(self, request, response):
        with self.control_lock:
            if not request.data:
                self.disarm()
                response.success, response.message = True, '采摘空跑已取消，伺服已停止'
            elif not self.harvest_enabled or not self.execute or not self.ack or not self.follow_requested or self.fault:
                response.success, response.message = False, '需要可运动的西瓜监控且持续伺服已开启'
            elif self.harvest_requested or self.harvest_phase in ('PLANNING_BLIND', 'BLIND_APPROACH', 'CUT_DRY_RUN', 'RETURN_HOME'):
                response.success, response.message = False, '已有采摘空跑正在执行'
            else:
                self.harvest_requested = True
                self.harvest_trajectory = None
                self.harvest_candidate_data = self.harvest_candidate_time = None
                self.harvest_phase = 'WAIT_STABLE'
                self.harvest_event = 'one_dry_cycle_requested'
                response.success, response.message = True, '单次空跑已请求：平稳悬停后盲逼近100mm，不触发DO，随后复位停止'
            self.publish_follow_state()
        return response

    def on_harvest_candidate(self, msg):
        if not self.harvest_requested or self.harvest_phase not in ('WAIT_STABLE', 'PLANNING_BLIND'):
            return
        try:
            data = json.loads(msg.data)
            if data.get('ready') is not True or data.get('target_kind') != 'xyz_cut':
                self.harvest_candidate_data = None
                return
            stamp_ns = data['stamp_ns']
            age = (self.get_clock().now().nanoseconds-stamp_ns)*1e-9
            if type(stamp_ns) is not int or not 0 <= age <= .3:
                return
            hover = validate(data['hover_pose'])
            with self.control_lock:
                if not self.follow_requested or not self.harvest_requested or self.q is None:
                    return
                self.harvest_candidate_data, self.harvest_candidate_time = data, time.monotonic()
                if self.harvest_phase == 'PLANNING_BLIND':
                    return
                if self.returning_home or self.limiter is None or np.max(np.abs(self.limiter.v)) >= .01:
                    return
                t, a = error(self.model.fk(self.q), hover)
                if t > .003 or a > np.deg2rad(.5):
                    return
                end = blind_endpoint(hover)
                if not in_workspace(end, self.minimum, self.maximum):
                    raise ValueError('盲逼近终点超出工作空间')
                with self.planner_lock:
                    if any(f is not None and not f.done() for f in (self.ik_future, self.home_future, self.harvest_future)):
                        return
                    pool = self.ik_pool
                    if pool is None:
                        if self.harvest_pool is None:
                            self.harvest_pool = ThreadPoolExecutor(max_workers=1)
                        pool = self.harvest_pool
                    self.harvest_anchor = self.q.copy()
                    self.harvest_origin = hover.copy()
                    self.harvest_plan_epoch = self.command_epoch
                    self.harvest_future = pool.submit(plan_blind_path_worker, self.harvest_anchor, end,
                                                       self.minimum, self.maximum)
                    self.harvest_phase = 'PLANNING_BLIND'
                    self.harvest_start_time = time.monotonic()
        except Exception as exc:
            self.harvest_event = 'candidate_rejected: '+str(exc)

    def harvest_goal(self, now):
        if self.harvest_phase == 'PLANNING_BLIND':
            data = self.harvest_candidate_data
            fresh_candidate = bool(data and self.harvest_candidate_time is not None
                and now-self.harvest_candidate_time <= .3
                and 0 <= (self.get_clock().now().nanoseconds-data['stamp_ns'])*1e-9 <= .3)
            if (not fresh_candidate or self.command_epoch != self.harvest_plan_epoch
                    or now-self.harvest_start_time > 30.):
                self.harvest_phase = 'WAIT_STABLE'
                self.harvest_event = 'path_not_committed: vision changed or planning timeout'
                return 'WAITING_COMMAND', self.q
            if not self.harvest_future.done():
                return 'PLANNING_BLIND', self.q
            path = self.harvest_future.result()  # complete only; never block the control loop
            hover = validate(data['hover_pose'])
            t, a = error(hover, self.harvest_origin)
            if t > .003 or a > np.deg2rad(.5) or np.max(np.abs(self.q-self.harvest_anchor)) > .005:
                self.harvest_phase = 'WAIT_STABLE'
                self.harvest_event = 'path_not_committed: hover drifted'
                return 'WAITING_COMMAND', self.q
            self.harvest_trajectory = BlindTrajectory(path['joints'], path['start'], path['end'])
            self.harvest_phase = 'BLIND_APPROACH'
            self.harvest_start_time = self.harvest_last_time = now
            with self.command_lock:
                self.command_epoch += 1
                self.command = self.last_ik_goal = None
            self.harvest_event = 'blind_approach_committed_no_DO'
        if self.harvest_phase == 'BLIND_APPROACH':
            speed = min(BLIND_SPEED_M_S, self.get_parameter('linear_speed_m_s').value)*self.get_parameter('speed_scale').value
            timeout = min(120., max(15., 4*self.harvest_trajectory.length/speed+5))
            if now-self.harvest_start_time > timeout:
                raise RuntimeError('Blind approach timed out; stopped without cut')
            dt, self.harvest_last_time = now-self.harvest_last_time, now
            actual = self.model.fk(self.q)
            offset = actual[:3, 3]-self.harvest_trajectory.start[:3, 3]
            lateral = offset-self.harvest_trajectory.axis*np.dot(offset, self.harvest_trajectory.axis)
            if np.linalg.norm(lateral) > .005:
                raise RuntimeError('Blind approach left 5 mm Cartesian corridor')
            goal = self.harvest_trajectory.advance(dt, actual, speed)
            t, a = error(actual, self.harvest_trajectory.end)
            stopped = self.limiter is not None and np.max(np.abs(self.limiter.v)) < .01
            if self.harvest_trajectory.progress >= self.harvest_trajectory.length and t < .001 and a < np.deg2rad(.5) and stopped:
                self.harvest_phase = 'CUT_DRY_RUN'
                self.harvest_last_time = now
                self.harvest_event = 'cut_skipped_no_tool_no_DO'
                # Reserved cut-output boundary: no channel/polarity is configured,
                # so no physical DO operation is permitted in this dry cycle.
                self.harvest_events.publish(String(data=json.dumps(dict(event=self.harvest_event,
                    dry_run=True, actual_cut=False, tcp_z_m=.20, blind_distance_m=.10))))
            return 'BLIND_APPROACH', goal
        if self.harvest_phase == 'CUT_DRY_RUN':
            if now-self.harvest_last_time < .2:
                return 'CUT_DRY_RUN', self.q
            self.harvest_phase = 'RETURN_HOME'
            self.cancel_home_plan()
        if self.harvest_phase == 'RETURN_HOME':
            return self.prepare_home()
        return 'WAITING_COMMAND', self.q

    # 获取控制锁后处理人工启停，使服务与 ServoJ/SDK 结束互斥。
    def arm(self, request, response):
        if self.use_movej and not request.data:
            self.movej_stop_requested.set()
        with self.control_lock:
            return self._arm(request, response)

    def recover_movej(self, request, response):
        with self.control_lock:
            try:
                if not self.use_movej or not self.execute or not self.ack:
                    raise ValueError('需要已启用运动的 MoveJ 监控')
                if self.follow_requested or self.armed or self.fault is None:
                    raise ValueError('需要处于已停止的 MoveJ 故障状态')
                if (self.localization_received is None
                        or time.monotonic()-self.localization_received > LOCALIZATION_TIMEOUT_S):
                    raise ValueError('定位心跳未就绪')
                self.movej_drive.check_recovery_idle()
                code, values = self.rpc.GetActualJointPosDegree()
                q = np.deg2rad(np.asarray(values, float))
                if code != 0 or q.shape != (6,) or not np.isfinite(q).all():
                    raise ValueError(f'关节反馈不可用 ({code})')
                limits = self.movej_joint_limits()
                check_home_path_worker(q, self.home, self.minimum, self.maximum, limits)
                self.movej_drive.check_recovery_idle()
                alarm = self.movej_drive.clear_command_alarm()
            except (ValueError, RuntimeError, OSError, XMLRPCError) as exc:
                response.message = str(exc)
                self.get_logger().warning(f'MoveJ operator recovery refused: {exc}')
                return response
            now = time.monotonic()
            self.movej_stop_requested.clear()
            self.movej_recovery_until = now+3.
            self.movej_phase = 'RETURN_HOME'
            self.movej_next = now+INTERVAL_S
            self.follow_requested = True
            self.fault = self.fault_timing = None
            self.mode = 'MOVEJ_CLEARING_ALARM'
            response.success = True
            response.message = '已请求清除指令报警，确认报警消失后执行一次复位'
            self.get_logger().info(f'MoveJ operator requested recovery from alarm {alarm}')
            self.publish_follow_state()
            return response

    # 停止立即撤销请求；恢复仅在 execute/hardware_ready 成立时开启持续意图并清除故障。
    # 开启请求不立即调用 ServoMoveStart，控制循环等到合适目标或复位计划才使能。
    def _arm(self, request, response):
        if not request.data:
            failure = self.disarm()
            response.success = failure is None
            response.message = failure or ('MoveJ 跟随已停止' if self.use_movej else '持续伺服已停止')
        elif not self.execute or not self.ack:
            response.success, response.message = False, '机器人桥未开放实体运动'
        elif self.use_movej and self.armed and not self.follow_requested:
            response.success, response.message = False, 'MoveJ 停止未确认，请先停止运动'
        elif self.follow_requested:
            response.success = True
            response.message = 'MoveJ 跟随已开启' if self.use_movej else '持续伺服已开启'
        else:
            if self.use_movej:
                try:
                    alarm = self.movej_drive.alarm()
                except RuntimeError as exc:
                    response.message = str(exc)
                    return response
                if alarm != (0, 0):
                    self.fault, self.mode = f'Fairino controller alarm: {alarm}', 'FAULT'
                    response.message = f'控制器报警 {alarm}，请先处理报警'
                    self.publish_follow_state()
                    return response
                self.movej_stop_requested.clear()
                self.movej_observe_after = self.get_clock().now().nanoseconds
                self.movej_next = time.monotonic()+INTERVAL_S
            self.follow_requested = True
            self.loss_since = self.fault = None
            self.fault_timing = None
            self.returning_home = self.home_complete = False
            self.mode = 'WAITING_TARGET'
            response.success = True
            response.message = ('MoveJ 跟随已开启，按秒等待有效瓜框中心 XYZ'
                                if self.use_movej else '持续伺服已开启，等待有效目标或复位')
        self.publish_follow_state()
        return response

    # 允许从控制线程或人工服务进入；RLock 支持故障处理时重入。
    def disarm(self):
        with self.control_lock:
            return self._disarm()

    # 撤销跟随并结束已使能 SDK，清除命令/限幅器/复位状态；epoch 使并发旧 IK 无法重新激活。
    def _disarm(self):
        self.harvest_requested = False
        if self.harvest_phase not in ('IDLE', 'COMPLETE'):
            self.harvest_phase = 'CANCELLED'
        self.harvest_candidate_data = self.harvest_candidate_time = None
        if self.harvest_future is not None:
            self.harvest_future.cancel()
        self.follow_requested = False
        failure = None
        if self.armed:
            try:
                if self.use_movej:
                    self.stop_movej('manual stop, fault, or shutdown')
                else:
                    self.armed = False
                    code = self.rpc.ServoMoveEnd()
                    if code != 0:
                        raise RuntimeError(f'controller returned {code}')
            except Exception as exc:
                operation = 'StopMotion' if self.use_movej else 'ServoMoveEnd'
                failure = f'{operation} failed: {exc}; use hardware stop'
                self.get_logger().error(failure)
        self.limiter = None
        self.last_servo_sent = None
        self.timing['command_gap_ms'] = 0.0
        with self.command_lock:
            self.command_epoch += 1
            self.command = None
            self.last_ik_goal = None
            if self.use_movej:
                self.movej_observations.reset()
                self.movej_phase = 'FOLLOW'
                self.movej_recovery_until = None
                self.movej_hover_since = self.movej_origin = None
                self.movej_next = None
                self.command_error = ''
        self.loss_since = None
        self.returning_home = self.home_complete = False
        self.cancel_home_plan()
        self.mode = 'DISARMED' if self.execute else 'READ_ONLY'
        return failure

    # 撤销复位计划锚点；运行中 Future 即使无法取消，完成结果也不能直接触发运动。
    def cancel_home_plan(self):
        with self.planner_lock:
            self.home_anchor = None
            if self.home_future is not None:
                self.home_future.cancel()
                if self.home_future.done():
                    self.home_future = None

    # 先受限减速，再后台检查 81 点复位路径；控制线程只读已完成结果，不阻塞等待。
    # 使用结果前检查实测关节相对规划起点漂移，超过 0.005 rad 则重新规划。
    def prepare_home(self):
        # The 81-point preflight is deliberately outside the 100 Hz SDK worker.
        # First finish bounded braking so its start pose remains meaningful.
        if self.armed and self.limiter is not None and np.max(np.abs(self.limiter.v)) > 0.01:
            return 'BRAKING_FOR_HOME', None
        with self.planner_lock:
            if self.home_future is not None and self.home_anchor is None:
                if not self.home_future.done():
                    return 'PREPARING_HOME', None
                self.home_future = None
            if self.home_future is None:
                if self.ik_future is not None and not self.ik_future.done():
                    return 'PREPARING_HOME', None
                pool = self.ik_pool
                if pool is None:
                    # Legacy executor/manual-tick mode used by offline clients.
                    if self.home_pool is None:
                        self.home_pool = ThreadPoolExecutor(max_workers=1)
                    pool = self.home_pool
                self.home_anchor = self.q.copy()
                self.home_future = pool.submit(self.home_path_checker, self.home_anchor, self.home,
                                               self.minimum, self.maximum)
                return 'PREPARING_HOME', None
            if not self.home_future.done():
                return 'PREPARING_HOME', None
            valid = self.home_future.result()  # Already completed: never wait here.
            moved = np.max(np.abs(self.q-self.home_anchor)) > 0.005
            self.home_future, self.home_anchor = None, None
        if moved:
            return 'PREPARING_HOME', None
        if valid is not True:
            raise RuntimeError('Reset path validation failed')
        self.returning_home = True
        return 'RETURNING_HOME', self.home

    # 根据心跳、定位状态、命令时效和复位进度选择（模式、关节目标）。
    # 只有 HOLD 持续达到延时才准备复位；WAITING_TF 等状态清除丢失计时并等待。
    def follow_goal(self, now):
        with self.command_lock:
            localization, received, command = self.localization, self.localization_received, self.command
        if received is None:
            return 'WAITING_LOCALIZATION', None
        if now-received > LOCALIZATION_TIMEOUT_S:
            raise RuntimeError(f'Localization heartbeat expired (age={now-received:.3f}s > '
                               f'{LOCALIZATION_TIMEOUT_S:.3f}s)')
        # 复位一旦真正开始就完整执行；接近复位角且指令速度已低时才进入等待目标。
        if self.returning_home:
            stopped = self.limiter is not None and np.max(np.abs(self.limiter.v)) < 0.01
            if np.max(np.abs(self.q-self.home)) < np.deg2rad(0.3) and stopped:
                self.returning_home, self.home_complete = False, True
                if self.harvest_phase == 'RETURN_HOME':
                    self.harvest_phase = 'COMPLETE'
                    self.harvest_event = 'dry_cycle_complete_no_actual_cut'
                return 'WAITING_TARGET', self.home
            return 'RETURNING_HOME', self.home
        if self.harvest_phase in ('PLANNING_BLIND', 'BLIND_APPROACH', 'CUT_DRY_RUN', 'RETURN_HOME'):
            return self.harvest_goal(now)
        if localization in ('COARSE', 'FINE'):
            self.cancel_home_plan()
            self.loss_since = None
            self.home_complete = False
            if (command is not None and fresh(self, command[0], 0.3)
                    and now-command[1] <= 0.12):
                return 'FOLLOWING_ETH' if localization == 'COARSE' else 'FOLLOWING_EIH', command[2]
            return 'WAITING_COMMAND', None
        if localization != 'HOLD':
            self.loss_since = None
            self.cancel_home_plan()
            return 'WAITING_COMMAND', None
        if self.loss_since is None:
            self.loss_since = now
        if now-self.loss_since < self.home_delay:
            return 'WAITING_TARGET', None
        if self.home_complete:
            return 'WAITING_TARGET', self.home
        return self.prepare_home()

    # 必要时使能 SDK 并复查心跳，然后依次做笛卡尔速度、关节加速度/限位和工作空间检查。
    # 最后将弧度转换为度发送 ServoJ；SDK 调用前后都检查真实指令间隔与单次调用时长。
    def send_servo_goal(self, goal, current):
        if self.control_stop.is_set():
            return
        if not self.armed:
            self.timing['stage'] = 'sdk_enable'
            begin = time.monotonic()
            code = self.rpc.ServoMoveStart()
            self.timing['enable_ms'] = (time.monotonic()-begin)*1000
            if code != 0:
                raise RuntimeError(f'ServoMoveStart returned {code}')
            self.armed = True
            self.last_servo_sent = None
            self.last_tick = time.monotonic()
            self.limiter = JointLimiter(self.q, self.max_joint_speed*self.get_parameter('speed_scale').value,
                                        self.max_joint_accel)
            # Revalidate after a potentially slow enable, before the first
            # position command. A lost heartbeat still faults immediately.
            self.mode, refreshed_goal = self.follow_goal(time.monotonic())
            goal = self.q if refreshed_goal is None else refreshed_goal
        self.timing['stage'] = 'planning'
        if not in_workspace(current, self.minimum, self.maximum):
            raise RuntimeError('Current pose outside workspace')
        if self.limiter is None or np.max(np.abs(self.limiter.q-self.q)) > 0.05:
            raise RuntimeError('Commanded/measured joint following error exceeds 0.05 rad')
        self.limiter.max_speed = self.max_joint_speed*self.get_parameter('speed_scale').value
        self.limiter.acceleration = self.get_parameter('max_joint_accel_rad_s2').value
        scale = self.get_parameter('speed_scale').value
        cartesian_scale = cartesian_velocity_scale(
            self.model, self.limiter.q, self.limiter.desired_velocity(goal), self.limiter.period,
            min(self.get_parameter('linear_speed_m_s').value, BLIND_SPEED_M_S if self.harvest_phase == 'BLIND_APPROACH' else float('inf'))*scale,
            self.get_parameter('angular_speed_rad_s').value*scale)
        q_next = self.limiter.step(goal, velocity_scale=cartesian_scale)
        if (np.any(q_next <= self.model.limits[:, 0]) or np.any(q_next >= self.model.limits[:, 1])
                or not in_workspace(self.model.fk(q_next), self.minimum, self.maximum)):
            raise RuntimeError('Joint / workspace limit')
        if self.control_stop.is_set():
            return
        self.timing['stage'] = 'servoj'
        begin = time.monotonic()
        self.check_control_deadline(begin)
        code = self.rpc.ServoJ(np.rad2deg(q_next).tolist(), [0.0]*4,
                               acc=0.0, vel=0.0, cmdT=0.01, filterT=0.0, gain=0.0)
        end = time.monotonic()
        self.timing['servoj_ms'] = (end-begin)*1000
        if code != 0:
            raise RuntimeError(f'ServoJ returned {code}')
        # A slow synchronous SDK call must also trip the watchdog; resetting
        # the timestamp unconditionally would hide a real communications stall.
        self.check_control_deadline(end)
        if end-begin > CONTROL_TIMEOUT_S:
            self.raise_control_watchdog(end-begin)
        self.last_servo_sent = end

    # 从上一次成功 ServoJ 应答起计时；已使能时超过 50 ms 抛出故障。
    def check_control_deadline(self, now):
        gap = 0.0 if self.last_servo_sent is None else now-self.last_servo_sent
        self.timing['command_gap_ms'] = gap*1000
        if self.armed and gap > CONTROL_TIMEOUT_S:
            self.raise_control_watchdog(gap)

    # 在异常文本中保留指令间隔、周期、上一拍工作量、ServoJ 耗时及执行阶段。
    def raise_control_watchdog(self, gap):
        self.timing['command_gap_ms'] = gap*1000
        raise RuntimeError(f'Control watchdog expired (command_gap={gap*1000:.1f}ms > '
                           f'{CONTROL_TIMEOUT_S*1000:.0f}ms; period={self.timing["period_ms"]:.1f}ms; '
                           f'previous_work={self.timing["work_ms"]:.1f}ms; '
                           f'ServoJ={self.timing["servoj_ms"]:.1f}ms; read={self.timing.get("read_ms", 0.):.1f}ms; '
                           f'lock_wait={self.timing.get("control_lock_wait_ms", 0.):.1f}ms; stage={self.timing["stage"]})')

    # 锁住完整控制周期，避免人工停止与该拍的 SDK 指令交错。
    def tick(self):
        waiting = time.monotonic()
        with self.control_lock:
            self.timing['control_lock_wait_ms'] = (time.monotonic()-waiting)*1000
            self._tick()

    # 每拍读取真实角度，更新 FK/TF，选取目标并下发；异常时冻结耗时快照并停止持续请求。
    def _tick(self):
        now = time.monotonic()
        dt, self.last_tick = now-self.last_tick, now
        self.timing['period_ms'] = dt*1000
        try:
            self.timing['stage'] = 'cycle_start'
            if self.follow_requested and self.armed and not self.use_movej:
                self.check_control_deadline(now)
            self.timing['stage'] = 'read_state'
            if self.use_movej:
                self.movej_drive.check_feedback(now)
            start = self.get_clock().now()
            read_start = time.monotonic()
            code, values = self.rpc.GetActualJointPosDegree()
            self.timing['read_ms'] = (time.monotonic()-read_start)*1000
            end = self.get_clock().now()
            if code != 0 or (end-start).nanoseconds > 80_000_000:
                raise RuntimeError(f'Robot read error/latency: {code}')
            self.q = np.deg2rad(np.asarray(values, float))
            T = self.model.fk(self.q)
            # 机器人反馈 TF 使用读取往返的中点估计时间，不是控制器硬件时间戳。
            stamp = Time(nanoseconds=(start.nanoseconds+end.nanoseconds)//2).to_msg()
            if now-self.last_feedback >= 0.02:
                msg = TransformStamped()
                msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, 'base', 'flange'
                self.dynamic.sendTransform(fill_tf(msg, T))
                js = JointState()
                js.header.stamp, js.name = stamp, [f'joint{i+1}' for i in range(6)]
                js.position = self.q.tolist()
                self.joints.publish(js)
                self.last_feedback = now
            if self.follow_requested:
                self.timing['stage'] = 'select_goal'
                if self.use_movej:
                    self.tick_movej(now, T)
                else:
                    self.mode, goal = self.follow_goal(now)
                    # 目标暂缺但 SDK 已开启时发送受限保持指令，保持持续会话；未使能时不提前开启。
                    if goal is not None or self.armed:
                        self.send_servo_goal(self.q if goal is None else goal, T)
                    if self.harvest_phase == 'COMPLETE':
                        self.disarm()  # one-shot: do not automatically harvest the same fruit again
            else:
                if self.use_movej and self.execute and not self.fault and now-self.last_status >= .1:
                    alarm = self.movej_drive.alarm()
                    if alarm != (0, 0):
                        self.fault = f'Fairino controller alarm: {alarm}'
                        self.get_logger().error(self.fault)
                self.mode = 'FAULT' if self.fault else 'DISARMED' if self.execute else 'READ_ONLY'
            if now-self.last_status >= 0.1:
                self.status.publish(String(data=f'FAULT: {self.fault}' if self.fault else self.mode))
                self.last_status = now
        except Exception as exc:
            self.fault_timing = dict(self.timing, current_work_ms=(time.monotonic()-now)*1000)
            stop_failure = self.disarm()
            self.fault = f'{exc}; {stop_failure}' if stop_failure else str(exc)
            self.mode = 'FAULT'
            self.q = None
            self.status.publish(String(data=f'FAULT: {self.fault}'))
            self.get_logger().error(str(exc))
        finally:
            self.timing['work_ms'] = (time.monotonic()-now)*1000

    # 先完成 worker 预热，再启动专用控制线程；禁止与 ROS 控制定时器同时运行。
    def start_control(self):
        """Run SDK cycles independently of the ROS executor's ready queue."""
        if not self.dedicated_control:
            raise RuntimeError('Cannot run a control worker alongside the ROS control timer')
        if self.control_thread is not None:
            raise RuntimeError('Control worker already started')
        if self.ik_future is not None:
            # Complete spawn/imports before starting the first motion cycle.
            self.ik_future.result(timeout=5)
        self.control_stop.clear()
        self.last_tick = time.monotonic()
        self.control_thread = threading.Thread(target=self.control_loop, name='fr5-control', daemon=True)
        self.control_thread.start()

    # 按单调时钟调度 10 ms 时隙，错过时隙后跳过，不突发补发积压 ServoJ。
    def control_loop(self):
        deadline = time.monotonic()
        try:
            while not self.control_stop.is_set():
                self.tick()
                now = time.monotonic()
                # A slow SDK cycle has already consumed the time slot. Do not
                # add another 10 ms sleep or replay a backlog of missed slots.
                deadline = next_control_deadline(deadline, now, CONTROL_PERIOD_S)
                self.control_stop.wait(max(0.0, deadline-now))
        finally:
            self.disarm()

    # 通知控制循环结束并等待线程退出，确保后续关闭资源时不再发送指令。
    def stop_control(self):
        self.control_stop.set()
        if self.control_thread is not None:
            self.control_thread.join()

    # 按控制线程、规划池、SDK、ROS 的顺序清理，避免后台线程访问已释放连接。
    def destroy_node(self):
        self.stop_control()
        self.disarm()  # stop SDK before waiting for any long background path task
        if self.harvest_pool is not None:
            self.harvest_pool.shutdown(wait=True, cancel_futures=True)
        if self.ik_pool is not None:
            self.ik_pool.shutdown(wait=True, cancel_futures=True)
        if self.home_pool is not None:
            self.home_pool.shutdown(wait=True, cancel_futures=True)
        if self.movej_pool is not None:
            self.movej_pool.shutdown(wait=True, cancel_futures=True)
        self.disarm()
        if self.movej_drive is not None:
            self.movej_drive.close()
        if hasattr(self.rpc, 'CloseRPC'):
            self.rpc.CloseRPC()
        return super().destroy_node()


# 3 线程 ROS 执行器处理心跳/命令/服务；SDK 控制另有线程，数值规划另有进程。
def main(args=None):
    rclpy.init(args=args)
    executor = MultiThreadedExecutor(num_threads=3)
    node = None
    try:
        node = RobotNode(dedicated_control=True)
        executor.add_node(node)
        node.start_control()
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop_control()
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
