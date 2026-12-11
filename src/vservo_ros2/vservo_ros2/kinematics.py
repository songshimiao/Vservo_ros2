# FR5 数值运动学：FK 用改进 DH 连乘，IK 用带关节边界的最小二乘。
# 输入关节角为弧度、矩阵平移为米；规划 worker 与 100 Hz SDK 控制线程隔离。
"""MDH parameters copied from fr_visual_servo; no RTB dependency required."""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .geometry import error, validate
from .movej_follow import COMMAND_PITCH_MARGIN, HOVER_PITCH_MARGIN, hover_pose, pitch_clearance
from .point_target import rotation_toward
from .vendor.fairino_dh_params import DEFAULT_QLIM_RAD, get_mdh_params

_worker_model = None


# 在规划进程内懒初始化一个运动学模型，重复任务复用它，减少控制开始后的初始化开销。
def warmup_ik_worker():
    global _worker_model
    if _worker_model is None:
        _worker_model = Kinematics()
    return True


# 进程池入口：以 seed 为初值求解完整法兰目标的六个关节角。
def solve_ik_worker(target, seed):
    warmup_ik_worker()
    return _worker_model.ik(target, seed)


# 在起始角与复位角之间检查 81 个插值点的关节和法兰工作空间边界。
# 这是模型采样预检查，不包含实体障碍物碰撞规划；执行时仍逐步检查边界。
def check_home_path_worker(start, home, minimum, maximum, joint_limits=None):
    check_joint_path(start, home, minimum, maximum, 'Reset', joint_limits)
    return True


def check_joint_path(start, goal, minimum, maximum, name, joint_limits=None):
    from .control import in_workspace

    warmup_ik_worker()
    limits = _worker_model.limits if joint_limits is None else joint_limits
    for q in np.linspace(start, goal, 81):
        if (
            np.any(q <= limits[:, 0])
            or np.any(q >= limits[:, 1])
            or not in_workspace(_worker_model.fk(q), minimum, maximum)
        ):
            raise ValueError(
                f"{name} joint path leaves configured joint / workspace limits"
            )


def plan_movej_worker(start, point, distance, minimum, maximum, translation_step, rotation_step,
                      joint_limits=None, approach_distance=0.):
    from .control import in_workspace, step

    warmup_ik_worker()
    current = _worker_model.fk(start)
    aim = rotation_toward(point, current)
    # Prefer the observed ray and nearby rolls. Then try a small change of
    # approach ray, repositioning hover so +Z still intersects the same XYZ.
    offsets = Rotation.from_euler('xyz', [
        [0, 0, 0], [0, 0, 20], [0, 0, -20], [0, 0, 40], [0, 0, -40],
        [12, 0, 20], [-12, 0, 20], [0, 12, -20], [0, -12, -20],
    ], degrees=True).as_matrix()
    reasons = []
    for offset in offsets:
        orientation = aim @ offset
        if pitch_clearance(orientation) < HOVER_PITCH_MARGIN:
            continue
        target = hover_pose(orientation, point, distance)
        try:
            if not in_workspace(target, minimum, maximum):
                raise ValueError('Hover target outside workspace')
            endpoint = hover_pose(orientation, point, distance-approach_distance)
            if approach_distance and not in_workspace(endpoint, minimum, maximum):
                raise ValueError('EIH approach endpoint outside workspace')
            target_joints = _worker_model.ik(target, start, joint_limits)
            if approach_distance:
                _worker_model.ik(endpoint, target_joints, joint_limits)
            translation, rotation = error(current, target)
            if translation < .003 and rotation < np.deg2rad(.5):
                return None
            waypoint = step(current, target, max_translation=translation_step,
                            max_rotation=rotation_step, gain=1.)
            if pitch_clearance(waypoint[:3, :3]) < COMMAND_PITCH_MARGIN:
                raise ValueError('Intermediate flange pitch too close to ±90 degrees')
            goal = (target_joints if translation <= translation_step and rotation <= rotation_step
                    else _worker_model.ik(waypoint, start, joint_limits))
            check_joint_path(start, goal, minimum, maximum, 'MoveJ', joint_limits)
            return goal
        except ValueError as exc:
            if str(exc) not in reasons:
                reasons.append(str(exc))
    raise ValueError('No reachable approach orientation: '+', '.join(reasons or ['flange pitch near ±90 degrees']))


# 轻量 FR5 模型，不依赖旧工程的 Robotics Toolbox。
class Kinematics:
    # 装载 FR5 的 MDH 参数，并在厂家关节限位两端各留出 3° 裕度。
    def __init__(self):
        self.links = get_mdh_params("FR5")
        self.limits = np.array(DEFAULT_QLIM_RAD) + np.array(
            [np.deg2rad(3), -np.deg2rad(3)]
        )

    # 六轴弧度 → base_T_flange；按关节次序右乘各节 MDH 变换。
    def fk(self, q):
        q = np.asarray(q, float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError("Need six finite joint angles in radians")
        T = np.eye(4)
        for theta, p in zip(q, self.links):
            ct, st = np.cos(theta + p.theta_offset), np.sin(theta + p.theta_offset)
            ca, sa = np.cos(p.alpha), np.sin(p.alpha)
            T = T @ np.array(
                [
                    [ct, -st, 0, p.a],
                    [st * ca, ct * ca, -sa, -p.d * sa],
                    [st * sa, ct * sa, ca, p.d * ca],
                    [0, 0, 0, 1],
                ]
            )
        return T

    # 用有界数值优化寻找邻近 seed 的解，最终还须满足 1 mm / 0.5° 的残差门槛。
    def ik(self, target, seed, joint_limits=None):
        target = validate(target)
        seed = np.asarray(seed, float)
        limits = self.limits if joint_limits is None else joint_limits
        if np.any(seed <= limits[:, 0]) or np.any(seed >= limits[:, 1]):
            raise ValueError("Robot joints outside configured safety margins")

        # 残差拼接平移差与旋转向量差；0.3 是两类残差的数值权重，不是单位转换。
        def residual(q):
            T = self.fk(q)
            return np.r_[
                T[:3, 3] - target[:3, 3],
                Rotation.from_matrix(target[:3, :3].T @ T[:3, :3]).as_rotvec() * 0.3,
            ]

        sol = least_squares(
            residual,
            seed,
            bounds=(limits[:, 0], limits[:, 1]),
            max_nfev=60,
            ftol=1e-8,
            xtol=1e-8,
            gtol=1e-8,
        )
        t, a = error(self.fk(sol.x), target)
        if not sol.success or t > 0.001 or a > np.deg2rad(0.5):
            raise ValueError("IK failed reachability / residual gate")
        if joint_limits is not None and np.any(sol.active_mask):
            raise ValueError("Target IK is at a joint limit")
        return sol.x


def plan_blind_path_worker(start_q, end_pose, minimum, maximum, distance=.10, joint_limits=None):
    """Sample a straight Cartesian path and neighbouring IK, outside control thread.

    Includes joint/FK workspace checks and a 3 mm Cartesian corridor test on
    joint interpolation. This does not perform physical obstacle collision planning.
    """
    from .control import in_workspace
    warmup_ik_worker()
    model = _worker_model
    limits = model.limits if joint_limits is None else joint_limits
    start_q = np.asarray(start_q, float)
    start = model.fk(start_q)
    end = validate(end_pose)
    delta = end[:3, 3]-start[:3, 3]
    length = float(np.linalg.norm(delta))
    if abs(length-distance) > .005:
        raise ValueError(f'Linear path length differs from requested {distance*1000:g} mm')
    if not in_workspace(start, minimum, maximum) or not in_workspace(end, minimum, maximum):
        raise ValueError('Blind path endpoint outside workspace')
    rotation = Rotation.from_matrix(end[:3, :3]@start[:3, :3].T).as_rotvec()
    if np.linalg.norm(rotation) > np.deg2rad(.6):
        raise ValueError('Robot not aligned at harvest hover')
    joints = [start_q.copy()]
    count = int(np.ceil(length/.002))
    previous_pose = start
    for fraction in np.linspace(0., 1., count+1)[1:]:
        pose = np.eye(4)
        pose[:3, 3] = start[:3, 3]+fraction*delta
        pose[:3, :3] = Rotation.from_rotvec(rotation*fraction).as_matrix()@start[:3, :3]
        q = model.ik(pose, joints[-1], joint_limits)
        if np.max(np.abs(q-joints[-1])) > .08:
            raise ValueError('Blind IK branch jump')
        for t in (.25, .5, .75, 1.):
            intermediate = joints[-1]+t*(q-joints[-1])
            actual = model.fk(intermediate)
            expected = previous_pose[:3, 3]+t*(pose[:3, 3]-previous_pose[:3, 3])
            if (np.any(intermediate <= limits[:, 0]) or np.any(intermediate >= limits[:, 1])
                    or not in_workspace(actual, minimum, maximum) or np.linalg.norm(actual[:3, 3]-expected) > .003):
                raise ValueError('Blind joint interpolation leaves workspace / Cartesian corridor')
        joints.append(q)
        previous_pose = pose
    return dict(joints=np.asarray(joints).tolist(), start=start.tolist(), end=end.tolist())
