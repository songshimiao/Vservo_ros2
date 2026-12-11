# 完整链路入口：双相机 → 两路 detector → localizer → servo → robot_bridge。
# 默认 launch 不允许运动；Web 是否覆盖 execute/auto_start 取决于其启动模式。
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
import yaml
from vservo_ros2.movej_follow import WATERMELON_TARGETS


# 按“通用 YAML → robot_bridge 专属 YAML → 显式 launch 覆盖”顺序合并，确保调速覆盖真正生效。
def robot_control_parameters(path, overrides):
    # Resolve robot defaults before applying launch overrides. An exact
    # /robot_bridge YAML selector otherwise beats launch's generated /** file.
    config = yaml.safe_load(Path(path).read_text())
    return {**config.get('/**', {}).get('ros__parameters', {}),
            **config.get('/robot_bridge', config.get('robot_bridge', {})).get('ros__parameters', {}),
            **overrides}


# 声明可覆盖参数并组装 LaunchDescription；此函数生成启动计划，实际节点由 ROS launch 创建。
def generate_launch_description():
    share = get_package_share_directory('vservo_ros2')
    args = [DeclareLaunchArgument(k) for k in ('eih_intrinsics', 'eth_intrinsics', 'eih_handeye', 'eth_handeye')]
    args += [DeclareLaunchArgument('execute', default_value='false'),
             DeclareLaunchArgument('hardware_ready', default_value='false'),
             DeclareLaunchArgument('speed_scale', default_value='1.0'),
             *[DeclareLaunchArgument(k, default_value='') for k in
               ('linear_speed_m_s', 'angular_speed_rad_s', 'max_joint_accel_rad_s2')],
             DeclareLaunchArgument('auto_start', default_value='false'),
             DeclareLaunchArgument('motion_backend', default_value='auto'),
             DeclareLaunchArgument('eih_serial', default_value='CV27864000EE'),
             DeclareLaunchArgument('eth_serial', default_value='CP08863000Z7'),
             DeclareLaunchArgument('robot_ip', default_value='192.168.58.2'),
             DeclareLaunchArgument('sdk_file', default_value='/home/jetson/fairino_ws/fr_visual_servo/scripts/robot/fairino/Robot.py'),
             DeclareLaunchArgument('board_config', default_value=share+'/config/board.yaml'),
             DeclareLaunchArgument('control_config', default_value=share+'/config/control.yaml'),
             DeclareLaunchArgument('eih_plugin', default_value=''),
             DeclareLaunchArgument('eth_plugin', default_value=''),
             DeclareLaunchArgument('yolo_device', default_value='auto'),
             DeclareLaunchArgument('yolo_max_hz', default_value='8.0'),
             DeclareLaunchArgument('yolo_distance_m', default_value='0.30'),
             DeclareLaunchArgument('aruco_marker_m', default_value='0.080'),
             *[DeclareLaunchArgument(k, default_value=v) for k, v in [('width', '640'), ('height', '480'), ('fps', '30')]],
             DeclareLaunchArgument('target_id', default_value='charuco_board')]
    from launch.substitutions import PythonExpression
    args.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(share+'/launch/dual_camera.launch.py'),
                launch_arguments={**{k: LC(k) for k in ('eih_intrinsics', 'eth_intrinsics', 'eih_serial', 'eth_serial',
                                                    'width', 'height', 'fps')},
                                  'enable_depth': PythonExpression(["'", LC('target_id'), "' in ('watermelon_cut', 'watermelon_center')"])}.items()))
    def motion_backend(context):
        backend = LC('motion_backend').perform(context)
        if backend == 'auto':
            backend = 'movej' if LC('target_id').perform(context) in WATERMELON_TARGETS else 'servoj'
        if backend not in ('movej', 'servoj') or (backend == 'movej' and LC('target_id').perform(context) not in WATERMELON_TARGETS):
            raise ValueError('MoveJ backend requires a Watermelon target')
        return backend

    # 运行到 launch 上下文可求值时再解析速度覆盖；限制 BLAS/OMP 线程，减少规划与控制争用。
    def robot_action(context):
        overrides = {key: float(LC(key).perform(context)) for key in
                     ('linear_speed_m_s', 'angular_speed_rad_s', 'max_joint_accel_rad_s2')
                     if LC(key).perform(context)}
        return [Node(package='vservo_ros2', executable='robot_bridge', name='robot_bridge', output='screen',
                     additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'},
                     parameters=[robot_control_parameters(LC('control_config').perform(context), overrides),
                                 {**{k: LC(k) for k in ('eih_handeye', 'eth_handeye', 'eih_serial', 'eth_serial', 'robot_ip', 'sdk_file')},
                     'target_id': LC('target_id'),
                     'motion_backend': motion_backend(context),
                     'yolo_distance_m': ParameterValue(LC('yolo_distance_m'), value_type=float),
                     'speed_scale': ParameterValue(LC('speed_scale'), value_type=float),
                     **{k: ParameterValue(LC(k), value_type=bool) for k in ('execute', 'hardware_ready', 'auto_start')}}])]
    args.append(OpaqueFunction(function=robot_action))
    def perception_actions(context):
        point_mode = LC('target_id').perform(context) in WATERMELON_TARGETS
        movej_center = motion_backend(context) == 'movej'
        nodes = []
        for role in ('eih', 'eth'):
            nodes.append(Node(package='vservo_ros2', executable='yolo_detector' if point_mode else 'detector',
                namespace=role, name='detector', output='screen',
                additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'},
                parameters=[LC('board_config'), {'role': role, 'plugin': LC(f'{role}_plugin'),
                    'target_id': LC('target_id'), 'yolo_device': LC('yolo_device'), 'movej_center': movej_center,
                    'yolo_max_hz': ParameterValue(LC('yolo_max_hz'), value_type=float),
                    'aruco_marker_m': ParameterValue(LC('aruco_marker_m'), value_type=float)}]))
        return nodes + [Node(package='vservo_ros2', executable='localizer', name='localizer',
                             parameters=[LC('control_config'), {'target_id': LC('target_id'),
                                                               'movej_center': movej_center}])]
    args.append(OpaqueFunction(function=perception_actions))
    args.append(Node(package='vservo_ros2', executable='servo', name='servo',
                     parameters=[LC('control_config'), {'eih_handeye': LC('eih_handeye'),
                        'target_id': LC('target_id'),
                        'yolo_distance_m': ParameterValue(LC('yolo_distance_m'), value_type=float)}]))
    return LaunchDescription(args)
