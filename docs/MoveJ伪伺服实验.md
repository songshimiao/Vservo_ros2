# FR5 MoveJ 伪伺服实验

2026-12-10，在 Jetson 的工作区从 `main` 的 `c95f0d9` 创建 `test_fake_servo_logic`。本分支的两个西瓜监控模式都使用 MoveJ，ID42 继续使用 ServoJ。

## 原工程代码 review

| 环节 | 既有功能和 ROS 接口 |
| --- | --- |
| 相机与标定 | EIH Gemini 305 装在法兰，ETH Gemini 335 固定安装。各 `camera` 发布 `/<role>/image_raw`、`camera_info`、`metadata`，西瓜模式增加逐帧对齐的米制 `depth_aligned`。支持 ChArUco 采样、相机内参、两类手眼标定及独立验证，Web 管理采样和报告。 |
| ArUco | 两路 detector 使用 ArUco ID42 或标定板检测、PnP 和位姿门槛，发布 `/<role>/target_pose` 和 `target_visibility`。 |
| 瓜框与切点 | `yolo_detector` 用原时间戳配对 RGB-D，每路默认最多 8 Hz。YOLO26n `fruit.pt` 输出瓜框。`watermelon_center` 用单瓜框中心 7×7 窗的有效对齐深度均值反投影。`watermelon_cut` 用瓜框派生的 RGB+mask ROI 经 JointNet `joint.pt` 输出根部与剪切区域，按置信度及真实深度选点并反投影。两路每个处理结果发布 `/<role>/cut_detail`、`target_visibility`、`detector_status`，仅有效米制点发布 `target_point`。 |
| 定位 | `localizer` 用图像时刻 TF 把相机点转成基座点并滤波。选先看到目标的一路，当前主相机失效才切换。发布 `/localization/state`（20 Hz）、`target_pose`、`coarse_target_pose`/ `fine_target_pose` 和 `diagnostics`。 `WAITING_TF` 表示仍有视觉但变换尚不可用。 |
| 法兰目标 | `servo` 根据主相机位姿、当前法兰 TF 和悬停距离计算 `/servo/desired_flange_pose`，保留原观测时间戳。 `/servo/next_flange_pose` 是旧版微步接口。切点模式另有采摘空跑就绪诊断。 |
| 原控制桥 | `robot_bridge` 订阅法兰目标和定位心跳，异步做 FR5 IK，调用 `ServoMoveStart` 后用 100 Hz 限速、限加速度的度制关节目标调用 `ServoJ(cmdT=0.01)`。50 ms 指令间隔/SDK 调用保护和 0.5 s 定位心跳保护；停止调用 `ServoMoveEnd`。双路丢失可复位，原切点模式另有无 DO 的盲逼近采摘空跑。桥发布 `/robot/joint_states`、`/robot/servo_state`、`/robot/speed_status`、状态和 TF。 |
| Web | 订阅相机、目标、定位和桥接状态，叠图按原图时间戳匹配。控制按钮通过 HTTP 调用 `/robot_bridge/arm`，调速使用 ROS 原子参数服务，监控启动和停止由 Web 管理进程。 |

## Jetson 实测推理和发布率

设备为 Jetson Orin Nano Super，`aarch64`、ROS 2 Humble、CUDA 设备 `cuda:0`。使用现有 FP32 权重和生产预处理、后处理。单实例逐阶段在 EIH、ETH 各抓取一张 640×480 正样本，各预热 20 次并计时 100 次，计时边界同步 CUDA。每阶段的合计平均值为 `200 / 两路累计秒数`，单位 fps。组合阶段包含瓜框和二维剪切预测，RGB-D 反投影、ROS 传递和限频体现在线上发布测试中。原始图片的 SHA-256 在日志中。

| 单实例阶段 | EIH fps | ETH fps | 合计平均 fps |
| --- | ---: | ---: | ---: |
| YOLO 瓜框 | 31.76 | 30.86 | **31.30** |
| JointNet 剪切点阶段（含 ROI、推理和二维后处理） | 26.34 | 31.56 | **28.71** |
| YOLO 瓜框 + JointNet 二维剪切流水线 | 15.47 | 15.62 | **15.54** |

双 Gemini 以 640×480@30 运行，两个检测进程同时运行。每种模式采样约 20 秒，按 `cut_detail` 原图时间戳去重，用结果数除以采样秒数。另计有效 XYZ 与真正执行过剪切阶段的结果。

| 双路模式 | EIH 处理结果 fps | ETH 处理结果 fps | 每路平均 fps | EIH / ETH 有效 XYZ fps |
| --- | ---: | ---: | ---: | ---: |
| 框中心（YOLO + RGB-D） | 8.00 | 7.95 | **7.97** | 8.00 / 7.95 |
| 剪切点（YOLO + JointNet + RGB-D） | 7.95 | 7.95 | **7.95** | 2.30 / 0.00 |

剪切点模式每路 159 次都执行了剪切预测。EIH 有 46 次有效 XYZ、54 次未通过可剪区域、59 次深度拒绝；ETH 的 159 次均未通过可剪区域。该结果只对应本次摆放和机位。单实例实图记录、固定输入复核、双路端到端记录及逐进程日志分别见 [实图模型日志](fake-servo-yolo-model-live-frames.log)、[固定输入日志](fake-servo-yolo-model.log)、[双路发布日志](fake-servo-yolo-topics.log) 和 [相机日志](fake-servo-yolo-cameras.log)。

## MoveJ 循环控制

1. `robot_bridge` 独占 SDK 调用。选中一路后，通过 `/<role>/target_visibility` 按原图时间戳统计新处理结果，重复包和另一相机的包不计数。无效 XYZ 的处理结果也计数，同时撤销旧目标。相机交接重计，手动停止清计数，检测结果超期清窗口。
2. 处理帧门槛为 `ceil(movej_reference_fps × movej_interval_s)`。按当前 8 Hz 限频和实测发布率，默认参数为 8.0 fps 与 1.5 s，即 12 帧。若实测持续 20 fps 并相应配置上限和参考率，则为 30 帧。已下发段之间还须相隔至少 1.5 s；循环忙时最多保持一个待触发窗口。任何失效期间均不得补发旧姿态。
3. 下发还要求基座法兰目标对应当前主相机一个通过校验的观测帧，且观测年龄 ≤300 ms、定位心跳 ≤0.5 s、控制器报告上一段完成。对于同一观测，50 Hz 的法兰目标重复发布不会增加处理帧数。
4. 局部三维点由对齐深度和相机 K/D 反投影，取米制 `p_camera`。 `localizer` 在图像时刻应用 `base_T_camera`，得到滤波的 `p_base`。`servo` 锁定首次法兰朝向目标的 +Z 方向和滚转参考，采用 `p_flange = p_base − 0.30 × z_flange` 生成法兰悬停位姿；YOLO 的 XYZ 不含测得的姿态。
5. 以当前实测关节角为起点提取短段，平移上限为 15 mm、姿态上限 3°，两者也受 Web 速度设定乘倍率和参考间隔约束。后台 IK 和 81 点关节插值检查工作空间及关节限位，超过每轴 5° 的候选会拒绝。小于 3 mm 和 0.5° 时保持悬停。检查结果过期、换相机、停机、速度设置变化或起点漂移后作废。
6. 通过后向控制器查询正运动学以填入 MoveJ 的描述位姿，并再次核验视觉时效和终止请求，再以六轴角度下发一次 `MoveJ(tool=0,user=0,vel=5%×Web倍率,blendT=0)`。桥轮询控制器完成状态及实测关节角，超时 5 s 则停止并锁存故障。目标丢失、定位源变化、人工停止或退出时，桥对进行中的自有段调用 `StopMotion`。实验模式停在当前附近并等待重捕获，无自动复位或采摘空跑。

这是分段关节空间运动，段间有停顿。控制器生成段内速度和加速度，Web 的线速/角速参与每段位移上限，不能当作控制器实际速度或 ServoJ 的逐拍加速度约束。15 mm/3° 和 5° 是单段限制。使用工具号和工件号 0，现场需核对实际配置及路径间隙。模型路径检验覆盖限位和法兰工作空间，实体障碍和各连杆碰撞需现场核验。

## 运行与复测

```bash
cd /home/jetson/fairino_ws/Vservo_ros2
git switch test_fake_servo_logic
source /opt/ros/humble/setup.bash
bash scripts/check_watermelon.sh
source install/local_setup.bash
ros2 run vservo_ros2 web_console --read-only
```

1. 结束旧监控，保持 Web、ROS 观测终端使用同一域。打开 Jetson 的 `http://127.0.0.1:8088`，选择「西瓜主体检测框中心」或「西瓜瓜藤剪切点」，启动监控，检查双路叠图、光学系 XYZ、基座定位和切换情况。
2. 在同域 ROS 终端运行 `python3 scripts/benchmark_yolo.py topics --target watermelon_cut --seconds 20`。测框中心时同时把 Web 目标和命令参数换成 `watermelon_center`。单实例可在结束监控后用 `python3 scripts/benchmark_yolo.py model --image /path/to/positive.png --frames 100 --warmup 20` 测量；省略 `--image` 使用可复现的固定输入。
3. 实机运动验收时关闭只读监控，使用 `ros2 run vservo_ros2 web_console --allow-motion`，应用 10% 倍率，启动西瓜监控，点击「开启 MoveJ 跟随」。观察帧计数、下发段数、控制器反馈以及机械臂分段靠近。用「停止 MoveJ 跟随」中止正在执行的段，用「结束监控」退出本组节点。
4. CLI 的 `visual_servo.launch.py` 可覆盖 `yolo_max_hz`、`movej_reference_fps`、`movej_interval_s`。默认 `motion_backend:=auto` 根据目标选桥接模式。同一套标定若要重现旧西瓜跟随，可明确使用 `motion_backend:=servoj`。

## 本轮验证与操作记录

- 先核对交接、版本、未提交状态、设备和进程，再创建分支。实测基线时只启动两路 RGB-D 相机和检测节点，于本机 ROS 域 92 分别采样；两台相机和检测进程均在测完后退出。
- 在 Jetson 更新节点和 Web，使用域 91 执行源码离线回归、原生构建和两种权重热身，并做 JS/Python 静态检查。假 SDK 验证达到帧门槛才发一次，正在执行时不重叠，间隔不足时不下发，视觉失效和人工停止调用 `StopMotion`，RPC 丢失响应时不会重发。见 [原生回归日志](fake-servo-jetson-check.log)。
- 域 93、端口 8093 使用独立临时工作区和原标定副本，实测通过 HTTP 启停两个只读西瓜监控，读到双路原图和叠图、控制器关节及 TF。两种模式都报告 12 帧门槛和 0 已下发段，并拒绝只读期间运动请求。持续采样时框中心 40 次快照有 36 次进入 FINE/COARSE，切点 40 次有 39 次 HOLD。见 [Web 实测日志](fake-servo-web-check.log) 和 [控制器只读反馈](fake-servo-controller-readonly.log)。
- 首次停止监控时出现检测线程发布与 ROS 关停竞争。修复后两种模式退出时没有再出现该异常。切点监控退出时仍观察到 Humble localizer 执行器的 coroutine 警告，进程正常退出。见 [修复前退出日志](fake-servo-web-native-before-shutdown-fix.log) 和 [复测退出日志](fake-servo-web-native.log)。
- 本轮没有执行实体 MoveJ。控制器对 MoveJ 指令的响应、段内实际速度和实际停机距离待现场验收。当前剪切点有效率明显低于处理率，需优先核对 EIH 切点和深度诊断。
