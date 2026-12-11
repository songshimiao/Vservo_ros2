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

## 现场未动的排查结果

- Jetson 的两个 ROS 桥接日志分别记录了该监控会话的 `MoveJ #1 eth`，控制器 RPC 返回成功。发送后 26.5 ms 和 58.5 ms 即调用 `StopMotion`，没有段完成记录。原代码遇到无效视觉帧、选中状态变化或观测超期就会立即撤销正在执行的段。旧日志未区分停止分支，无法确定每次是哪个条件先触发。
- 最后一次 `watermelon_cut` 的 Web 启动日志显示两路都是 640×480@30。两路反复报告 `no_cut_region`，即使画面有框也可能一直没有切点 XYZ。相机采集、推理处理和 MoveJ 调度是三个不同频率。
- 原始条目与现场 Web 操作记录摘录保存在 [现场日志](fake-servo-handoff-field.log)。每次开启监控都会启动新的机器人桥，`sent` 从零开始。

## 当前 MoveJ 循环控制

[现行流程图 SVG](MoveJ伪伺服流程.svg) · [Mermaid 源码](MoveJ伪伺服流程.mmd) · [现场问题与下一轮验收](MoveJ伪伺服现场问题与验收.md)

1. 两种西瓜模式均从单瓜框中心 7×7 窗内的有效同帧对齐深度生成相机 XYZ。剪切点模式仍计算并显示瓜藤诊断。相机端发布 `/<role>/movej_center`，定位端用原图时间的 TF 发布 `/localization/<role>_movej_center`。仅二维框、无有效深度、无对应 TF 时没有可用的 MoveJ XYZ。
2. 桥接每秒取一次主相机最近 1 秒内的最新有效 XYZ。一个有效结果已足够，不再累计 12 个处理帧。相邻指令至少间隔 1 秒，等待控制器确认上一段完成，不补发旧窗口。单帧漏检不会立即中止单段；执行一秒后若下一窗口仍无可用 XYZ，则停止跟随段并等待重捕获。
3. Handoff 中 ETH 可先引导，EIH 一有有效 XYZ 就接管。接管时作废 ETH 的计划并停止仍在执行的 ETH 段。EIH 丢失时继续等 EIH；完成采摘、退回和复位后重新开始选源。
4. 每次跟随规划从当前法兰位置到瓜框中心计算首选 +Z，优先沿用当前滚转，必要时尝试滚转或小幅调整接近方向。悬停目标为 `p_flange = p_box − d × z_approach`，使每个候选姿态的 +Z 都从候选悬停点指向同一目标。ETH 默认取 `d=300 mm`。项目工具尖端按法兰 +Z 200 mm 计算，因此 EIH 取 230 mm。各候选必须通过软限位、工作空间和逆解检查，跟随和前伸避开控制器姿态表示的俯仰 ±90° 附近。测试时需核对现场工具长度与手眼标定。
5. EIH 定位持续新鲜且实测法兰进入 3 mm / 0.5° 悬停范围后，需再覆盖 2 秒连续三维观测。以基座 XY 中原始样本的最大两点距离检查 50 mm 门槛，观测中断或离开悬停会重新计时。两种西瓜模式通过条件后，均使用 `MoveL` 沿从实测悬停点朝瓜框中心计算的法兰 +Z 前伸。根据实测悬停误差对名义 30 mm 行程作小量补偿，使计算的工具尖端终点落在当时的框中心表面。随后直线退回实测悬停位姿，再用 `MoveJ` 回配置复位点。完成后继续跟随，仅使用新一轮观测。现场瓜留在原位时可能再次成为目标。日志记录法兰 +Z、实际规划前伸量和反馈 FK 估算的 TCP 误差。程序尚无接触传感器或剪刀 DO。
6. 已撤掉旧的每段 15 mm / 3° 固定上限和每轴 5° 拒绝阈值，跟随段仍按 Web 线速、角速和倍率计算步长，控制器 SDK 速度仍为 5%×倍率。控制器安全状态、人工停止、关节和工作空间检查、定位/反馈超时及不重叠执行仍然生效。回程复位基于 81 点关节路径预检，前伸和退回用笛卡尔直线路径预检，模型检查不覆盖实体障碍。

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
3. 实机运动验收时关闭只读监控，使用 `ros2 run vservo_ros2 web_console --allow-motion`，应用 10% 倍率，启动西瓜监控，点击「开启 MoveJ 跟随」。观察主相机、XYZ 帧龄、MoveJ/MoveL 段计数、阶段和完成轮数，核对前伸时工具尖端是否到达瓜框中心。用「停止 MoveJ 跟随」中止正在执行的段，用「结束监控」退出本组节点。
4. CLI 的 `visual_servo.launch.py` 可覆盖 `yolo_max_hz` 和 ETH 悬停距离 `yolo_distance_m`。默认 `motion_backend:=auto` 根据目标选桥接模式。同一套标定若要重现旧西瓜跟随，可明确使用 `motion_backend:=servoj`。

## 1 秒版本操作记录和验证

| 操作 | Jetson 结果 |
| --- | --- |
| SSH 核对分支、进程和现场 ROS/Web 日志 | `test_fake_servo_logic`，现场旧监控已结束。[现场原始记录](fake-servo-handoff-field.log) |
| 在域 94 运行 `test_movej_follow.py` | 首次出现 ROS 固定参数声明顺序错误，调整声明顺序后 8 项通过。覆盖窗口内仅一帧、EIH 单向接管、后台计划作废、人工停止、2 秒与 50 mm 窗口、前伸与复位循环。[首次结果](fake-servo-handoff-focused.log) · [修复后结果](fake-servo-handoff-focused-v2.log) |
| `bash scripts/check_watermelon.sh` | 原生 colcon 构建成功，139 项离线回归通过，两个模式都在 CUDA 成功加载，退出码 0。[构建、回归与模型日志](fake-servo-handoff-jetson-check.log) |
| 域 94、端口 8094，用临时工作区标定副本运行两种只读 Web 监控 | 两轮都读到双路视频、叠图、末端关节反馈和图像原时间戳的基座 XYZ。框中心模式 EIH / ETH 基座 XYZ 120 / 116 条，切点模式 109 / 117 条。现场样本的悬停 IK、EIH 直线前伸和复位模型预检通过。MoveJ / MoveL 均为 0，测试服务已结束。[双路只读结果](fake-servo-handoff-live.log) · [Web 与 launch 日志](fake-servo-handoff-live-server.log) |

实体运动、采摘点接触、工具偏置和控制器实际速度仍待现场验收。

## 超限预检与指令报警复位

### 2026-12-10 晚间现场记录

- 19:02 的监控在 EIH 接管后完成两段 MoveJ，耗时约 2.727 秒和 0.315 秒。下一次跟随请求返回 SDK 错误 `154`，StopMotion 后控制器报主/子码 `[1,1]`。18:47、18:51 的归档有同类返回。现场记录里没有 MoveL 或完成一轮的记录。[现场 Web、桥接及 launch 日志](fake-servo-limit-field.log)
- 厂家把 `154` 和 `[1,1]` 列为关节指令点错误。手册另为 PTP 关节指令超限、直线/圆弧发出关节指令超限和实际轴软限位报警列了对应故障码。失败请求的六轴目标没有出现在旧版日志；报警后读到的实际位置、相近观测重建的悬停和前伸点均在读取到的控制器软限位内，且读回的 FK/参考 IK 一致。本次无法确定触发 `154` 的具体约束。[SDK 返回码](https://fairino-doc-en.readthedocs.io/4.0.0/SDKManual/errcode.html) · [控制器主/子故障码](https://fairino-doc-zhs.readthedocs.io/3.9.2/CobotsManual/appendix.html) · [只读现场数据](fake-servo-limit-controller-readonly.log)

### 操作台行为

1. 每轮仍按 1 秒采样。桥接先读取控制器六轴软限位，与模型限位取交集。跟随预检检查完整悬停目标的工作空间和 IK，EIH 同时检查下一步 30 mm 前伸终点，再检查本段路径。发指令前复查控制器软限位、参考 IK、实测起点和当前窗口。拒绝后保持停止，Web 显示「路径预检暂停」及原因，后续窗口可以接收有效新点。已经锁存的控制器报警须处理后才可运动。
2. EIH 用最近三个观测的中值判断是否进入悬停范围，降低单帧抖动导致的微小 MoveJ。2 秒 XY 比较继续使用原始观测；前伸提交前仍校验最新观测和悬停点。页面显示悬停进度和完成轮数。成功循环按 FOLLOW、APPROACH、RETRACT、RETURN_HOME 进行。
3. 控制器已经报警时，Web 会提供「清除指令报警并复位」。点击后只允许指令点类 `[1,1]`、`[1,17]`、`[1,19]`，先检查急停、安全输入、拖动示教、程序/运动停止、关节反馈及复位路径。确认报警消失后移动到配置的复位位姿，到位后停住。后续跟随需要重新点击「开启 MoveJ 跟随」。其它报警仍通过现场控制器处理。手动复位不计入采摘完成轮数。
4. 新日志在指令被控制器拒绝时保留失败阶段、基座 XYZ、起止六轴角和控制器描述位姿。实机测试时可对照 Web 的暂停提示、前伸、退回和复位状态。

Jetson 原生构建、145 项离线回归和两套 CUDA 权重加载通过。假 SDK 专项记录了预检后下个有效点恢复、`154` 报警后人工复位、碰撞报警及急停拒绝复位，以及完成一轮后接受下一轮新观测。实机只读复核检查了软限位、控制器 FK/参考 IK、空闲/安全反馈、双路视频，以及 HTTP 与 ROS 只读模式拒绝清警。实机清警、回程和接触仍待现场验收。[构建与回归](fake-servo-limit-jetson-final.log) · [假 SDK 逐阶段记录](fake-servo-limit-cycle.log) · [实机只读测试](fake-servo-limit-live.log) · [只读 Web 与 launch 日志](fake-servo-limit-live-server.log)

## 动态法兰朝向与框中心触达

- 19:35 的实际监控记录显示跟随段可到达悬停附近，现场 Web 清警和复位也已完成过。五条失败的跟随请求均返回 `154`，日志中的控制器目标俯仰 `Ry` 均为 90°。现场有相同姿态表示下成功的 MoveJ，单凭这些日志无法确定控制器拒绝条件。[现场原始记录](fake-servo-dynamic-z-field.log) · [厂家指令点故障码](https://fairino-doc-en.readthedocs.io/4.0.1/CobotsManual/appendix.html)
- 在 Jetson 用五条失败记录的原始 XYZ 和起点回放。新跟随航点的控制器 `Ry` 约 69.7°–73.3°；逐个航点与前伸终点都通过真实控制器的只读 FK 与参考 IK 对照，回放中的前伸、退回、复位通过模型预检。当前真实控制器软限位参与了预检。回放未发送运动、清警或剪切输出。[五点回放记录](fake-servo-dynamic-z-replay.log)
- 原生假 SDK 专项 16 项通过。框中心和剪切点监控都跑完 FOLLOW、APPROACH、RETRACT、RETURN_HOME，并接受下一轮的新观测。专项模拟悬停比名义值差 1 mm，两种模式都规划 31 mm 前伸，模型 TCP 落在所用 XYZ。首轮专项有一条回归沿用固定朝向的不可达样本，新规划在相同 J1 上限下找到可达姿态；最终回归分别验证了该可达情况及真正受限时暂停、后续合法目标恢复。[首轮专项](fake-servo-dynamic-z-focused.log) · [最终专项及循环日志](fake-servo-dynamic-z-focused-final.log)
- `bash scripts/check_watermelon.sh` 在 Jetson 上构建成功，148 项离线回归及两种模式 CUDA 加载通过。Web JS、55 个 Python 文件语法及差异空白检查通过。实机验收仍需观察工具尖端和瓜面接触，以及实体前伸、退回和复位。[原生构建与回归](fake-servo-dynamic-z-jetson.log)

## 初版实验历史（35f8992）

- 先核对交接、版本、未提交状态、设备和进程，再创建分支。实测基线时只启动两路 RGB-D 相机和检测节点，于本机 ROS 域 92 分别采样；两台相机和检测进程均在测完后退出。
- 在 Jetson 更新节点和 Web，使用域 91 执行源码离线回归、原生构建和两种权重热身，并做 JS/Python 静态检查。假 SDK 验证达到帧门槛才发一次，正在执行时不重叠，间隔不足时不下发，视觉失效和人工停止调用 `StopMotion`，RPC 丢失响应时不会重发。见 [原生回归日志](fake-servo-jetson-check.log)。
- 域 93、端口 8093 使用独立临时工作区和原标定副本，实测通过 HTTP 启停两个只读西瓜监控，读到双路原图和叠图、控制器关节及 TF。两种模式都报告 12 帧门槛和 0 已下发段，并拒绝只读期间运动请求。持续采样时框中心 40 次快照有 36 次进入 FINE/COARSE，切点 40 次有 39 次 HOLD。见 [Web 实测日志](fake-servo-web-check.log) 和 [控制器只读反馈](fake-servo-controller-readonly.log)。
- 首次停止监控时出现检测线程发布与 ROS 关停竞争。修复后两种模式退出时没有再出现该异常。切点监控退出时仍观察到 Humble localizer 执行器的 coroutine 警告，进程正常退出。见 [修复前退出日志](fake-servo-web-native-before-shutdown-fix.log) 和 [复测退出日志](fake-servo-web-native.log)。
- 本轮没有执行实体 MoveJ。控制器对 MoveJ 指令的响应、段内实际速度和实际停机距离待现场验收。当前剪切点有效率明显低于处理率，需优先核对 EIH 切点和深度诊断。
