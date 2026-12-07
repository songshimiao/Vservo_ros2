# 西瓜瓜藤剪切点伺服

> 现场反馈修订（2026-12-02）：新增“无合格3D点也显示模型框/二维cut/响应峰”的诊断；跟随改为基座中值+低通滤波，视觉平稳单独判定；用户确认TCP沿法兰+Z 200mm、盲走100mm、名义速度100mm/s，现增加Web请求的单次采摘空跑，**不触发DO**。最新实现、状态机与复测步骤见 [视觉诊断与采摘空跑](视觉诊断与采摘空跑.md)。下文“三帧5mm跟随门槛/未实现盲走”属于初版记录，以新文档为准。


更新：2026-12-02。
本功能增加独立的 XYZ 目标模式，
- 沿用现有 Web 监控、调速、暂停/恢复、双相机主导权及丢失复位。
- 默认目标仍是 ID42；原控制配置未修改，
- 当前源码 `fine_distance_m` 为 0.25，不能按旧文档中的 0.20/0.30 覆盖。

## 采用的模型与推理

本工程只从 Watermelon 取两份已训练权重，
不导入其 Python 项目、RealSense 采集、预览程序、运行依赖或 TensorRT 引擎：

| 安装后文件 | 原权重 | SHA256 |
| --- | --- | --- |
| `share/vservo_ros2/models/watermelon/fruit.pt` | `Watermelon/models/weights/closeup_fruit_box.pt` | `aab0f918d67761452f69daec6ecd264b871d3afe1df178b6268e2fa3691329f4` |
| `share/vservo_ros2/models/watermelon/joint.pt` | `Watermelon/models/robust_joint_results/20261116/head_only/candidate.pt` | `336e24c9aa3b08ca121708ee77418dc9c9a8530b99d447c740f9593361e6ae14` |

`watermelon_model.py` 实现与局部权重对应的 JointNet 网络结构。
YOLO26n 输出单个瓜框；以 RGB 加瓜框掩码为四通道局部输入，
JointNet 输出根部、可剪区域热图和各自可见性。
根部/可剪区域及原始对齐深度共同产生当前切点 XYZ。
代码不下载、训练或更改权重，加载前核对固定哈希，局部网络严格校验 state_dict。

采用 PyTorch FP32，`yolo_device:=auto` 优先 CUDA，否则 CPU；
也可 CLI 指定 `cpu` 或 `cuda:0`。两个相机节点各有模型实例，互不共享可变推理缓冲。
需要当前 ROS Python 能导入兼容的 PyTorch、Ultralytics、OpenCV；
权重来源使用 Ultralytics 8.4.36，是否能在现场 8.4.24 环境正确反序列化必须实测。
没有把 Python 3.12/aarch64 RealSense 扩展复制进 Python 3.10 ROS 环境。

此模式按 Vservo 自己的持续跟随需求实现：
- 未启用 Watermelon 的 GUI 回车停稳事务、
- HOG 方向重搜索、历史 Pose 模型、短时锁点实验或 TensorRT。
- 因而不承诺与 Watermelon 桌面入口逐帧结果相同，
原模型在 D435 录制上的通过率也不能用于 Gemini。

## Gemini RGB-D 与坐标

- 西瓜模式为 Gemini 305 / `CV27864000EE` 和 Gemini 335 / `CP08863000Z7` 增加深度流；
  ID42、ChArUco、独立标定默认仍为彩色流。
- 保持已标定彩色尺寸/帧率。深度选择相同帧率的 Y16 profile，
  使用本机已安装 SDK 的 `AlignFilter` 投影到彩色像素网格；
  不缩放深度图，不增加补洞或平滑滤镜。
  若没有兼容 profile 或对齐失败，拒绝产生点目标。
- SDK `get_depth_scale()` 单位为毫米/原始单位，转换为 ROS `32FC1` 米。
  彩色与深度来自同一 frameset，硬件时间差不超过 30 ms，两路帧号必须递增。
- 图像 header 仍采用该工程的主机接收时刻约定，在 SDK 对齐前计时以扣除处理耗时；
  它不是已验证的曝光时刻。USB 延迟及双相机曝光未做现场同步验收。
  EIH 高速运动误差需要实测，不能据此宣称硬件同步。
- ROS `/<role>/depth_aligned` 与 `image_raw` 使用完全相同的 header；
  检测按 header 精确配对，单槽最新待推理帧避免排队。
  推理前后都检查 0.3 s 时效，不放宽旧视觉有效期。
- 使用每台相机已验证的 K/D，OpenCV Brown/rational 去畸变反投影；
  原始整数切点像素必须有真实深度，局部支持/极差、瓜体深度范围与根部一致性均需通过。i
  瓜体深度只用于候选筛选，不替代切点深度。无深度时不发布估计点。
- 先发布相机系 PointStamped，再使用原图 header 时刻的 TF 转入 base。
  EIH 依赖动态 `base→flange→eih_optical_frame`，
  ETH 依赖静态 `base→eth_optical_frame`。未替换或重新求解手眼标定。

SDK 接口依据现场安装的 `pyorbbecsdk.pyi` 与官方[对齐示例](https://github.com/orbbec/pyorbbecsdk/blob/v2-main/examples/beginner/03_color_and_depth_aligned.py)核对，
深度单位依据官方[功能说明](https://github.com/orbbec/pyorbbecsdk/blob/v2-main/docs/guide/V2_FEATURES.md)。这属于接口核对，当前尚未运行真实双相机采集。

## XYZ 如何生成法兰姿态与悬停点

模型没有输出可验证的 6D 姿态。
每路只发布 `target_point`，不发布伪造的相机系 `target_pose`。
定位器内部借用已有目标 PoseStamped 话题传递点：
- base 位置是真实测量，单位旋转仅为消息载体，**不是模型测得的方向**。
- Web 隐去该目标的四元数含义，不画瓜藤“测量坐标轴”。

首次稳定切点进入伺服时，设当前法兰中心为 f、切点为 p：

1. 将 `(p−f)/|p−f|` 定义为法兰 +Z 的基座系方向；不足 50 mm 时拒绝定义方向。
2. 将当前法兰 +X 投影到垂直于新 +Z 的平面并归一化，+Y 由叉积确定；退化时使用当前 +Y 作参考。这样保持当前绕轴姿态的连续性。
3. 在这次监控生命周期锁定该基座系旋转。期望法兰中心为 `p−d·Z`，默认 d=0.30 m。因此期望法兰的 +Z 从法兰中心指向切点，两路接管、短时遮挡、复位后重捕获不会重新选择方向或绕轴角。
4. 新目标通过既有工作空间检查后才锁存；位置变化在 3 mm 内保持上次期望点，不把小抖动逐帧累计。实际误差小于 3 mm、角误差小于 0.5° 时状态为 `HOVER`，仍通过原桥接持续发送受限保持指令。

方向由控制几何定义，不能解释成瓜茎轴、剪刀朝向或已验证剪切姿态。本次仅实现切点前方伺服/悬停，不驱动刀具剪切。重新布置接近方向或换瓜时，结束/重载监控以清空方向与空间锁。CLI 可用 `yolo_distance_m:=0.30`，合法范围 0.10–0.60 m；Web 使用默认 0.30 m。该距离独立于原 ArUco `fine_distance_m`，本轮没有改动原参数。

## 主导权、关联与失效

- 每路变换到 base 后，三次不同帧的实测点两两距离须不超过 5 mm。稳定性在基座系判断，允许 EIH 的相机坐标随机械臂运动改变。
- 每张图必须恰有一个检测到的西瓜；多瓜时拒绝选点，避免按两个相机各自“最大瓜”错误接管。请让两台都观察同一个瓜。
- 第一次选中目标后保留 60 mm 基座空间连续性锁。后续观测（包括另一台）必须在当前锁定目标附近，否则拒绝定位/接管；双路丢失、复位和时间流逝不自动解除此锁，重载监控才能有意换目标。
- 空间锁会随连续有效主相机的点更新，不能证明物理瓜藤身份；邻近且外观相似的两段茎仍需要实机核验。60 mm 是关联上限，不是剪切精度或允许的路径误差。
- 继续使用原 `first_seen`：当前主相机稳定有效则保持；它失效时已稳定有效的另一台接管，恢复相机不抢占。默认双路偏差供观察，XYZ 模式没有模型姿态差。
- 只有二维区域、无真实深度、稳定性不足、过期或歧义都不产生有效伺服点。原控制器短时保持；两路无有效目标达到原 0.5 s 条件后，仍按原流程减速、后台检查路径、完整复位，然后等待/恢复跟随。
- 有效原始三维点仅因图像时刻 TF 尚未可用时，继续输出 `WAITING_TF`，暂停目标运动且不误触发双路丢失复位。
- 人工停止、故障、50 ms 控制 watchdog、0.5 s 定位心跳、SDK 互斥、关节速度/加速度、工作空间与旧计划作废均由原代码处理，未改动机器人桥。

## Jetson 上检查与 Web 测试

先在 Jetson 原生终端执行无硬件检查（不启动相机、Web 或机器人）：

```bash
cd /home/jetson/fairino_ws/Vservo_ros2
bash scripts/check_watermelon.sh
```

该脚本构建包、在独立 ROS 域 91 运行全部离线回归，再加载/预热两份权重。若缺 PyTorch/Ultralytics 或 CUDA 不可用，先处理当前 ROS Python 环境；不要把系统 NumPy/OpenCV/ROS 依赖盲目升级。也可在已 source 的环境只运行 `python3 -m vservo_ros2.yolo_check --load`。脚本未由本轮助手在 Jetson 上执行。

检查通过后，使用原 Web 启动方式。本次 Web 新增 ROS 订阅，**需要结束旧监控并重启 Web**，再刷新页面；仅刷新页面不会给旧 Web 进程增加订阅。重启 Web 后倍率仍按原规则回到初值，先核对并应用速度。

1. 如需先只看识别，按原启动命令增加 `--read-only`，核对两路内参与手眼文件。
2. 在“双画面伺服监控”选择“西瓜瓜藤剪切点（XYZ）”。选择只是草稿，按“启动或重载监控”后生效。仍使用原应用速度、停止伺服、恢复持续伺服和结束监控按钮。
3. 重载会先有序停止 Web 自有旧节点，再执行无硬件模型加载检查，最多 120 s。失败时页面显示错误且不会启动新监控；检查期间旧运动已经停止。非只读 Web 的新监控仍按原规则自动请求持续伺服，等待点期间也可能按原规则复位。
4. 双画面按原图时间戳显示瓜框、根部与当前实测切点；黄色表示候选，绿色表示该帧在该路定位中有效；丢失/过期回退原图。状态区显示每路检测原因、相机 XYZ、推理耗时、基座目标和法兰目标。确认时效门槛内能持续产点。
5. 先逐台可见测试首次获取，再两台同时可见、分别遮挡当前主相机、恢复非主相机、双路同时遮挡。预期分别为稳定跟随、接管、不抢占、延时复位/等待/恢复。再检查深度孔洞、多瓜、空间不一致及人工停止，不能拿这些情况的旧点继续运动。
6. 核对法兰接近方向、300 mm 距离、悬停抖动与路径间隙；模型在 Gemini 上的绝对切点误差、深度对齐边缘误差、双路吞吐和 GPU 负载都尚未验收。首轮宜用已熟悉的小倍率并观察完整状态。

“备用命令”增加西瓜模式的完整只读入口；原 ID42 入口保留。需要有意换瓜或改变接近方向时用监控重载；人工停止/恢复保留当前目标锁和方向。

## 测试记录与排查

2026-12-02 后续验证更新：用户提供的 [Jetson检查日志](vservo-watermelon-check.log) 显示构建成功、完整离线回归 **106 passed（45.40 s）**，两份权重已成功加载并在 **cuda:0** 预热；环境为 PyTorch `2.5.0a0+872d972e41.nv24.08`、Ultralytics `8.4.24`。原生构建、离线回归及单实例模型加载已有通过证据。真实Gemini采集、双路持续推理负载、绝对切点精度与实体运动仍待验收；可以按上节先只读真实相机，再低速运动测试。以下为助手实现时的历史验证范围。

本轮仅在 x86_64 GVFS 挂载端执行：12 项纯 NumPy 几何/深度测试通过、Python AST 解析通过、`node --check` 通过、Git diff 空白检查通过；复制后的两份权重与原文件逐字节相同。当前环境无 ROS/OpenCV/PyTorch；SSH 连接被执行环境拒绝建立 socket，本机测试依赖下载也因网络/DNS 失败。没有远端构建、真实模型推理、Gemini 采集、完整 ROS 测试或实体运动的通过记录。

新增测试在 `test_watermelon_point.py`（几何/深度纯算法）、`test_yolo_rgbd.py`（候选深度、SDK 替身、显示帧匹配）、`test_ros_watermelon.py`（合成 TF、两种先见顺序、双向接管、丢失、错误目标、WAITING_TF），Web 回归扩展在 `test_web_console.py`；后面三类需 Jetson 原生运行。原有完整测试仍由 `scripts/test_offline.sh` 统一执行。

运行日志沿用 `data/web/servo.log` 与 Web 操作记录。排查时保留两路 `detector_status`、`cut_detail`、`target_visibility`，以及 `/localization/diagnostics`、`/servo/status`、`/robot/servo_state`。`cut_detail` 中的 point 单位米，`stamp_ns` 是对应图像时间；不是桌面 Watermelon 的毫米制 `target_ready` 文件协议。
