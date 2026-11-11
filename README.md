# episode1-ros2-grasp-nyz-

## 新增入口：连续 VLA 与 Episode1 物理仿真（2026-11-12）

新增独立的 [`episode_vla`](packages/episode_vla/README.md) 包：厂商 Episode1 模型、双相机观测、SmolVLA 微调、可选 OpenPI 服务适配，以及异步动作分块和 30 Hz 连续关节伺服。运行于独立 Python 环境和 `/vla` 命名空间，保留现有 YOLO、标定、SDK 路径及原代码注释。

仿真示范和模型闭环结果分别记录，具体证据见 [VLA 验证记录](packages/episode_vla/VALIDATION.md)。本入口不会连接真机。厂商包缺少的夹爪、驱动力和相机安装参数明确作为仿真假设，不能替代实测标定。


## 当前入口：真实 SDK 笛卡尔视觉引导与手眼采样（2026-11-10）

已接入厂家 get_T/get_pose/get_motor_angles、move_xyz_rotation、二指夹爪/吸盘和停止接口，新增真实末端读回、MoveCartesian Action、大小 ChArUco 板适配、静止位姿配对采样、实测内参 CameraInfo、目标平面与工具补偿，以及开爪/接近/下降/闭合/抬升任务编排。厂家上位机负责实际逆解，真机路径不使用教学 URDF。

默认 `visual_guidance.launch.py` 为真实 SDK 路径，写入关闭；`live_yolo.launch.py guidance:=true` 使用此入口。历史教学链改为显式 `visual_guidance_sim.launch.py`，只用于离线回归。默认加载实际 v2 内参候选，只有相机到基座外参提供明确标记的占位数值；平面、TCP、工作区和夹爪端点等待现场量测，不伪填。

完整文件职责、配置、手眼采样/求解与运行说明见 [真实 SDK 与手眼采样接入](docs/Hardware-integration-2026-11-10.md)。本轮只进行离线构建和接口验证，实机坐标约定、空间误差、实际路径和夹持结果需现场验收。以下按日期保留历史过程记录。


使用 ROS 2 Humble 对接 Episode1 厂家 TCP 接口，提供关节状态、运动 Action、夹爪 Service、健康监控和模型显示。

2026-11-05 起，主入口只使用 SDK。模拟教学实现已独立为带 `_sim` / `sim_` 名称的源码、客户端和启动文件，不再混入主服务端。默认仍只读，不自动发送运动、夹爪、急停复位或旧目标。

2026-11-06 R01 更新：六轴各 1°往返及 J2 小幅运动中的取消/停止已取得真机读回证据；默认仍只读。夹爪端点、实际模型标定及间歇时间回跳仍有待办，详见 [R01 验证记录](docs/R01-validation-2026-11-06.md)。下文按日期保留历史状态，不能将早期“未验收”说明当作最新结论。

## 环境与构建

唯一主维护仓库：`/home/nayra/ros2_ws/src/episode1-ros2-grasp-nyz-`。开发环境为 WSL Ubuntu 22.04、用户 nayra、ROS 2 Humble。只在 WSL 阅读和修改源码，不维护 Windows 阅读副本。第三方来源见 THIRD_PARTY.md。

在 WSL 终端构建：

```bash
source /opt/ros/humble/setup.bash
cd /home/nayra/ros2_ws
MAKEFLAGS="-j2 -l2" colcon build --executor sequential --packages-up-to episode_description --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
```

每个新终端都重新 source 系统与工作空间环境；不能运行旧接口版本的客户端。

## 主入口：SDK 只读联调

核实上位机已经运行、数字 IPv4 地址与端口后，在 WSL 终端执行；将占位符替换为实际地址：

```bash
ros2 launch episode_description sdk_motion.launch.py sdk_ip:=<已核实的数字IPv4地址>
```

默认配置为 `packages/episode_driver/config/sdk_readonly.yaml`。只安排 get_motor_angles 查询；无法读取时保持等待/记录失败，不生成模拟位置。WSL 的 127.0.0.1 不自动代表 Windows 上位机。

启动链：

```text
motion_server / SdkMotionBackend → TCP 上位机 → 关节读回
→ sdk_joint_states → state_publisher 转发 → raw_joint_states
→ 分别进入 state_monitor 与 joint_state_mapper
→ joint_states → robot_state_publisher + URDF → TF → RViz
```

`motion_demo.launch.py`、`reliability_demo.launch.py` 旧名称现为 SDK 启动别名；模拟必须显式使用 sim_ 入口。`display.launch.py` 单独启动时只桥接 SDK 状态并显示，不负责自动启动运动服务端，不再生成 fake 状态。

## 主源码阅读顺序

以下路径相对本仓库：

1. `packages/episode_driver/src/motion_server.cpp`：configure_sdk → handle_goal → handle_accepted；定时器 execute_step → execute_sdk_step。没有 SDK/模拟选择分支。
2. `packages/episode_driver/include/episode_driver/sdk_motion_backend.hpp`：后台读写、future 结果、单位转换与校验。对象创建不代表设备连接成功。
3. `packages/episode_driver/include/episode_driver/episode_command_client.hpp`：厂家 action/params 编码。
4. `packages/episode_description/launch/sdk_motion.launch.py`：启动、配置与状态链。
5. 回到主服务端看 set_sdk_gripper → reply_sdk_gripper，以及 begin_sdk_stop → process_sdk_stop → acknowledge_sdk_recovery。

Action/Service 名称不变：move_joints、set_gripper、acknowledge_sdk_recovery。单次回调返回与任务结束不同；50ms 定时器持续收取后台结果。

## SDK 写入的配置与含义

启用真实写操作前，先在自己的 SDK YAML 中配置并核实：厂家角度单位、六关节原始顺序、六组实际上下限、速度比例上限、夹爪开闭端点、命令确认格式、状态与停止容差。启用 sdk_enable_commands 不能代替这些核实。

主客户端 `move_joints.py` 必须显式提供 `--positions` 六个弧度目标及 `--speed-ratio`，没有默认姿态。位置是厂家源关节坐标，不是映射后的 RViz 坐标；speed_rad_s 在 SDK 目标中始终为 0。先使用 `ros2 run episode_driver move_joints.py --help` 查看参数，不直接照抄教学 A/B/全零路点到真机。

运动完成：命令确认后，连续三个新关节样本的最大目标误差满足容差。夹爪成功：仅表示命令确认；无实测开度时 current_opening_valid=false、current_opening=NaN。

执行异常：锁住新写任务 → 安排停止 → 等待停止结果及新关节样本稳定 → 回复失败或取消。停止无法确认时说明物理状态未知；关节稳定不证明夹爪停止。恢复读取不自动解锁、不重发目标。现场排障和厂家必要复位后，acknowledge_sdk_recovery 只清本地锁，不发送 emergency_stop(0)。

## 状态发布与模型边界

state_publisher 默认 data_source=command、command_state_topic=sdk_joint_states、angle_unit=radians。保留来源时间戳，缓存失效时停止转发。它仍提供独立 data_source=sdk 的只读排查入口，此时必须配置实际 angle_unit、sdk_ip、sdk_port、timeout_ms；不要与主 SDK 后端同时采集。主文件不支持 fake，模拟已在 state_publisher_sim.cpp。

state_monitor 默认 hardware_id=sdk_tcp。READY 只表示状态有效新鲜，不代表运动成功、写开关开启、故障锁清除或设备安全。监控与映射是 raw_joint_states 的两个独立订阅者，不是先由监控批准再显示。

当前仍使用教学 URDF/映射，未标定真实尺寸、方向、零位或控制限位。显示映射只做状态正向转换，不负责控制目标或逆运动学。真实上位机、真机运动、相机、标定和视觉抓取均需后续验收。

## 独立模拟入口（选读）

模拟不是主运行模式，仅供历史 D03—D07 教学回归，不与 SDK 主源码混合：

| 用途 | 独立入口 |
|---|---|
| 模拟运动服务端 | `packages/episode_driver/src/motion_server_sim.cpp` / motion_server_sim |
| 模拟状态源或桥接 | `packages/episode_driver/src/state_publisher_sim.cpp` / state_publisher_sim |
| 模拟显示 | sim_display.launch.py |
| 模拟运动与显示 | sim_motion.launch.py |
| 模拟故障/健康监控 | sim_reliability.launch.py |
| 模拟运动客户端 | move_joints_sim.py，使用 --speed |
| 固定六步模拟演示 | sim_baseline_demo.py |

显式启动模拟示例：`ros2 launch episode_description sim_reliability.launch.py`。旧 baseline_demo.py 入口只提示迁移并退出，不发送任何命令；使用 `ros2 run episode_driver sim_baseline_demo.py` 才运行模拟路点。SDK 和模拟共享 ROS 接口，不要同时放在同一命名空间内运行。

D04—D07 历史说明的代码路径和命令已经同步到独立模拟入口，历史结果仍只属于原验证范围。SDK 当前阅读与真实联调顺序见 docs/SDK-integration.md。

## 开发验证

在 WSL 已 source 的终端执行：

```bash
cd /home/nayra/ros2_ws
colcon test --packages-select episode_driver episode_description --event-handlers console_direct+
colcon test-result --verbose
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=174 python3 src/episode1-ros2-grasp-nyz-/packages/episode_driver/test/sdk_config_smoke.py
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=174 python3 src/episode1-ros2-grasp-nyz-/packages/episode_driver/test/sdk_smoke.py
```

SDK 脚本只连接自己创建的随机本地 TCP 端口，不连接真实上位机。独立模拟回归仍保留在 test 目录。本次拆分记录见 docs/SDK-only-refactor.md；测试脚本存在不等于通过，助手离线验证不等于用户已掌握或真机验收。

## D08：无摄像头时的离线图像输入

新增独立 C++ 包 episode_vision，仅回放本地图片/视频为 ROS Image，不启动机械臂或识别算法。包含人工素材生成工具、离线来源标记与视频结束/循环处理，不发布虚构深度或 CameraInfo。构建需加 `--packages-up-to episode_description episode_vision`。

学习与运行顺序见 [docs/D08-offline-input.md](docs/D08-offline-input.md)。先读 `packages/episode_vision/src/offline_image_publisher.cpp` 的 main、构造函数、open_source、timer_callback，再看启动文件。D08 真实摄像头采集仍待接入，D09 尚未实现。

## 2026-11-05：实际上位机只读链已接通

当前上位机仅绑定 Windows localhost:12345，WSL 为 NAT。新增只读入口 `ros2 launch episode_description sdk_windows_readonly.launch.py`，通过 WSL 回环桥调用 Windows 上位机的 get_motor_angles，再进入现有 SDK/raw/映射/监控/教学 TF 链；不改 Windows 配置、不发送控制命令。实际验证 READY，短时约 5.9Hz，写开关保持 false。

厂家资料已确认关节读回为度、舵机范围 0..110，夹爪/停止分别返回固定时长 1/0.05 秒；默认确认策略已对齐并补离线回归。该阶段未验收真实写接口；后续夹爪单次实测见下节。六轴写入、实际限位/零位、夹爪端点、真实模型和停止效果仍未验收。过程与阅读入口见 [docs/Hardware-readonly-2026-11-05.md](docs/Hardware-readonly-2026-11-05.md)。

## 夹爪单次实测（2026-11-05）

用户确认现场空载安全后，经原 ROS set_gripper Service 单次发送 servo_gripper(85)，上位机返回 1、Service 成功；没有六轴动作命令或自动重试。用户现场确认看到了夹爪动作、没有明显异常；没有位置反馈，不据此认定精确到位。默认配置仍为只读且 probe=-1，开闭端点尚未标定。为避免开放全部写入或伪填标定，新增默认关闭的一次性固定角度测试模式与独立限权桥。详见 [docs/Gripper-probe-2026-11-05.md](docs/Gripper-probe-2026-11-05.md)。

## D08：真实彩色相机输入（2026-11-06）

已新增独立 `live_camera.launch.py`：按名称/USB ID 选择 Astra Pro HD Camera，通过 Windows UVC 采集桥向 WSL C++ 节点提供真实 BGR 帧，发布 `/vision/camera/color/image_raw` 并由 rqt 显示。源码只维护在 WSL；离线图片/视频入口保留，未混入相机分支。关闭显示窗口或前台 launch 会关闭采集。

实测 640×480、bgr8，订阅 300 帧，短时约 9.4Hz；尚未验证深度、内参、手眼标定、YOLO 或视觉控制。默认不录制。启动和学习顺序见 [docs/D08-live-camera.md](docs/D08-live-camera.md)，证据为 results/camera-live/2026-11-06.json。

## D09：本地 YOLO 手机检测

新增独立检测节点，订阅真实或离线 Image，默认使用本地 yolo11s.pt 检测 COCO 手机类别，发布结构化二维框和带框图像。权重位于工作空间 models，依赖使用隔离 .venv-yolo；不生成三维位置或调用机器人控制。使用与源码流程见 [docs/D09-yolo.md](docs/D09-yolo.md)，固定相机标定路线见 [docs/Handeye-eye-to-hand.md](docs/Handeye-eye-to-hand.md)。本轮修改按用户要求仅保留本地，不上传仓库。


2026-11-07 相机稳定性更新：新增最新帧采集、有限断流恢复，以及保留原始时间的 RGB2 跨时钟域转换。现用时间语义与实测边界见 [相机稳定性记录](docs/Camera-stability-2026-11-07.md)。早期原始 Windows 时间戳和帧率记录保留作历史结果。

## 2026-11-09：沿用 YOLO/SDK 主链的视觉引导

新增 C++ visual_guidance：二维框 -> 去畸变/目标平面定位 -> 基座接近位姿 -> URDF/KDL 六维 IK -> 既有 MoveJoints/SDK motion_server -> 本地 TCP 协议模拟执行 -> 读回/FK 验证。live_yolo.launch.py 增加可选 guidance:=true，未复制识别或运动服务端。教学外参有明确来源标记，不冒充手眼实测；此版未启用硬件视觉执行、夹取或 VLA。启动、配置替换与阅读顺序见 [视觉引导说明](docs/Visual-guidance-2026-11-09.md)。
