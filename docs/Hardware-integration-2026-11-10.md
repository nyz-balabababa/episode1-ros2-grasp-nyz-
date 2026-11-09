# 真实 SDK、手眼配对采样与视觉抓取接入

本轮新增代码直接使用厂家 TCP 接口，不以教学 URDF 计算真机逆解。默认视觉入口已切换到真实 SDK 路径；历史教学链独立保留在 `visual_guidance_sim.launch.py`，不会被真实入口启动。未打开相机或连接设备进行本轮测试。

## 数据与执行链

```text
真实相机 → capture → 管道 → bridge → TCP → live_camera_publisher
 → YOLO → detections → visual_guidance_hardware
 → 实测 K/D + 相机到基座外参 + 实测目标平面
 → TCP 目标位姿 → T_sdk_tcp 工具补偿
 → MoveCartesian Action → sdk_robot_node → windows_sdk_bridge
 → Windows 127.0.0.1:12345 上位机 move_xyz_rotation
 → get_T 新样本读回 → 到位/取消/停止确认
```

真实控制只运行 `sdk_robot_node` 这一套写入所有者。不要同时启动旧 `motion_server`、R01 探测脚本或其他上位机运动客户端。现有 MoveJoints 主链及其注释保留，仍可单独使用。

## 文件职责

- `episode_sdk.py`：厂家长度头 TCP、get_T/get_pose/get_motor_angles、笛卡尔运动、停止、舵机和吸盘接口。请求有统一截止时间；写入不重试。
- `windows_sdk_bridge.py`：持久 Windows Python 转发进程，只接受已列出的 SDK 请求；默认只读。错误返回错误，不生成关节或末端状态。
- `sdk_robot_node.py`：单执行器调度、后台网络读写、MoveCartesian Action、set_gripper Service、三新样本到位检查、取消/停止与本地故障锁。get_pose 与 get_T 在静止启动时比较，单位和旋转约定仍需现场确认。
- `hardware_geometry.py`：真实内参文件、外参文件、平面与工具数据契约；像素去畸变、射线和平面求交。
- `visual_guidance_hardware.py`：检测选择和稳定性、冻结目标、接近服务、抓取阶段编排。抓取顺序为开爪、接近、下降、闭合、抬升；完成表示动作序列被确认，不伪造抓取成功传感器。
- `camera_info_publisher.py`：按原图源时间和尺寸发布实际 K/D 对应的 CameraInfo，原图不改像素；候选状态另发 calibration_status。
- `handeye_collector.py` / `handeye_pairing.py`：用户手动摆姿态，采集小板角点并匹配 get_T；使用图像前后读回和静止窗口检查，主机时间配对不等于曝光硬同步。
- `handeye_dataset.py`：从采样目录导出训练/验证配对集，或调用既有 eye_to_hand 求解。
- `geometry_tools.py`：记录真实 TCP 接触点并拟合目标表面平面，不发送运动。
- `prepare_visual_geometry.py`：支持装配真实内外参文件引用；不自动把系统几何标为已验证。

## 哪些数据已真实、哪些需要现场补齐

`intrinsics_astra_640x480.json` 使用用户 2026-11-07 v2 的真实 28/12 张样本求解数值，保留候选状态 `physical_validated=false`。没有用教学焦距替换它。

`eye_to_hand_pending.json` 是唯一提供数值占位的空间标定结果，明确标注 synthetic，禁止用它触发物理运动。完成手眼实测后替换文件引用，不改定位算法。

以下不是算法能推断的参数，当前为 null/未确认，不能声称“只剩换一个矩阵就能抓取”：

1. SDK get_T 的单位、基座和末端定义、get_pose 欧拉角约定；在静止状态核对实际返回值后设置 `pose_convention_verified`。
2. `T_sdk_tcp`：SDK 反馈末端到实际夹持 TCP 的变换。确认两者重合才可填写单位矩阵。
3. `target_plane_base`：目标接触表面的基座系平面，手机表面不自动等于桌面；工作高度改变需要更新。
4. 工作区、接近和抬升距离、实际工具姿态、舵机开闭端点。SDK YAML 和视觉 JSON 的工作区分别约束 SDK 末端与实际 TCP，按工具偏置配置。
5. 内参、手眼及整体定位的独立实测误差验证。通过数值残差不自动设置 physical_validated。

这些数据都有实际加载、计算和执行代码，不使用编造值作为设备测量。未填写时节点给出具体原因，读回和视觉输入仍可独立联调。

## 1. 相机与 YOLO

各终端 source ROS Humble 和工作空间 install/setup.bash。

```bash
ros2 launch episode_vision live_yolo.launch.py guidance:=true
```

默认 `enable_commands=false`，只读 SDK，不自动运动。相机端口参数为 bridge_port（12348），SDK 为 sdk_bridge_port（12349），互不共用。若相机/YOLO 已运行：

```bash
ros2 launch episode_vision visual_guidance.launch.py
```

`robot_view` 仅为旧组合命令兼容参数；真实链不显示教学机器人冒充实物。实际末端在 `/vision/robot/tool_state`，目标在 `/vision/guidance/target_pose`。

## 2. 小板与真实手眼采样

小板配置为 `charuco_handeye_10mm.json`，必须使用对应图案且实际量测格子边长。大板与小板共享算法；相机内参不要求由同一块板标定。

先在自有配置副本中核实 SDK 位姿约定，再启动只读采样。下面的 measured_square_m 必须填写实测值，0.010 仅在实际测量等于 10mm 时使用。

```bash
ros2 launch episode_vision handeye_capture.launch.py \
  sdk_config:=/absolute/path/sdk_verified.yaml \
  measured_square_m:=0.010 output_dir:=/absolute/path/handeye_data
ros2 service call /vision/handeye/save_training_sample std_srvs/srv/Trigger '{}'
ros2 service call /vision/handeye/save_validation_sample std_srvs/srv/Trigger '{}'
```

手动改变末端姿态，等待静止；小板刚性安装、保持可见。每次保存一张 raw.png、observation.json、pair.json。需要图像时间两侧的 get_T 查询区间在 100ms 预算内，以及至少 200ms 的稳定历史；网络太慢、运动中或重复图像会拒绝保存。SDK 返回无硬件时间戳，不能声称毫秒级曝光同步。

```bash
ros2 run episode_vision handeye_dataset.py --dataset /absolute/path/handeye_data \
  --output /absolute/path/handeye_candidate.json --solve
```

仍由 calibration_tools.eye_to_hand 调用 calibrateRobotWorldHandEye，使用 A_i Y = X B_i，输出 X=T_base_camera、Y=T_tool_board。至少 12 训练、5 独立验证样本，还需非平行旋转与实际空间精度检查。拆板不改变相机到基座外参；更换工具后需重核 TCP。

## 3. 测量平面和工具

先测量并填写 `T_sdk_tcp`，手动让 TCP 接触目标平面上分散的点，保持静止。每个点只执行读回：

```bash
ros2 run episode_vision geometry_tools.py capture-point --sdk-unit mm \
  --geometry /absolute/path/geometry.json --output /absolute/path/p1.json
# 手动移动到其他接触点，保存 p2、p3 等；本工具不移动机器人。
ros2 run episode_vision geometry_tools.py fit-plane \
  --points /absolute/path/p1.json /absolute/path/p2.json /absolute/path/p3.json \
  --output /absolute/path/object_plane.json
```

拟合结果和实测工具姿态、工作区写入自有 geometry JSON。独立验证完成后再标记对应验证状态。

## 4. 装配配置与执行

```bash
ros2 run episode_vision prepare_visual_geometry.py \
  --template /absolute/path/measured_geometry_template.json \
  --intrinsics /absolute/path/intrinsics.json --extrinsics /absolute/path/handeye.json \
  --output /absolute/path/geometry.json
```

本工具保持系统 geometry_verified=false，完成整体复核后在自有配置中确认。保持 SDK 基座/末端名称一致，勿通过改 frame_id 掩盖真实坐标差异。

```bash
ros2 launch episode_vision visual_guidance.launch.py \
  sdk_config:=/absolute/path/sdk_verified.yaml geometry_file:=/absolute/path/geometry.json \
  intrinsics_file:=/absolute/path/intrinsics.json enable_commands:=true
ros2 service call /vision/guidance/move_to_target std_srvs/srv/Trigger '{}'
# 已完成接近验证后，才调用完整开爪/接近/下降/闭合/抬升序列：
ros2 service call /vision/guidance/grasp std_srvs/srv/Trigger '{}'
ros2 service call /vision/guidance/cancel std_srvs/srv/Trigger '{}'
```

服务成功仅表示提交，终态查看 `/vision/guidance/status` 和 `/vision/robot/status`。执行中检测框不改变冻结目标。取消或不确定写结果触发停止、停止确认之后的三次新末端与六关节稳定检查并保留故障锁；不自动重发、回零、解急停或继续剩余阶段。

本轮接入的是有边界的点到点笛卡尔任务。厂商完成 IK 和运动控制；本项目不声称已实现全臂碰撞规划。工作区、单步位移和工具姿态限制不等同于碰撞检测。正常使用需在实际工装范围验证路径。

## 验证与证据

测试只连接测试进程创建的随机回环端口；不调用设备 localhost:12345，不启动真实相机。覆盖协议分片、mm/m、欧拉角往返、禁止重试、读写权限、真实节点的 Action 到位/取消/故障锁、检测到接近和夹爪序列，以及小板 PnP 和静止时间配对。

最终构建通过；视觉 CTest 13/13 组通过，包含 42 个测试项；控制包 14 个测试项通过，均无失败、错误或跳过。记录见 `results/hardware-integration/verification-2026-11-10.json`。所有硬件现场状态仍待用户联调，不能把本轮离线通过记成实机抓取验收。

厂商协议依据：https://enpeicv.com/forum.php?mod=viewthread&tid=1217 ，5.4.3、5.4.7、5.4.9—5.4.11。原始 C++ SDK 示例位于本项目 Windows 材料目录；本轮未复制其会自动运动的 main。
