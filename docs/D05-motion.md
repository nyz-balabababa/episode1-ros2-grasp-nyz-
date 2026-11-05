# D05：模拟命令、Action 与 D03—D04 的连接

> 2026-11-05 入口调整：本页为独立模拟教学路线。主运行链已改为 SDK；以下历史验证范围不变，不代表本次重新验收。

开发日期：2026-11-01。这里记录功能实现和阅读路线，不是日终掌握评分。

## 1. 当前实现范围

本轮先将用户已有 D03/D04 备注及 D05 三个 Action 示例快照上传至个人私人仓库 main，远端提交为 `1cac0d8f87f1630fc0e22cae46d56f284187b9ff`。示例在 learning_examples/d05，保留 Apache-2.0 许可证和来源说明。日终复盘与评分未上传。

随后新增 D05 模拟代码，本轮随功能提交归档。主目录：

`/home/nayra/ros2_ws/src/episode1-ros2-grasp-nyz-`

模拟关节目标由 Action 接收；模拟夹爪开度由 Service 设置。所有命令只作用于内存模拟后端，无真机运动写入。厂商 SDK 阅读与本轮模拟实现分别记录，本文只说明功能运行和源码入口。

## 2. 总体连接

```text
move_joints 客户端
  → move_joints Action
  → motion_server 的 handle_goal / handle_accepted
  → 定时器 execute_step 推进 FakeMotionBackend
  → Feedback / SUCCEEDED、ABORTED、CANCELED

同一个 FakeMotionBackend 的当前位置
  → motion_server 发布 sim_joint_states（20 Hz）
  → D03 episode_state_publisher（data_source=command）
  → raw_joint_states（默认10 Hz）
  → D04 joint_state_mapper
  → joint_states
  → robot_state_publisher + 教学 URDF
  → TF → RViz
```

D03 的原 fake 模式仍独立生成正弦摆动，sdk 模式仍只读取 get_motor_angles；D05 使用显式 command 模式。
因此“D03 节点只有发布者”仍适用于原 fake/sdk 运行方式；新增 command 模式会额外创建订阅者，接收模拟后端状态。它校验名称顺序及有限数值，保留源时间戳；无消息、非法数据或距最近有效接收超过500 ms时跳过发布，不自动回退 fake。

## 3. 固定必读顺序

以下路径相对个人仓库根目录。前三项优先，不需要先通读测试和构建系统。

1. **任务输入输出**：`packages/episode_interfaces/action/MoveJoints.action`。
   - Goal：joint1…joint6 的六个目标角度（rad），speed_rad_s（rad/s）。
   - Result：说明及最终角度；成功/失败/取消由 Action 标准最终状态区分。
   - Feedback：当前位置和最大关节误差。
   - 能回答：目标角度与反馈角度分别表示什么，接受响应为什么不是最终结果？
2. **任务生命周期**：`packages/episode_driver/src/motion_server_sim.cpp`。
   - `main → SimMotionServer`：创建 Action、夹爪 Service、状态发布者和50 ms定时器。
   - `handle_goal`：校验目标和模拟速度，忙碌时拒绝；接受时预留执行名额。
   - `handle_accepted`：保存 active_，调用后端 start；本函数不阻塞等待完成。
   - `execute_step`：每次定时器触发只推进一小步。先检查取消，再执行、反馈、检查到达；后端故障则 abort。
   - `handle_cancel`：只同意当前活动目标的取消。
   - `make_result / release_goal`：构造结果，停止并释放当前目标，允许接收后续目标。
   - `publish_state`：发布同一个后端的六关节状态。
   - 能回答：哪些函数由事件触发，为什么此处没有示例中的 detached thread？
3. **模拟运动怎么发生**：`packages/episode_driver/include/episode_driver/fake_motion_backend.hpp`。
   - `validate_goal → start → step → max_error → stop`。
   - step 按速度×时间推进各关节，避免越过目标；误差不超过0.001 rad才报告到达。
   - 模拟限制：每关节[-pi,pi]、速度(0,1]rad/s；不代表真实 Episode1 限位或速度。
   - 能回答：stop 后位置为什么保持？为什么不能用固定等待秒数宣布完成？
4. **怎样接回前三四天**：`packages/episode_driver/src/state_publisher_sim.cpp` 的 command 分支、`on_command_state` 与 `timer_callback`；然后读 `packages/episode_description/launch/sim_motion.launch.py`。
   - 启动文件复用 D04 sim_display.launch.py，设置 command/radians，不再启动另一份独立摆动源。
   - 能回答：sim_joint_states、raw_joint_states、joint_states 分别属于哪个阶段？
5. **夹爪即时应答**：`packages/episode_interfaces/srv/SetGripper.srv` 与 motion_server 的 `set_gripper`。
   - opening 为[0,1]归一化模拟开度，不是厂商舵机角度。非法值不改变旧状态。
   - Service 成功只表示模拟状态设置成功，不证明抓住物体。
6. **选读客户端**：`packages/episode_driver/scripts/move_joints_sim.py`。
   - 为方便操作写的 Python 工具，把正常和取消合到同一个客户端；本轮无需先补 Python 语法。
   - 发送目标→获取句柄→接收反馈→可选cancel_goal_async→读取最终状态。取消响应不是最终结果。

CMakeLists.txt、package.xml、test目录先选读。官方 Fibonacci 服务端的 `execute` 是线程内循环；本实现的 `execute_step` 是执行器每50 ms调用一次的短回调。两者都实现“推进→反馈→终态”，但触发方式不同。

## 4. 构建与启动

先停止旧 D03/D04 显示或状态发布进程，避免同一话题存在两个数据源。以下均在 WSL 终端运行。

源码已在开发环境构建；以后修改 C++/接口/启动文件时：

```bash
source /opt/ros/humble/setup.bash
cd /home/nayra/ros2_ws
MAKEFLAGS="-j2 -l2" colcon build --executor sequential --packages-up-to episode_description
source install/setup.bash
```

每个新终端先加载环境：

```bash
source /opt/ros/humble/setup.bash
source /home/nayra/ros2_ws/install/setup.bash
```

终端一启动模拟命令和显示链路：

```bash
ros2 launch episode_description sim_motion.launch.py
```

不打开窗口时附加 `rviz:=false`。D05 的 TF 已在无窗口模式验证；用户随后确认正常目标下模型运动并停止。

终端二提交正常目标，观察反馈和 SUCCEEDED：

```bash
ros2 run episode_driver move_joints_sim.py --positions 0.4 -0.2 0.1 0 0 0 --speed 0.3
```

前一个目标结束后，运行取消场景，0.5秒后请求取消，等待 CANCELED：

```bash
ros2 run episode_driver move_joints_sim.py --positions 1 1 1 1 1 1 --speed 0.1 --cancel-after 0.5
```

非法角度场景应 REJECTED：

```bash
ros2 run episode_driver move_joints_sim.py --positions 4 0 0 0 0 0
```

设置模拟夹爪为全闭（1表示全开）：

```bash
ros2 service call /set_gripper episode_interfaces/srv/SetGripper "{opening: 0.0}"
```

观察话题可使用 `ros2 topic echo /raw_joint_states` 或 `/joint_states`。启动时可通过 `fail_after_ticks:=3` 注入模拟故障；这不是设备故障检测，不要用于正常演示。命名空间启动时客户端需传 `--namespace /对应名称`。

## 5. 验证与尚未验收内容

开发证据存放：`E:/nyz/project/robot/results/sprint15/D05/`，验证记录说明实际通过范围及早期测试修正。

运行成功不表示用户已经独立掌握；用户已提供模拟取消/拒绝日志并确认正常目标的模型运动与停止；夹爪Service用户实操跳过，独立修改待做。真实机械臂运动、停止语义、厂商夹爪映射、碰撞检测、抓取成功判断不在本轮实现范围。

后续第一步：复述active_清理与Action结果/状态话题的区别，然后确认真实上位机地址、只读状态接入及模型映射。若文件或原理看不懂，请继续结合具体代码追问。
