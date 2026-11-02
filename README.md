# episode1-ros2-grasp-nyz-

项目目标：使用 ROS 2 Humble 将 Episode1 上位机接口与机器人状态、后续视觉抓取流程连接起来。

当前实现到冲刺 D05 模拟命令版本：只读状态桥接、关节映射、教学 URDF/TF/RViz，以及模拟运动 Action 和夹爪 Service。模拟命令的关节状态已接通 D03—D04。真实机械臂运动、厂商模型与实物映射、视觉及抓取尚未验收。

## 环境与源码位置

- 当前验证环境：WSL Ubuntu 22.04 / ROS 2 Humble。
- 仓库：`/home/nayra/ros2_ws/src/episode1-ros2-grasp-nyz-`。
- 个人包：`packages/episode_driver`；不修改官方 examples。
- 代码与第三方来源见 `THIRD_PARTY.md`。运行记录与用户面试评价分开保存，评价不自动上传。

## 构建

在 WSL 终端：

```bash
source /opt/ros/humble/setup.bash
cd /home/nayra/ros2_ws
MAKEFLAGS="-j2 -l2" colcon build --executor sequential --packages-select episode_driver --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

源码修改后需要重新构建。新终端运行前加载系统和工作空间环境。

## 第一阶段：模拟模式，不连接上位机

终端 1：

```bash
source /opt/ros/humble/setup.bash
source /home/nayra/ros2_ws/install/setup.bash
ros2 run episode_driver state_publisher
```

终端 2：

```bash
source /opt/ros/humble/setup.bash
source /home/nayra/ros2_ws/install/setup.bash
ros2 topic echo /joint_states
```

预期：日志明确标注 `source=fake`；消息有六个不重复的名称和六个有限位置值，值持续变化，位置单位为 rad，速度/力矩为空。这是模拟数据，不代表读取真机。

调整发布频率需停止并重启节点：

```bash
ros2 run episode_driver state_publisher --ros-args -p publish_rate_hz:=2.0
```

参数仅在启动时读取并声明为只读；不声称支持动态修改。配置样例位于 `packages/episode_driver/config/state_publisher.yaml`，可通过 `--ros-args --params-file 文件路径` 使用。

## 第二阶段：SDK 只读模式

只有用户确认当前上位机地址、服务已运行和允许只读查询后，才手动启用 `data_source:=sdk`，并传入核实的 `sdk_ip`、`sdk_port`。WSL 内的 127.0.0.1 不自动等于 Windows 上位机地址。

参数：
- `data_source`：fake（默认）、sdk，或 D05 的 command 模拟命令状态源；不自动互相回退。
- `publish_rate_hz`：请求的回调频率，范围 (0, 100]。
- `angle_unit`：原始数据的单位，degrees（默认）或 radians，必须与实际 SDK 一致。输出始终为 radians。
- `joint_names`：六个非空且不重复的名称，按 SDK 数组原始下标对应。
- `sdk_ip`、`sdk_port`、`timeout_ms`：SDK 连接配置，超时按一次请求计算。

本节点唯一设备命令为 `get_motor_angles`，没有运动、夹爪或急停接口。无效数据、断连和超时会跳过当前样本并记录日志，不发布假零值或重发旧值。

## 当前边界

- joint1…joint6 是 SDK 侧占位名称；D04 映射节点支持名称、顺序、方向和零位转换。真实 URDF、映射及实物姿态一致性仍待厂商资料与现场验收。
- 原始状态发布节点只做校验和声明的单位转换；D04 的独立映射节点按配置调整方向和零位，不裁剪数值。
- header.stamp 是节点成功接收数据后的 ROS 时间，不是设备采样时间；未填未知 frame_id。
- SDK 读取在定时回调中同步执行，可能阻塞到请求截止时间。因此真实模式的实际发布频率受 SDK 延迟影响，不能把设置的 10 Hz 当成实测保证。后续加入任务接口时再分离读线程/回调组。
- SDK 模式停止发布可供订阅方观察，但本阶段尚未提供独立诊断话题与自动重连退避策略。
- 当前真实上位机读取与关节映射仍待现场验收。

## 阅读顺序

1. `src/state_publisher.cpp` 的 main：初始化、创建节点、spin。
2. 同文件构造函数：启动参数、数据来源、publisher、timer。
3. 同文件 timer_callback：read_angles → positions_from_raw → 填消息 → publish。
4. `include/episode_driver/state_conversion.hpp`：校验、度转弧度、关节名检查。
5. `include/episode_driver/episode_state_client.hpp`：已有只读封装，先看 get_motor_angles 和 six_numbers，socket 内部选读。
6. `test/` 是开发验证工具，不要求先读测试框架才能理解主功能。

以上包内路径均相对 `packages/episode_driver`。

## 验证

```bash
cd /home/nayra/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select episode_driver --event-handlers console_direct+
colcon test-result --test-result-base build/episode_driver --verbose
python3 src/episode1-ros2-grasp-nyz-/packages/episode_driver/test/offline_smoke.py
```

离线烟测使用本机临时端口和独立 ROS 命名空间，运行后关闭它创建的节点，不连接真实上位机。实际结果另记验证报告，不把测试脚本存在视为已经通过。

## D04：模型与关节映射显示

详细阅读路线、预期效果、厂商模型替换方式见 docs/D04-visualization.md。
先停止旧的 D03 发布者，再在已 source 环境的终端运行：

```bash
ros2 launch episode_description display.launch.py
```

默认是 fake 数据和自建六关节教学模型，不是校准后的真实 Episode1。
原始话题为 raw_joint_states，映射输出为 joint_states，robot_state_publisher 再生成 TF。
只启动状态/TF（不打开窗口）可附加 rviz:=false。新包不发送设备运动指令。

本轮已通过构建、11 个 C++ 单元用例、4 个模型契约用例及两种完整 TF 集成情景。
RViz 进程可以启动，但自动截图为黑色，无法代替用户显示验收；真实模型与现场映射也尚待核实。


## D05：模拟命令与状态显示

完整运行说明和阅读路线见 [docs/D05-motion.md](docs/D05-motion.md)。先停止旧的显示/状态节点：

```bash
source /opt/ros/humble/setup.bash
source /home/nayra/ros2_ws/install/setup.bash
ros2 launch episode_description motion_demo.launch.py
```

另一终端加载相同环境后：

```bash
ros2 run episode_driver move_joints.py --positions 0.4 -0.2 0.1 0 0 0 --speed 0.3
```

命令和状态均来自内存模拟器，不写入真实 SDK。command 模式要求 radians，增加 sim_joint_states 订阅并保留来源时间戳，超过500 ms没有有效新样本则停止转发。
正常、非法目标、取消、忙碌拒绝、后端故障、夹爪及状态到TF链已有离线验证。用户随后提供模拟取消与拒绝日志，确认新目标下RViz模型运动后停止；正常SUCCEEDED行未回贴，夹爪用户实操跳过。真实模型和硬件尚未验收。
