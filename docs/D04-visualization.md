# D04：模型显示、关节映射与 TF 学习说明

> 2026-11-05 入口调整：本页为独立模拟教学路线。主运行链已改为 SDK；以下历史验证范围不变，不代表本次重新验收。

更新日期：2026-10-29。当前是教学模型版本；厂商模型接入和真实关节映射尚未验收。

## 1. 第四天要完成什么

把第三天的六个关节位置接入模型显示链路，理解关节名称、顺序、方向和零位如何影响模型姿态。它只读取和显示状态，不发送机械臂运动命令，也不是物理仿真器。

已检查 /home/nayra/ros2_ws 的源码和文档目录，没有找到 URDF、xacro 或 student_ros.zip。当前模型使用自建圆柱/方块几何，是六关节教学机械臂，不是 Episode1 的真实尺寸、外形或限位。

## 2. 启动后应看到什么

RViz 中应出现灰色底座、蓝色臂段、橙色腕部组成的教学机械臂；它随模拟角度轻微摆动，并可以显示各部件的坐标轴。位置变化来自 JointState，不是 RViz 自己计算运动任务。

数据链：

```text
D03 状态发布节点
    ↓ raw_joint_states：joint1…joint6，位置单位 rad
joint_state_mapper：名称/顺序/方向/零位映射
    ↓ joint_states：demo_joint1…demo_joint6，位置单位 rad
robot_state_publisher + URDF
    ↓ /tf 和 /tf_static
RViz：模型与坐标系显示
```

开发验证已经确认这条链能产生与独立前向运动学计算一致的 TF。RViz 进程也已成功启动；本环境自动截图返回全黑，不能据此确认最终显示画面，需要用户在自己的窗口做视觉验收。

## 3. 运行步骤

先在原来的第三天终端按 Ctrl+C 停止旧发布节点，避免与这次 launch 中自动启动的节点重复发布。

在 WSL 终端执行：

```bash
source /opt/ros/humble/setup.bash
source /home/nayra/ros2_ws/install/setup.bash
ros2 launch episode_description sim_display.launch.py
```

这一次命令会启动模拟状态发布、关节映射、robot_state_publisher 和 RViz。默认 data_source=fake，不连接上位机。不需要自己再启动一份 D03 发布者。

想先只检查话题和 TF：

```bash
ros2 launch episode_description sim_display.launch.py rviz:=false
```

另开终端并加载相同环境后，可分别查看：

```bash
ros2 topic echo /raw_joint_states
ros2 topic echo /joint_states
ros2 run tf2_ros tf2_echo demo_base_link demo_tool_link
```

预期：原始名称是 joint1…joint6，映射后是 demo_joint1…demo_joint6。默认方向为 +1、偏移为 0，因此相同关节的弧度值保持一致。映射保留原时间戳。

## 4. 必须掌握的五件事

1. URDF 中 link 描述部件，joint 描述部件之间的连接、旋转轴和约束。
2. JointState 的关节名必须与 URDF 对应；不能仅凭数组第几个值就假设是某个关节。
3. 方向与零位映射公式：q_urdf(rad) = direction × q_source(rad) + zero_offset_rad。这里只接受方向 +1/-1，偏移单位为 rad。
4. robot_state_publisher 用 URDF 和关节状态求部件间的坐标变换；RViz 使用模型与 TF 来显示姿态。
5. 看见教学模型运动，只证明软件显示链路成立，不证明真实机械臂映射、几何参数或标定准确。

## 5. 固定阅读顺序

文件都位于个人仓库 /home/nayra/ros2_ws/src/episode1-ros2-grasp-nyz-。

1. packages/episode_description/urdf/demo_six_dof.urdf：先看 demo_base_link、demo_link1 和 demo_joint1，理解 parent、child、origin、axis；再看后续串联关系。
2. packages/episode_description/config/demo_joint_mapping.yaml：读 source_joint_names、target_joint_names、directions、zero_offsets_rad，每个下标是一行映射。
3. packages/episode_driver/src/joint_state_mapper.cpp：main → 构造函数注册订阅/发布 → on_state 接收、调用映射并发布。
4. packages/episode_driver/include/episode_driver/joint_mapping.hpp：apply 按名字找输入，再应用符号与偏移。
5. packages/episode_description/launch/sim_display.launch.py：理解启动了哪些节点、如何将 D03 的话题重映射为 raw_joint_states，以及模型文件和配置如何交给各节点。
6. RViz 配置和 test 目录选读，不需要先掌握图形或测试框架内部。

第三天的 state_publisher_sim.cpp 和用户写的备注均未重写。第四天新增独立映射节点，让读取代码与模型适配分开。

## 6. 自己动手验收

先确认模型显示与话题流，再完成一个小修改，例如只把第一个方向改成 -1.0，重启后比较原始与映射关节值，并观察模型变化；练习后恢复配置。不要把教学参数带入真实机械臂校准。

YAML、URDF 或 C++ 源码改变后先重新构建：

```bash
source /opt/ros/humble/setup.bash
cd /home/nayra/ros2_ws
MAKEFLAGS="-j2 -l2" colcon build --executor sequential --packages-up-to episode_description
source install/setup.bash
```

用户需要保留：启动命令、话题或 TF 输出、RViz 画面，以及一次小修改前后的结果。完成这些后，才进行 D04 的互动验收；不会因为代码已实现就提前评分。

## 7. 以后如何替换真实模型

取得厂商模型及其依赖后，准备自己的映射 YAML，仍使用以下参数接口：

```text
ros2 launch episode_description sim_display.launch.py urdf_file:=绝对URDF路径 joint_mapping_file:=绝对映射YAML路径
```

模型必须是已展开的 URDF。当前没有使用 xacro 展开；若厂商只有 xacro，先按其依赖生成 URDF。模型引用 package:// 网格资源时，还需让对应描述包在 ROS 环境中可找到。

启动前会检查目标关节名是否存在于模型且为旋转关节。真实来源仍要核对 SDK 数组顺序、角度单位、符号和零位；有额外活动关节时需要补充相应状态。本阶段不假定已具备 MoveIt、碰撞规避或执行控制器。

## 8. 开发验证

已构建 episode_driver 与 episode_description；5 个原有转换测试、6 个新增映射测试和 4 个模型契约测试通过。两种离线集成情景（默认映射，以及打乱顺序+反向+偏移）均验证关节消息和完整 TF，并与独立前向运动学计算比较通过。

详细日志位于 E:/nyz/project/robot/results/sprint15/D04/。这些是助手完成的开发验证；用户显示与掌握验收、真实厂商模型与实物一致性均仍待完成。
