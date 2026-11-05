# SDK 接入：实现、阅读顺序与真实运行流程

更新日期：2026-11-05。它是 D03—D07 之后的 SDK 适配阶段，不等于完成了真机验收，也不替代 D06/D07 的学习互动。本次不生成每日总结，不修改用户原来的 `robot.drawio`。修改只在 WSL 主仓库，未创建 Windows 备份。

## 1. 当前实际做到了什么

- 主运行链改为 SDK 专用：motion_server.cpp 不再包含模拟后端、模拟推进或模拟故障注入；默认只读。
- 模拟代码与注释单独迁入 motion_server_sim.cpp / state_publisher_sim.cpp，显式使用 sim_ 启动入口。
- `motion_server` 始终通过厂家 TCP 协议读取关节、发送关节目标、设置舵机夹爪、请求急停；不需要 backend 模式选择。
- SDK 命令以真实 `action/params` JSON 编码，通过 8 字节大端长度头传输；没有在 SDK 后端用数学插值冒充实测位置。
- SDK 网络请求在受限时的后台任务中运行；ROS 默认单线程执行器管理回调与节点成员，定时器收取后台结果。
- 默认配置只读。启用写命令必须配置实际关节限位；夹爪端点未配置时拒绝夹爪设置。
- 2026-11-05 已通过独立只读桥接通实际 Windows 上位机的状态/监控/教学 TF 链；没有发送任何真机写命令。当前现场入口见 Hardware-readonly-2026-11-05.md。

实际运行源码在 WSL：

```text
/home/nayra/ros2_ws/src/episode1-ros2-grasp-nyz-
```

直接使用 VS Code 的 WSL 窗口阅读和修改上面的主源码。按用户要求，Windows 的 `src/sdk-work` 阅读副本和临时改造脚本已移除，后续代码直接在 WSL 修改。Windows 保留学习文档与验证记录。

在 VS Code 按 `Ctrl+P` 输入 `sdk_motion_backend.hpp`，或输入对应的完整 WSL 文件路径。新头文件在 `include/episode_driver`，启动文件在 `episode_description/launch`，不都在 `src` 文件夹。文件树未更新时先点资源管理器“刷新”；必要时执行 `Developer: Reload Window`，通常不需要关闭再重开 VS Code。编辑源码后需要重新构建，阅读文件不需要重新构建。

## 2. 先看这四个文件

以下路径相对上述仓库；每一行看完再读下一行。

| 顺序 | 文件 | 这轮重点 | 读完能回答什么 |
|---|---|---|---|
| 1 | `packages/episode_driver/src/motion_server.cpp` | 构造函数的 SDK 配置与回调注册 → `handle_goal` → `handle_accepted` → `execute_step` → `execute_sdk_step` | 谁接收 ROS 请求，谁决定结束任务？为什么命令确认与实际到达是两个阶段？ |
| 2 | `packages/episode_driver/include/episode_driver/sdk_motion_backend.hpp` | `SdkConfig` → `validate_goal` → `start` → `poll` → `fresh`；然后读 `set_gripper`、`request_stop` | SDK 目标发几次？后台请求结果如何回到 ROS？实际位置从哪里来？ |
| 3 | `packages/episode_driver/include/episode_driver/episode_command_client.hpp` | `angle_mode`、`servo_gripper`、`emergency_stop` | C++ 参数怎样变成厂家要求的 `action/params`？ |
| 4 | `packages/episode_description/launch/sdk_motion.launch.py` | 启动哪些节点、传什么参数、SDK 状态如何进入旧链路 | 谁启动整套系统？为什么此时状态发布节点选择 `command` 而不是再次自己调用 SDK？ |

随后回到第一个文件，补读三条分支：

1. 取消：`handle_cancel → execute_sdk_step → begin_sdk_stop → process_sdk_stop`。
2. 夹爪：`set_sdk_gripper → 后台 set_gripper → execute_sdk_step → reply_sdk_gripper`。
3. 故障恢复：`begin_sdk_stop` 设置本地锁；现场排障后请求 `acknowledge_sdk_recovery` 清本地锁。

拆分时同步调整了函数上方的学习注释；模拟注释随模拟函数迁入独立文件。execute_step 仍直接调用 execute_sdk_step，保留现有 SDK 流程图的主链。

已经学过的两个文件只需补看变动：

- `state_publisher.cpp`：默认 command/radians，订阅 `sdk_joint_states` 并保留来源时间戳；仅支持 SDK 读取/桥接，不再包含 fake 生成。
- `state_monitor.cpp`：默认 `hardware_id=sdk_tcp`；独立 sim_reliability.launch.py 显式传入 software_simulation。健康判定算法沿用 D06。

`episode_transport.hpp` 是共用限时 TCP 收发实现，第一遍先把 `send_command()` 理解为“发一条 JSON，得到一条 JSON”，不用先通读 socket 细节。

## 3. 请求的参数契约先记住

`MoveJoints.action`：

| 字段 | 主 SDK 服务端契约 |
|---|---|
| `positions` | 厂家关节原始顺序，弧度；尚未套用 URDF 方向和零位映射 |
| `speed_rad_s` | 必须为 0；字段仅为独立模拟程序保留接口兼容 |
| `speed_ratio` | 必须显式提供，不能超过配置上限 |

主客户端 move_joints.py 要求显式填写六关节目标和 --speed-ratio，没有默认目标。模拟客户端为 move_joints_sim.py，主 SDK 阅读路线不需要展开它。

例如 SDK 的 `positions[0]=0.2` 表示 SDK 第一个关节坐标为 0.2 rad，不是“在当前位置上增加 0.2”，也不是任意 RViz 关节坐标。`sdk_angle_unit=degrees` 时，下发前转换为约 11.46 度。不能把 URDF 映射后的角度直接当 SDK 原始目标使用。

`angle_mode` 的厂家示例将数字响应转换成等待秒数。本项目默认按 `duration_seconds` 校验该响应，只把它作为请求响应；不会 sleep 这个时间然后直接宣布成功。最终需要命令响应后至少三个新读回样本的目标误差满足配置容差。

`SetGripper.srv`：SDK 的 `success=true` 只表示收到符合配置规则的命令确认。`commanded_opening` 是请求值；没有实际夹爪读回时，`current_opening_valid=false`、`current_opening=NaN`。它不证明夹爪已到位或抓到了物体。

## 4. 真实运动请求链路

```text
客户端（例如 move_joints.py --speed-ratio ...）
  → ROS Action 名称 move_joints
  → MotionServer::handle_goal
      检查目标/速度比例/写开关/读回新鲜度/本地故障锁/忙碌状态
  → 接受后触发 handle_accepted
  → SdkMotionBackend::start
      把 ROS 弧度转为配置的 SDK 单位，只安排一次 angle_mode 请求
  → 后台 EpisodeCommandClient::angle_mode
  → EpisodeTransport::send_command
  → TCP → Windows 上位机 → 厂家控制链路 → 机械臂
```

同一任务还有一条持续观察链：

```text
50ms 定时器 → execute_step → execute_sdk_step
  → SdkMotionBackend::poll
      收取后台结果，并约按 10Hz 安排 get_motor_angles 读取
  → 上位机返回角度 → 校验六个有限数字 → 转弧度 → 更新实测缓存和样本版本
  → 收到运动命令响应后，使用后续新样本计算目标误差
  → active_->publish_feedback(...) → 原 Action 客户端
  → 连续三个新样本达到容差
  → active_->succeed(...) → 客户端收到最终结果
  → release_goal() 清空本地任务
```

`poll()` 不是在 ROS 线程里等待网络；`std::future` 是后台结果的容器，`wait_for(0)` 检查结果是否已经准备好，准备好后才 `get()`。

SDK 主链调用上位机下发目标，再读取实际位置；独立模拟文件才包含内存位置推进。项目没有直接实现厂家控制器内部的电机控制或 CAN 协议。

## 5. 状态显示和健康监控链路

```mermaid
flowchart TD
    ARM[机械臂] --> HOST[厂家 Windows 上位机]
    HOST -->|get_motor_angles 响应| BACK[SdkMotionBackend 实测缓存]
    BACK -->|execute_sdk_step 发布新样本| SDK[sdk_joint_states]
    SDK -->|on_command_state| BRIDGE[episode_state_publisher 缓存]
    BRIDGE -->|timer_callback 保留时间戳转发| RAW[raw_joint_states]
    RAW -->|on_state 检查并记录| MON[episode_state_monitor]
    MON -->|100ms publish_health| HEALTH[state_health]
    RAW -->|on_state 映射并发布| MAP[joint_state_mapper]
    MAP --> JOINT[joint_states]
    JOINT --> RSP[robot_state_publisher 加 URDF]
    RSP --> TF[TF]
    TF --> RVIZ[RViz 显示]
```

这条链即使没有运动任务，也会持续读取和发布状态。运动结果由 Action 返回，不是经过 `joint_states` 或 TF 返回给客户端。

`state_monitor` 不直接知道 TCP 是否断开，只知道有没有新有效关节样本。SDK 读取失败时不发布伪造值，因此：已有过样本后持续失败会变成 STALE；从未成功过则 WAITING。SDK 非法响应在发布前被丢弃，通常表现为后续 STALE，不会自动变成监控节点的 INVALID。INVALID 是监控节点直接收到非法 raw 消息时的判定。

READY 只表示关节数据有效且足够新，不代表写命令已启用、故障锁已清除、运动成功或夹爪抓到了物体。

## 6. 取消、超时和断连如何结束

```text
取消请求 → handle_cancel 允许取消（还没停止）
  → execute_sdk_step 发现 is_canceling()
或：任务超时 / 读回失效 / 写命令响应失败
  → begin_sdk_stop
      锁住后续写任务，安排 emergency_stop(1)
  → 当前写请求完成或达到网络截止时间后再发停止请求
      避免已经结束任务后才把旧目标写出去
  → process_sdk_stop
      停止响应明确成功，并观察停止响应之后的三个新关节样本稳定
      取消任务才返回 CANCELED；执行故障仍返回 ABORTED
      停止失败或无法观察到稳定状态则 ABORTED，说明 physical state UNKNOWN
```

停止观测有独立阈值 `sdk_stop_tolerance_rad`，不会用运动目标容差代替。读回稳定是本项目的软件观测结果，不是安全认证，也不能证明夹爪已经停止。SDK 请求有超时预算，网络停止不具备硬实时保证。

停止后保持本地故障锁。连接恢复只会恢复读取；不会自动重发目标、回零、解急停或继续 D07 演示。现场完成停止、排障和厂家必要复位后，可以通过 `acknowledge_sdk_recovery` 的 `data=true` 确认恢复；该服务只清本地锁，不发送 `emergency_stop(0)`。

## 7. 夹爪的独立流程

```text
客户端请求 set_gripper
  → set_sdk_gripper 检查状态/互斥/端点配置
  → SdkMotionBackend::set_gripper
      opening∈[0,1] → 配置的开闭端点插值 → 整数舵机角度
  → EpisodeCommandClient::servo_gripper → TCP → 上位机
  → execute_sdk_step 收取后台命令响应
  → reply_sdk_gripper 发送 Service 响应
```

SDK Service 采用延迟响应，因此这里 `execute_sdk_step` 会检查夹爪后台请求；独立 motion_server_sim.cpp 的 `set_gripper` 才是直接改模拟对象并立即响应。夹爪不会经过 `handle_goal/handle_accepted`，也没有普通 JointState 中的六关节开度反馈。

## 8. 你原图需要改哪些地方

1. 补上客户端：目标请求指向 `move_joints → handle_goal`；接受后才进入 `handle_accepted`。拒绝分支直接返回客户端。
2. 将取消请求单独画一根线指向 `handle_cancel`。它不是 `handle_goal` 每次运行后都会执行的分支。允许取消后，由定时器检查取消状态并进入停止流程。
3. 删除三个 Service 之间看起来像顺序执行的向下箭头。它们是独立请求入口；模拟连接/卡住回调只是修改模拟开关，不会依次调用彼此。
4. SDK 模式只保留 `set_gripper` 并新增 `acknowledge_sdk_recovery`；`set_simulated_connection`、`set_simulated_stall` 只存在于模拟模式。
5. 在 `motion_server` 下方补 SDK 后端、TCP 上位机和机械臂。SDK 是 C++ 适配对象，不是新增的 ROS 节点；上位机也不是本项目的 ROS Service 服务端。
6. SDK 状态路径使用 `sdk_joint_states`；模拟路径仍用 `sim_joint_states`。主 `episode_state_publisher` 默认只订阅 sdk_joint_states；模拟使用独立 state_publisher_sim，不要画成二者混入同一套状态。
7. 将 `raw_joint_states` 画成一个分叉点，同时连监控节点和映射节点。监控是旁路，不会先批准消息再交给映射节点。
8. 补全映射之后的 `joint_states → robot_state_publisher + URDF → TF → RViz`。
9. 从 `motion_server` 单独画 Action 反馈和最终结果回客户端；健康报告从 `publish_health → state_health` 发出。两者用途不同。
10. `on_state` 和定时器用不同触发箭头表示：收到消息触发 on_state；时间到触发 publish_health。没有消息时定时器也在运行，才能发现过期。

不要把所有流程画成从顶到底必然顺序发生的一条线：注册了多个入口之后，实际由消息、请求和定时器分别触发。

## 9. 运行与真机调试的下一步

接口增加了 `speed_ratio` 和夹爪响应字段，必须停止旧节点后重建相关包，并在每个新终端重新 source 工作空间；不能混用旧接口的 Python 进程。

```bash
cd /home/nayra/ros2_ws
source /opt/ros/humble/setup.bash
MAKEFLAGS="-j2 -l2" colcon build --executor sequential --packages-up-to episode_description
source install/setup.bash
```

独立模拟入口（可跳过）是：

```bash
ros2 launch episode_description sim_reliability.launch.py
```

核实 Windows 上位机已运行、地址可达后，SDK 只读入口如下；把 `<已核实的Windows地址>` 替换成实际数字 IPv4 地址，WSL 的 127.0.0.1 不自动表示 Windows：

```bash
ros2 launch episode_description sdk_motion.launch.py sdk_ip:=<已核实的Windows地址>
```

默认配置文件 `packages/episode_driver/config/sdk_readonly.yaml`，不发送运动/夹爪/急停命令。当前无需启用写命令就可以验证整个状态、监控与显示链。

厂家协议已在 Hardware-readonly-2026-11-05.md 对齐；真实写入仍需以下现场验证：

1. `get_motor_angles` 实际返回单位、顺序、有限数值以及读取频率。
2. 逐关节实际零位/方向/限位和厂家模型。当前仍是教学 URDF、教学映射，不能把 RViz 显示当成已标定的实物姿态。
3. 当前 SDK 版本的 `angle_mode` 响应、速度比例范围、停止响应格式和停止/复位行为；确认上位机在运动时仍能处理读取与停止请求。
4. 在自己的启动 YAML 中配置实际限位和夹爪开闭端点，再启用 `sdk_enable_commands`。默认 `sdk_ack_policy=vendor_fixed_duration`，夹爪严格检查数值 1，停止严格检查 0.05；仍可显式选择 boolean_true 或 success_bool 以适配已核实的其他版本。
5. 从实际读回位置附近做低速小幅单关节测试，然后验证取消、超时、断连及恢复。不能直接运行模拟全零或固定 A/B 目标。
6. 最后验证多关节、夹爪与完整流程。D07 `sim_baseline_demo.py` 仍限定模拟模式，其健康来源检查和固定姿态不作为真机演示入口。

SDK 适配减少后续代码改造，但不能替代这些实际验证；具体硬件行为不同，仍需调整适配层。
