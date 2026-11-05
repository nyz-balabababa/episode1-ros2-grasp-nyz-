# 2026-11-05：夹爪单次 85° 实测

本次用户明确确认夹爪上电、空载、夹口及连杆周围安全，授权单次设置舵机 85°。收到的六个关节角度不包含夹爪角度，没有把第五关节读数当成夹爪开度。

## 实际执行结果

2026-11-05 20:01:26（北京时间）启动，沿现有 set_gripper Service、SdkMotionBackend、EpisodeCommandClient 和厂家 TCP 接口发送一次 servo_gripper(85)。不是直接在工具中绕过 ROS 发命令。

- SDK 上位机返回数值 1，符合厂家资料中的夹爪固定时长响应；ROS Service success=true。
- 限权桥记录的写尝试数为 1，没有自动重试，没有发送六轴目标、急停、回零或复位。
- 一次前后读回六关节度数相同，约 [180,90,83,29.99,109.99,29.91]；这与没有六轴运动命令一致，不扩大解释为所有物理扰动测量。
- current_opening_valid=false，current_opening 未知；没有虚构夹爪实测位置。
- 用户现场确认：“看到了动作，没有明显异常”。这次已验证单次命令可使夹爪动作；没有实测反馈，不据此认定精确到达 85°、夹持力或抓取成功。
- 测试节点与桥已退出，临时配置仅保留在日志目录；普通只读配置仍关闭写操作。

机器结果见 results/gripper-probe/probe-4775bdf263.json；日志目录保存在 JSON 的 logs 字段。

## 为什么增加一次性测试模式

当前实际开闭端点未标定，不能为了测试把虚构的两个角度写进标定配置，也不能开启整个机械臂的写开关。因此增加默认禁用的 sdk_gripper_probe_angle_deg=-1：

- 正常模式继续按 sdk_enable_commands 和实际开闭端点判断。
- probe 模式只能在 sdk_enable_commands=false 时启用，六轴目标仍在 validate_goal 中被拒绝。
- 只接受 opening=1 作为固定目标的一次触发，不表示已标定全开。测试角度独立配置，不填入 open/closed 端点。
- 次数在安排请求前就消耗，响应丢失或异常也不会自动重发；finish 和恢复服务不重新授予次数。
- 独立桥再次限制为“关节读取＋一个明确角度的一次 servo_gripper”，拒绝六轴、停止/复位、其他角度和重复请求。主只读桥没有放宽。

本次只在临时配置中启用 85；sdk_readonly.yaml 和 sdk_episode1_readonly.yaml 都显式保持 probe=-1。

## 关键代码与阅读

主仓库为 /home/nayra/ros2_ws/src/episode1-ros2-grasp-nyz-，以下为相对位置：

1. packages/episode_driver/include/episode_driver/sdk_motion_backend.hpp：SdkConfig 的 probe 字段、构造校验、set_gripper。普通映射分支与固定单次测试分支分开；原后台请求与确认检查共用。
2. packages/episode_driver/src/motion_server.cpp：configure_sdk 声明启动参数和测试提示；set_sdk_gripper → execute_sdk_step → reply_sdk_gripper 的主流程不变。
3. packages/episode_driver/scripts/gripper_probe_once.py：测试工具，先读状态与核对写入关闭，再只调用一次原 Service，保存响应并关闭全部测试进程。先理解流程，不必逐行学习 Python。
4. packages/episode_driver/scripts/windows_gripper_probe_bridge.py：传输限权层，固定角度、单次预算，不开放主只读桥。
5. packages/episode_driver/test/gripper_probe_bridge_smoke.py 与 sdk_smoke.py：随机本地对端验证，分别检查桥与 ROS 后端拒绝重复/其他写入。

原常规夹爪流程仍然是：请求开度 → 校验状态 → 后端安排命令 → 定时器收取结果 → Service 回复。测试模式没有增加夹爪传感器，也没有完成全开/全闭标定。

## 检查范围

编译和既有 SDK 回归通过，新增检查包括：probe 与普通写入不能同时启用、非法角度拒绝、只接受一次 opening=1、固定发 85、六轴目标拒绝、网络桥拒绝其他写动作与重复请求。完整测试脚本也先在随机本地假上位机上运行，确认只收到一次 servo_gripper(85)，之后才执行上述实体请求。

本工具需要显式 --angle-deg、--confirm-empty-clear 和证据目录。不要将本页当成重复动作授权；下次动作需要再次核对现场与目标。默认启动 SDK 仍是只读，不会自动运行该测试工具。
