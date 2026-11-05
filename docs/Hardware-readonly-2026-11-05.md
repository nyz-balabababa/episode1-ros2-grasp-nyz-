# 2026-11-05：实际上位机只读联调与厂家协议修正

本轮只在 WSL 主仓库修改代码和保存记录，没有修改 Windows 文件、上位机设置或防火墙。实际只发送 get_motor_angles；没有发送运动、夹爪、急停、回零、自由模式或复位命令。本页不是日终总结或理解评分。

## 1. 已经验证到哪里

Windows 上位机进程为 Episode1.new.exe，端口只绑定在 Windows 127.0.0.1:12345。WSL 当前采用 NAT，WSL 回环和已观察到的 Windows 网关都拒绝该端口连接。问题不是更换 localhost 字符串就能解决。

新增独立只读桥，不把跨系统细节塞进运动服务端：

```text
WSL MotionServer / SdkMotionBackend
→ WSL 127.0.0.1:12346 只读桥
→ 调用已安装 Windows Python（脚本内容留在 WSL，以 -c 执行）
→ Windows 127.0.0.1:12345 上位机
→ 厂家返回关节数组
→ 原 SDK 度转弧度、缓存与发布流程
→ sdk_joint_states → raw_joint_states → 监控与映射 → joint_states → 教学 TF
```

桥接只接受精确的 {"action":"get_motor_angles"} 请求；内部 Windows 查询的动作也写死为 get_motor_angles，其他请求不会转发。它只监听 WSL 回环，没有把 API 暴露到局域网。上游失败返回 null，不返回缓存关节或全零。桥退出时，同一 launch 的状态链一并结束。

真实验证参数：Windows Python 为 /mnt/d/anconda3/python.exe，上位机端口 12345，WSL 桥端口 12346。三次直接只读桥查询分别约 0.1900、0.1305、0.1437 秒；没有将请求的 10Hz 当作实际保证。

之后在隔离 ROS domain 和命名空间内订阅状态、健康、TF，并查询节点参数，得到：

- 8 个不同 SDK 时间戳样本，raw/mapped 各 11 条消息，7 条教学模型 TF 消息。
- 健康状态 READY，来源 sdk_tcp；确认 sdk_enable_commands=false，单位配置 degrees，SDK 输出 radians。
- 短时观测读取发布频率约 5.928 Hz，不代表长期性能或设备极限。
- 一次最新读回（度）约为 [180, 90, 83, 29.99, 110, 29.91]；J1 转换为 pi rad。静止附近的微小数值变化不被当作运动或停止验收。

完整结果在 results/hardware-readonly/2026-11-05.json。联调进程在检查完成后已停止，未保留后台轮询。第一次检查脚本误订阅命名空间内 tf，随后改为 robot_state_publisher 实际使用的全局 /tf 后通过；没有为此修改业务 TF 发布代码。

## 2. 厂家资料确认与代码修改

依据：[Episode1 资料中心](https://enpeicv.com/forum.php?mod=viewthread&tid=1217)，核对日期 2026-11-05。以下是文档事实与本轮适配，不把文档结论写成当前硬件已实测：

| 项目 | 文档依据 | 当前处理 |
|---|---|---|
| 角度读回 | 5.4.9：六个度数，可为 None/null | degrees 配置已用于真实只读，仍由后端转弧度 |
| 关节范围 | 2.1.2：J1..J6 上限分别 340、180、163、335、220、335 度，下限均 0 | 新 readonly 配置保存弧度参考值；未声明为当前装配的已校准可执行限位 |
| DH 与 SDK 坐标 | 2.1.3 说明起始位置不同，上位机负责换算 | 不把 DH theta 范围误填 SDK 关节范围，也不改教学显示映射冒充标定 |
| 运动响应 | 5.4.2：0 无需转动，负值无解，正值预计秒数 | 保留 duration_seconds；成功仍需确认后的新读回达标 |
| 停止响应 | 5.4.1：固定 0.05 秒 | 新 vendor_fixed_duration 严格检查 0.05；不 sleep 后直接宣布停止 |
| 舵机夹爪 | 5.4.7：整数 0..110，固定返回 1 秒，增大角度抓紧 | 端点范围收紧至 0..110，严格检查 1；端点保留 -1，未实测不启用 |

SDK 仍保留 boolean_true/success_bool 策略，供确实采用不同协议格式的版本显式选择；默认改成厂家固定时长。新策略不接受 bool、字符串或其他时长。运动、夹爪和停止主调用链未重写，修改的是协议确认与已知范围。

## 3. 本轮主要文件与阅读顺序

以下相对 /home/nayra/ros2_ws/src/episode1-ros2-grasp-nyz-：

1. packages/episode_driver/include/episode_driver/sdk_motion_backend.hpp：先看 check_ack，再看 set_gripper 与 poll 中调用停止确认的位置。理解“按命令类型检查响应”即可；保留原学习注释。
2. packages/episode_driver/config/sdk_episode1_readonly.yaml：实际只读配置、厂家参考限位、单位、通信时间预算与未标定端点。这个文件不是实机写入许可。
3. packages/episode_description/launch/sdk_windows_readonly.launch.py：新增只读桥与原 SDK launch 的组合入口；桥退出时结束同一启动链。
4. packages/episode_driver/scripts/windows_readonly_bridge.py：网络适配辅助工具，理解“允许一个只读动作、实际查询 Windows 回环、原样返回”即可，暂时不用逐行学 Python。
5. packages/episode_driver/src/motion_server.cpp：仅默认确认策略及配置注释调整，handle_goal/handle_accepted/execute_sdk_step 的业务关系保持。

sdk_motion.launch.py 的监控节点改为读取同一 SDK YAML，state_timeout_s 不再硬编码覆盖，便于只读桥的时间预算一致。sdk_readonly.yaml、episode_command_client.hpp 和 episode_state_client.hpp 的单位/响应注释已同步。

## 4. 以后怎样启动当前只读链

在 WSL 终端：

```bash
source /opt/ros/humble/setup.bash
cd /home/nayra/ros2_ws
MAKEFLAGS="-j2 -l2" colcon build --executor sequential --packages-up-to episode_description
source install/setup.bash
ros2 launch episode_description sdk_windows_readonly.launch.py
```

默认不打开 RViz；需要看教学显示可加 rviz:=true。上位机保持现有运行状态，不为测试重启厂家服务。更换机器时传 windows_python:=实际的WSL路径；Windows 上游仍是 localhost:12345，WSL 12346 只是独立桥接端口。

若将来上位机已能从 WSL 直接访问，使用原 sdk_motion.launch.py 和已核实的数字 IPv4/端口，不需要只读桥。这个桥不支持真实写操作，不能通过打开 YAML 写开关把它当运动通道。

## 5. 验证与尚未完成的现场工作

- 编译通过；原组件/模型检查零失败。
- SDK 隔离模拟 TCP 回归通过，新增验证固定时长、错误数值/布尔拒绝、夹爪 111 度端点写出前拒绝。
- windows_bridge_smoke.py 使用随机本地假服务验证只读允许列表、原样响应和 null；不使用真实设备端口。
- 真实只读链路结果见第 1 节与 JSON；日志在 WSL /tmp/episode-actual-readonly-ros.log。
- motion_server、SDK 后端、状态桥、监控和教学 TF 已接到实际上位机返回数据。不能由此证明当前上位机的所有内部模式、真实轴方向/零位、模型尺寸、末端姿态或碰撞范围都正确。
- 运动与停止的实际响应、物理停止行为、当前设备限位/零位、夹爪装配端点仍需现场分步核验。厂家文档数值不是本轮真实写命令的测量结果。
- D08 离线图像功能没有因本轮改动而连接相机；相机、视觉和真实抓取仍在后续阶段。
