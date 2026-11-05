# D06：模拟卡住、断连、任务超时和恢复

> 2026-11-05 入口调整：本页为独立模拟教学路线。主运行链已改为 SDK；以下历史验证范围不变，不代表本次重新验收。

更新日期：2026-11-03。用户明确选择继续模拟，本阶段不启动上位机、不连接真实SDK、不发真实运动命令。以下为已实现代码的学习和运行路线，不是日终评分。

## 1. 今天要看到什么

本轮将D05“能执行任务”扩展为“任务走不下去时能结束，状态异常时能看出来”。

| 场景 | 任务结果 | 状态监控 | 关键区别 |
|---|---|---|---|
| 正常运动 | 达到条件后SUCCEEDED | READY | 有新鲜状态且任务完成 |
| 模拟卡住 | 达到任务总时限后ABORTED | 仍可为READY | 位置不变，但模拟器仍在产生新状态 |
| 模拟断连 | 正在执行的任务ABORTED，新目标拒绝 | 超过状态时限后STALE | 节点进程还活着，但已没有新状态 |
| 恢复连接 | 不重跑旧目标；可以提交新目标 | READY | 恢复数据不等于恢复旧任务 |

READY只表示所观察的话题有新鲜有效数据，不表示设备安全、任务成功或真实硬件在线。断连服务只是软件注入：禁止模拟样本输出并让活动任务失败，不改变真实网络。

## 2. 总体结构

```text
sim_reliability.launch.py
  → 启动参数 goal_timeout_s、state_timeout_s
  → 复用D05 sim_motion.launch.py及D04显示链
  → motion_server：任务超时、模拟卡住/断连开关
      → sim_joint_states
  → D03状态节点command模式
      → raw_joint_states
      ├→ D04 mapper → joint_states → TF → RViz
      └→ 新增state_monitor → state_health
```

state_health类型为diagnostic_msgs/msg/DiagnosticArray，其中status[0].message为WAITING、READY、STALE或INVALID。故障恢复看最后一次报告，不以日志是否持续刷屏判断状态；节点仅在状态变化时打印转换日志。

## 3. 先看三处代码

主根目录：`/home/nayra/ros2_ws/src/episode1-ros2-grasp-nyz-`。

### D06-1：一个参数怎样变成节点中的限制？

状态：已实现阅读路线，用户待学习。

先读 `packages/episode_description/launch/sim_reliability.launch.py`，再对照 `launch/sim_motion.launch.py`（同一描述包）。

主链：命令行goal_timeout_s:=2.0 → D06声明参数 → IncludeLaunchDescription传入D05启动文件 → Node参数 → SimMotionServer构造函数declare_parameter读取。

输入是启动参数；输出是节点内的配置值。原D05启动文件新增goal_timeout_s的声明和透传，默认30秒；D06启动文件默认10秒。修改这些只读参数需重启，参数声明不负责执行任务。

需要能解释：为什么只在启动文件声明参数还不够，必须传到节点；为什么整数2和浮点2.0不能随意混用给已有double参数。

### D06-2：同一个任务怎样因超时或断连结束？

状态：已实现阅读路线，用户待学习。

只看 `packages/episode_driver/src/motion_server_sim.cpp` 的D06新增部分，不必重读全部文件：

1. 构造函数：goal_timeout_s参数，以及set_simulated_connection、set_simulated_stall两个SetBool服务注册。
2. handle_accepted：记录goal_started_，并清除新目标的断连记录。
3. execute_step：先处理取消；正常分支先检查断连与累计执行时间，再step、反馈和检查到达。
4. 异常进入原有catch：stop→abort(result)→release_goal。反馈与状态输出仍是不同通路。
5. set_simulated_stall：只控制是否调用step，状态仍按当前模拟位置持续生成新样本。
6. set_simulated_connection：断开时停止模拟运动、记录活动目标曾断连，publish_state停止发样本；重连不自动恢复旧目标。即使重连快于50ms定时器，也保留断连记录，避免旧任务静默继续。

关键路径：目标接受 → 保存起点时间 → 定时检查经过时间 → 超时throw → catch中ABORTED。当前超时依赖执行器有机会调度；它不是能够强制中断任意阻塞SDK的独立看门狗。

需要能解释：任务总超时不是某次定时器周期；恢复连接为什么不等于旧目标继续运动。

### D06-3：节点还在，为什么状态会显示STALE？

状态：已实现阅读路线，用户待学习。

读 `packages/episode_driver/src/state_monitor.cpp`：构造→on_state→publish_health。

1. 构造：订阅raw_joint_states，创建state_health发布者和100ms定时器，读取state_timeout_s。
2. on_state：检查六关节名称唯一且非空、位置有限；新时间戳的合法样本更新last_received_；相同时间戳的缓存重复转发不算新样本；倒退时间戳报INVALID。
3. publish_health：用steady_clock计算距离最近新样本的时长，生成报告：未收到合法状态WAITING；非法数据INVALID；超过阈值STALE；其余READY。
4. 新合法样本到来，可恢复READY。数据过期用本地单调时间，消息是否重复根据源时间戳判断；本演示假设同一来源时钟不倒退，重置ROS时钟时需重新审视策略或重启监控。

需要能解释：D03会在500ms缓存有效期内转发样本，为什么监控不能每收到一份重复缓存就重新计时；停止更新和发布全零是不同的行为。

## 4. 实操：从三个场景入手

先停止旧D05 launch，避免重复数据源。所有命令都在WSL终端运行，新终端均先：

```bash
cd /home/nayra/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

代码已经由助手构建；以后改源码/启动文件再重新构建：

```bash
MAKEFLAGS="-j2 -l2" colcon build --executor sequential --packages-up-to episode_description
source install/setup.bash
```

**终端一：启动D06模拟系统。** 实验用较短的2秒任务时限：

```bash
ros2 launch episode_description sim_reliability.launch.py goal_timeout_s:=2.0
```

不打开窗口可以附加rviz:=false。默认state_timeout_s=0.75秒。

**终端二：先正常运动。**

```bash
ros2 run episode_driver move_joints_sim.py --positions 0.4 -0.2 0.1 0 0 0 --speed 0.5
```

预期SUCCEEDED。终端三查看一次状态：

```bash
ros2 topic echo /state_health --once
```

预期status里的message为READY。

**场景二：让模拟运动卡住，观察超时。** 在终端三：

```bash
ros2 service call /set_simulated_stall std_srvs/srv/SetBool "{data: true}"
```

终端二再次提交目标，例如六个1、速度0.1：

```bash
ros2 run episode_driver move_joints_sim.py --positions 1 1 1 1 1 1 --speed 0.1
```

预期位置保持、误差不消失，约到配置总时限后返回ABORTED，message包含motion task timeout。state_health仍可READY，因为新样本还在来。然后在终端三恢复：

```bash
ros2 service call /set_simulated_stall std_srvs/srv/SetBool "{data: false}"
```

**场景三：在空闲时模拟断连并恢复。** 终端三：

```bash
ros2 service call /set_simulated_connection std_srvs/srv/SetBool "{data: false}"
```

等待约一秒，再运行`ros2 topic echo /state_health --once`，预期STALE。此时终端二提交新目标应REJECTED。模拟器进程依然存在；RViz保留旧姿态并不证明数据仍新鲜。

```bash
ros2 service call /set_simulated_connection std_srvs/srv/SetBool "{data: true}"
```

恢复后再看一次state_health，应READY；再次提交场景一目标可成功。不要期望旧目标自动重跑。运行中断连也有自动测试覆盖：活动目标因disconnected返回ABORTED；手工实验先用空闲场景，避免操作速度与2秒任务时限互相干扰。

## 5. 学习完成标准与边界

能独立解释两种故障为什么分别导致“READY但任务超时”和“STALE”；能追踪一个参数从launch进入节点；能定位超时检查、断连记录与数据新鲜度更新；能独立修改一次goal_timeout_s或state_timeout_s并预测结果。完成运行反馈后再做一次一问互动，明确收尾后才生成日终总结。

开发日志在 `E:/nyz/project/robot/results/sprint15/D06/`。目前助手已经验证构建、新场景和D05回归；用户D06实操、理解和RViz画面尚未验收。模拟SetBool故障注入不是真实网络或SDK测试，健康状态不是完整设备安全状态，任务取消不等于真机已停止。

暂缓真实SDK接入、视觉训练、复杂规划和底层库实现。Python客户端、监控测试和诊断消息生成代码选读，先学上述三处核心入口。某个函数不懂时结合输入与触发事件追问即可。
