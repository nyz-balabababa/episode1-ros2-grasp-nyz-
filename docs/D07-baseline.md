# D07：模拟基础版演示与D06联合学习安排

> 2026-11-05 入口调整：本页为独立模拟教学路线。主运行链已改为 SDK；以下历史验证范围不变，不代表本次重新验收。

日期：2026-11-03。用户要求直接准备D07代码，暂停本轮口述交互，不生成D06日终总结；D06、D07在用户下次准备好时联合验收。不设置定时任务、不预填掌握情况或评分。

## 1. D07交付范围

D07收敛D03—D06已有能力，提供一个有限、可重复的模拟演示入口和JSON结果报告。新增的是上层顺序调用工具，复用已有Action、夹爪Service、状态发布、映射、TF和健康监控，没有复制一套运动服务端。

版本标识：sim-baseline-0.1，本地开发快照，不表示已建立Git发布标签或真机MVP。D06和D07本轮实现尚未上传。

固定演示顺序：

```text
检查Action/Service是否可用，等到新鲜的模拟READY报告
→ 设置模拟夹爪全开
→ 关节目标A：[0.3,-0.2,0.1,0,0,0]，速度0.5 rad/s
→ 设置模拟夹爪全闭
→ 关节目标B：[0,0.25,-0.1,0,0,0]，速度0.5 rad/s
→ 设置模拟夹爪全开
→ 关节目标全零
→ 保存每步输入、结果、耗时和反馈次数
```

这些是模拟关节路点与开度调用，不代表识别、抓住或搬运了物体。教学模型没有夹爪开合显示；回到数值零位也不是执行厂商回零标定。

## 2. 新代码入口

主目录：`/home/nayra/ros2_ws/src/episode1-ros2-grasp-nyz-`。

- `packages/episode_driver/scripts/sim_baseline_demo.py`：上层演示工具，Python实现。构造创建一个Action客户端、一个夹爪Service客户端和健康订阅；preflight/require_ready检查运行条件；move等待目标结果；set_opening等待Service响应；main按顺序执行六步。
- `packages/episode_driver/CMakeLists.txt`：新增安装sim_baseline_demo.py，可直接ros2 run。
- `packages/episode_driver/test/baseline_smoke.py`：仅开发验证工具，用户暂时选读。

任一步失败停止后续步骤。客户端持有活动目标时会尝试只取消自己提交的目标，并等待最终结果；拿不到最终结果则报告未知状态，不宣称后端已经停止。目标接受响应超时时也明确说明该命令可能已被接受，不自动重发。没有独立取消所有目标或自动恢复所有故障的行为。

报告文件在发送任何命令前以排他方式创建；已存在的文件直接拒绝，不覆盖旧证据。报告包含版本、run_id、命名空间、simulation_only、总结果及各步骤结果。耗时只是本次演示记录，不是硬件性能指标。

## 3. 明天的学习顺序

先补D06，不要求现在开始读Python或操作设备。

1. D06运行正常、卡住超时、断连/恢复三个场景，分别说出任务结果和state_health状态。
2. 回到motion_server_sim.cpp，只看goal_started_、超时检查、模拟故障开关、connection_lost_during_goal_与release_goal。
3. 看state_monitor.cpp的on_state、publish_health，解释seen_、last_received_、重复时间戳与age。
4. 再运行D07完整演示，先读最终报告，再看sim_baseline_demo.py中的operations列表：上层如何等待一步成功再调用下一步。
5. 两天联合一次一问：任务状态与数据状态、事件触发与定时器、恢复和重跑的区别、上层顺序调用；必要时一项参数修改。只有用户明确要求收尾后才生成对应学习总结。

Python工具先理解输入输出和调用顺序即可；C++回调、智能指针、时间与状态仍是当前学习主线。

## 4. 从新终端复现

先停止旧的D05/D06 launch，避免重复状态源。每个新WSL终端都先：

```bash
cd /home/nayra/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

代码已经由助手构建。以后改源码、脚本或启动文件需要重新构建并source install：

```bash
MAKEFLAGS="-j2 -l2" colcon build --executor sequential --packages-up-to episode_description
source install/setup.bash
```

终端一启动系统，保留默认10秒任务时限即可：

```bash
ros2 launch episode_description sim_reliability.launch.py
```

终端二运行固定演示：

```bash
ros2 run episode_driver sim_baseline_demo.py
```

预期输出PREFLIGHT READY，然后六个PASS步骤，最后打印REPORT绝对路径。报告默认保存在当前目录results下，文件名包含UTC时间和随机ID，每次不同。读取输出给出的文件即可。

使用--report绝对路径可指定报告位置；已有同名文件会在发命令前拒绝。--namespace与启动命名空间配套，--timeout为客户端每次等待上限，不替代motion_server的任务总时限。

若D06演示曾保留卡住或断连开关，请在运行D07前明确恢复相应开关，或重启模拟launch。D07不会为了跑通演示而悄悄重置故障。状态READY也不保证卡住开关已经关闭，卡住时仍会在运动阶段因任务超时失败。

## 5. 开发验证与未完成项

助手验证包括：六步正常流程与报告；报告同名拒绝；运动超时后不再执行后续步骤；客户端等待超时后的目标取消与终态记录；缺失新鲜状态时不执行流程；恢复后新流程可完成。记录在 `E:/nyz/project/robot/results/sprint15/D07/`。

用户D06/D07运行、独立修改、联合口述和新RViz画面均待验收。本轮不启动真实上位机、无真实SDK写入。真实模型、限位/零位、停止和到位判据、相机、标定、视觉定位、碰撞约束与真实抓取保留后续待办。历史SDK只读封装继续保留，但本轮未验收实物读取。

后续问题清单：当前健康监控是数据新鲜度而非硬件安全诊断；任务超时依赖执行器调度；演示工具不会替代真正视觉任务管理；真实动作后端仍需单独适配。下次学习以这些边界为依据，不把模拟结果扩大成真机成果。
