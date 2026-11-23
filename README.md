# Episode1：基于 SmolVLA 的双目标连续抓取仿真

> **代码入口：[`vla-episode1-simulation` 展示分支](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/tree/vla-episode1-simulation)。** 本页直接介绍当前双目标仿真项目；`main` 的代码仍保留早期 SDK 阶段，运行与源码阅读请使用展示分支。下方代码、文档和证据链接均指向展示分支。

基于 ROS 2 Humble、MuJoCo 和 SmolVLA，构建 Episode1 机械臂的语言条件连续抓取流程。系统接收固定相机、腕部相机图像及实际关节状态，根据红块或蓝块指令预测动作块，通过 C++ 执行端完成异步推理、反馈动作衔接与断流恢复，执行指定物块的抓取和抬升。

**当前展示分支：[`vla-episode1-simulation`](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/tree/vla-episode1-simulation)。** 本页对应 2026-11-20 选定的双目标仿真研究原型。SDK、YOLO 和标定模块作为前期硬件接入工作保留；当前 VLA 推理和执行不依赖 YOLO、几何纠偏或专家自动接管。

## 演示与验证入口

当前演示在同一初始摆放下，分别执行以下指令：

- `Pick up the red cube and hold it above the table.`
- `Pick up the blue cube and hold it above the table.`

正式 C++ ROS 入口已记录红蓝两次实际模型抓取成功；它们使用开发摆放，仅用于展示链路，不计入独立评测成功率。录像尚未随源码上传，可先查看[演示结果记录](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/evidence/dual_goal_example_2026-11-20.json)、[完整验证说明](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/VALIDATION.md)和[逐回合评测证据](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/evidence/dual_goal_2026-11-20.json)。早期单红块录像与 Python CLI 保留为历史基线，不代表当前双目标版本。

## 系统流程

```mermaid
flowchart LR
    A[MuJoCo 双相机与实际关节状态] --> B[Python SmolVLA 策略服务]
    L[红块或蓝块语言指令] --> B
    B -->|七维动作块| C[C++ 反馈衔接与断流恢复]
    C -->|约 30 Hz 连续控制| D[MuJoCo 机械臂执行]
    D --> A
```

Python 策略服务负责预处理、模型推理和动作反归一化；C++ ROS 节点负责仿真、观测、后台通信、动作缓存和任务状态。两路 RGB 与实际七维状态在同一物理状态下采集，观测约 10 Hz，关节控制约 30 Hz。每个任务最多保留一个在途请求，取消后按任务 UUID 丢弃旧结果。

动作约定为六关节 URDF 弧度和归一化夹爪开度，共七维绝对目标。这与厂商 SDK 电机角度不同，不能直接发送给真机接口。目标颜色仅用于任务结果判定，物块真值坐标不作为额外输入发送给模型，也不用于修正模型动作。

## 关键改进

| 改进 | 实现与目的 |
| --- | --- |
| C++ 连续执行 | 观测、控制与物理执行独立于 Python 模型推理，在后台等待新动作时维持控制循环 |
| 反馈动作衔接 | 根据实际关节和已下发目标匹配动作块前缀，保留夹爪阶段边界；对满足条件的闭爪衔接先跟踪关节，再执行闭爪目标 |
| 动作断流恢复 | 根据近期推理往返耗时提前补块，区分旧块到期与真实停滞；无可执行动作时保持当前位置，在有限恢复预算内等待新块 |
| 双目标成对学习 | 使用同观测、不同红蓝指令的成对样本和原轨迹保留样本，通过 LoRA 微调改善语言条件目标选择 |

断流等待期间保留上一条夹爪开度命令，避免因等待模型而自动松爪；超出恢复预算仍进入故障，不无限等待。当前选定路径没有启用实验性的十四维命令状态输入、固定裁剪、二值夹爪、几何纠偏或专家回退。

## 实验结果

### 当前双目标实时仿真

| 系统 | 开发任务成功数 | 独立新布局成功数 | 新布局红／蓝成功数 | 新布局故障数 |
| --- | --- | --- | --- | --- |
| 原 7100 步模型＋旧衔接 | 6/24（25.0%） | 7/24（29.2%） | 4/12、3/12 | 4 |
| 成对 LoRA＋改进反馈衔接 | **17/24（70.8%）** | **16/24（66.7%）** | **10/12、6/12** | **1** |

每组为 6 种几何布局 × 两种颜色占位 × 两条指令，共 24 回合、12 份成对摆放；同一摆放的两条指令共享初始条件。独立新布局在模型与执行选型冻结后评测。每回合限 20 秒，指定物块中心比初始高度抬高超过 60 mm，且双侧夹爪接触连续 30 个控制步，才判为成功。

这是模型与衔接共同改进后的系统对照，不将全部收益归因于某一个模块。同步暂停物理推理的成绩和初始粗定位诊断不计入本表。条件、选型边界及逐回合结果见[验证记录](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/VALIDATION.md)。

### 固定权重的动作断流对照

| 指标 | 原反馈执行器 | 断流优化后 |
| --- | --- | --- |
| 断流终止次数 | 12/12 | **2/12** |
| 到达闭爪阶段 | 5/12 | **12/12** |
| 抓取成功次数 | 0/12 | **4/12** |

该实验固定 `smolvla_005` 权重、场景和判据，两轮复用同一组六个场景，推理种子分别为 42 和 43，统计的是执行次数。第二轮基线与优化侧存在编译配置和诊断开销差异，异步调度也会影响结果。它与上面的双目标评测条件不同，不拼接为同一次对比。详见[断流恢复证据](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/evidence/underrun_recovery_2026-11-13.json)。

## 获取源码与运行准备

已验证环境为 WSL Ubuntu 22.04、ROS 2 Humble、Python 3.10、C++17、MuJoCo 3.3.7；模型环境使用独立虚拟环境，本机验证使用 RTX 5060 Laptop 与 PyTorch 2.9.1+cu128。

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone --branch vla-episode1-simulation \
  https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-.git
```

**克隆源码不等于已具备当前模型演示所需的全部资产。** 仓库包含源码、依赖声明、测试和小型验证证据；模型权重、完整数据、厂商模型资产和当前双目标场景文件不随源码提交。当前选定的 LoRA 适配器还依赖原 7100 步基础检查点，不能只提供适配器就运行。

| 使用目的 | 阅读与准备 |
| --- | --- |
| 在已配置的开发机运行当前双目标版本 | 按[当前双目标 C++ ROS 运行说明](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/README.md#%E5%AE%89%E8%A3%85%E4%B8%8E%E8%BF%90%E8%A1%8C)启动策略服务、执行端及任务；文件中的本机路径需要对应到实际资产 |
| 从干净环境安装依赖、导入厂商资产、了解训练步骤 | 阅读[安装与运行](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/README.md#%E5%AE%89%E8%A3%85%E4%B8%8E%E8%BF%90%E8%A1%8C)、[模型依赖](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/requirements-model.txt)及[本机环境锁定文件](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/requirements-runtime-lock.txt)；早期单红块示例不自动复现当前双目标成绩 |
| 复现当前双目标评测 | 需要匹配的基础检查点、LoRA 适配器及双目标场景；目前没有完整的远端资产下载入口，资产准备仍需补齐 |
| 检查测试和当前验收范围 | 阅读[测试说明](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/README.md#%E6%B5%8B%E8%AF%95)和[验证记录](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/VALIDATION.md)；物理及 ROS 集成测试需显式配置场景和开关 |

当前执行顺序是：策略服务就绪 → 启动 C++ ROS 节点 → 调用 `/vla/start`。更换目标时依次调用 `/vla/cancel`、设置 `instruction`、调用 `/vla/reset` 和 `/vla/start`。Python CLI 仍是对照路径，不能用它的结果替代当前 C++ 实时验收。

## 代码与文档导航

| 模块 | 职责与入口 |
| --- | --- |
| [episode_vla](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/README.md) | 当前展示主线：仿真、模型服务、训练、连续执行和评测 |
| [C++ ROS 节点](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/src/ros_node.cpp) | 发布观测和任务状态，提供启动、取消与复位服务 |
| [C++ 策略控制器](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/src/policy_controller.cpp) / [动作块衔接](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/src/chunk_progress.hpp) | 后台推理、反馈匹配、动作时效与断流恢复 |
| [C++ 仿真](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/src/simulation.cpp) | MuJoCo、双相机渲染、物理执行和成功判定 |
| [模型服务](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/episode_vla/server.py) / [训练](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/episode_vla/train.py) | 模型推理服务、数据训练与适配器流程 |
| [episode_interfaces](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/tree/vla-episode1-simulation/packages/episode_interfaces) | ROS 消息、服务和 Action 定义 |
| [episode_driver](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/tree/vla-episode1-simulation/packages/episode_driver) / [SDK 接入说明](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/docs/SDK-integration.md) | 前期 TCP SDK、运动接口、夹爪和健康监控 |
| [episode_vision](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/tree/vla-episode1-simulation/packages/episode_vision) / [硬件接入记录](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/docs/Hardware-integration-2026-11-10.md) | 相机、YOLO、标定采样与视觉引导 |
| [episode_description](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/tree/vla-episode1-simulation/packages/episode_description) | 前期模型显示、关节映射与启动文件 |
| [历史开发文档](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/tree/vla-episode1-simulation/docs) / [历史验证结果](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/tree/vla-episode1-simulation/results) | 保留各阶段原始范围和结论，不代表当前 VLA 的最新状态 |

## 范围与来源

当前结果全部来自 MuJoCo 仿真，尚未验证真机 VLA 执行、任意物体或任意语言指令泛化。小样本及成对任务之间存在相关性，不据此声称生产可靠性。

机械臂模型导入厂商 Episode1 URDF 与 STL；夹爪近似、驱动力、摩擦和相机安装参数属于仿真假设。厂商资产独立获取，不随本仓库重新分发。前期 SDK 真机读回与小范围动作验证，也不等同于完成真机 VLA 抓取。

代码与依赖来源分别见[仓库来源说明](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/THIRD_PARTY.md)和[VLA 来源及许可说明](https://github.com/nyz-balabababa/episode1-ros2-grasp-nyz-/blob/vla-episode1-simulation/packages/episode_vla/THIRD_PARTY.md)。
