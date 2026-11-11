# Episode1 连续 VLA 与物理仿真

**当前状态：可运行的研究原型，抓取策略尚不稳定。** 工程测试 25 项通过；最终 3200 步模型在预先指定的 10 个新场景中成功 1 次。更早两轮各为 2/10，不能认为训练更多就一定更好。完整结果和失败记录见 [验证记录](VALIDATION.md)。

本包把相机、语言指令和关节状态交给 VLA，模型返回一段关节动作，执行端按 30 Hz 连续更新 MuJoCo 位置伺服器。它不通过 `MoveCartesian` 把每个动作变成一次“等到位再发下一步”的请求。原有 YOLO、标定、几何抓取和真机 SDK 链路保留，原文件及其中的学习注释不迁移。

机械臂来自厂商 Episode1 URDF 和 STL，保留六关节轴、连接变换、限位、质量和惯性。厂商包不含夹爪，因此夹爪是明确标注的平行夹爪近似；速度、驱动力、摩擦、相机安装位置也是仿真假设。后续真机需要重新核定这些参数，不能把仿真成功率写成真机成功率。

## 核心流程

```text
Episode1 MuJoCo（500 Hz 左右的物理子步）
  ├─ 固定相机 RGB + 腕部相机 RGB + 六关节 rad + 夹爪开度
  │                       ↓ 同一物理时刻，10 Hz 观测
  └─ 连续执行端 ← WebSocket 策略服务 ← SmolVLA / 远端 OpenPI
       ↑                 返回 N×7 动作块
       └─ 30 Hz 控制：六关节绝对角度 + 归一化夹爪开度
```

动作约定固定为 `joint1…joint6, gripper_opening`，六轴使用 **URDF 坐标下的弧度**，开度 0 闭合、1 打开。这不是厂商 SDK 电机角度，不能直接发给 `dynamic_move`。协议和 checkpoint 都记录 `episode1.urdf.absolute_rad_gripper01.v1`，不匹配就拒绝执行。

借鉴 `joykraft/vla_pi0` 的远端模型服务、双相机观测、动作分块和异步执行设计。这里进一步把一次推理限制为一个在途请求、保存最新动作块、按真实经过时间跳过过期动作、按任务 UUID 隔离取消前的结果。没有复制参考项目中的默认假状态、固定跳过前六个动作、连接即回位等行为。

## 文件怎么读

| 文件 | 作用 |
|---|---|
| `episode_vla/model.py`、`assets.py` | 导入厂商模型并生成物理场景，记录来源和 SHA256 |
| `episode_vla/simulation.py` | 连续伺服、运动学、接触、释放和抓取成功判定 |
| `episode_vla/protocol.py` | 观测/动作协议、图像编码、模型与机器人约定校验 |
| `episode_vla/control.py` | 异步推理、动作时间对齐、取消、断流停止 |
| `episode_vla/policy.py`、`server.py` | 实际 SmolVLA / OpenPI 模型接口与 WebSocket 服务 |
| `episode_vla/data.py`、`train.py` | 物理示范采集、episode 划分、归一化和微调 |
| `episode_vla/ros_node.py` | 原 ROS 2 项目的新入口，发布相机、关节和状态，提供启停服务 |
| `episode_vla/cli.py` | 无 ROS 的采集与模型评估入口，输出视频和逐帧日志 |

## 安装与运行

### 这台电脑直接看效果

已经准备好厂商资产、独立环境和累计 3200 步的 checkpoint，无需先重新训练。两个 WSL 终端分别运行：

```bash
# 终端一：等待输出 VLA policy ready
/home/nayra/ros2_ws/.venv-vla/bin/episode-vla-server \
  --checkpoint /home/nayra/ros2_ws/vla_runs/smolvla_005/checkpoint
```

```bash
# 终端二：连续闭环仿真；输出目录必须是新的，避免覆盖证据
/home/nayra/ros2_ws/.venv-vla/bin/episode-vla run \
  --scene /home/nayra/ros2_ws/vla_assets/scene.xml \
  --seed 3009 --seconds 25 --viewer \
  --output ~/ros2_ws/vla_runs/manual_$(date +%Y%m%d_%H%M%S)
```

`--viewer` 使用 WSLg 打开 MuJoCo 三维窗口；不需要窗口时去掉该选项，仍会保存视频。一次只启动一条执行任务，避免 CLI 和 ROS 节点同时争用同一个策略服务。未达成抓取的 CLI 评估返回退出码 2，具体原因在 `result.json` 中。

上例选择出现过成功的种子，重新运行仍可能失败；模型采样与实际调度会变化。要查看已记录的实测成功过程，可使用后面的高清回放命令，回放与新一轮模型评估有明确区分。

### 从干净环境复现

在 WSL Ubuntu、ROS 2 Humble 环境下运行。模型训练环境与原 `.venv-yolo` 分开。CUDA PyTorch 请使用与 GPU 兼容的官方 wheel；当前本机验证基于 RTX 5060 Laptop、PyTorch 2.9.1+cu128。

```bash
cd ~/ros2_ws
python3 -m venv .venv-vla
source .venv-vla/bin/activate
cd src/episode1-ros2-grasp-nyz-/packages/episode_vla
pip install -e .
# 模型依赖安装见 requirements-model.txt；不要装进 YOLO 环境。
pip install -r requirements-model.txt
# 精确复现本机已验证的 Linux/CUDA 环境时，也提供 requirements-runtime-lock.txt。
```

厂商资产独立下载，不随源码重新分发：

```bash
episode-vla-assets --output ~/ros2_ws/vla_assets
# 已有厂商 student_ros.zip 时，可添加 --archive /path/to/student_ros.zip
episode-vla build-scene \
  --urdf ~/ros2_ws/vla_assets/episode1.urdf \
  --output ~/ros2_ws/vla_assets/scene.xml
```

采集的 IK 专家会读取物体真值，只用于生成示范。模型推理端没有访问物体真值、IK 或脚本轨迹的接口。视频明确标记 `PHYSICS DEMONSTRATOR - NOT VLA`：

```bash
episode-vla collect --scene ~/ros2_ws/vla_assets/scene.xml \
  --output ~/ros2_ws/vla_data/episode1_50 --episodes 50 \
  --video ~/ros2_ws/episode1_physics_demonstrator.mp4

python -m episode_vla.train --base lerobot/smolvla_base \
  --dataset ~/ros2_ws/vla_data/episode1_50 \
  --output ~/ros2_ws/vla_runs/train_001 --steps 2000 \
  --batch-size 2 --accumulate 2
```

训练输出中保存模型权重、数据归一化、字段顺序、训练/验证 episode、训练步数和数据摘要。服务端要求这些文件存在，不能拿其他机械臂的裸基座 checkpoint 冒充已适配 Episode1 的策略。数据包含单一抓取任务，因此不能据此宣称任意语言指令泛化。

```bash
# 终端一：策略服务
episode-vla-server --checkpoint ~/ros2_ws/vla_runs/train_001/checkpoint

# 终端二：模型连续闭环；1000 不属于采集时的 0～49 种子
episode-vla run --scene ~/ros2_ws/vla_assets/scene.xml \
  --seed 1000 --seconds 30 --output ~/ros2_ws/vla_runs/eval_1000
# 支持 WSLg 时添加 --viewer 打开 MuJoCo 三维窗口。

# 批量评估，保留每个种子的成功/失败和动作日志
python -m episode_vla.evaluate --scene ~/ros2_ws/vla_assets/scene.xml \
  --start-seed 2000 --episodes 10 --output ~/ros2_ws/vla_runs/eval_batch

# 从原始模型动作记录生成高清物理回放，并逐帧核对物体高度
python -m episode_vla.replay --scene ~/ros2_ws/vla_assets/scene.xml \
  --run ~/ros2_ws/vla_runs/eval_1000 --output ~/ros2_ws/vla_replay_hd.mp4
```

输出 `result.json`、`trace.jsonl`、`rollout.mp4`。抓取成功要求物体高于 7.5 cm、双侧夹爪接触持续至少 1 秒。视频中的机械臂运动不等同于抓取成功，训练 loss 降低也不等同于闭环成功。

取消、断流或成功后，机械臂保持测得的关节角，夹爪保留最后的开度命令以维持夹持力；不会因为等待模型而自动松爪。模型输出不是实际夹持成功的证明，成功仍由物理接触和抬升状态判断。

## 接到现有 ROS 2 项目

先启动策略服务，再构建和启动新节点：

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select episode_vla
source install/setup.bash
ros2 launch episode_vla vla_sim.launch.py \
  python:=/home/nayra/ros2_ws/.venv-vla/bin/python \
  scene:=/home/nayra/ros2_ws/vla_assets/scene.xml

ros2 param set /vla/vla_simulation instruction 'Pick up the red cube and hold it above the table.'
ros2 service call /vla/start std_srvs/srv/Trigger '{}'
ros2 topic echo /vla/status
ros2 service call /vla/cancel std_srvs/srv/Trigger '{}'
ros2 service call /vla/reset std_srvs/srv/Trigger '{}'
```

| 接口 | 内容 |
|---|---|
| `/vla/camera/front/image_raw`、`/vla/camera/wrist/image_raw` | RGB 图像，共用该次观测的时间戳 |
| `/vla/joint_states` | `JointState`，厂商 URDF 六轴角度 |
| `/vla/robot/tool_state` | 项目已有的 `RobotToolState`，使用 `episode1_sim_base/tcp` 坐标系 |
| `/vla/status` | IDLE / WAITING / RUNNING / SUCCEEDED / CANCELLED / FAULT 状态、原因、执行统计 |
| `/vla/start`、`/vla/cancel`、`/vla/reset` | 启动语言任务、取消并保持、重置仿真 |

仿真 `RobotToolState.convention_verified=False`，不会满足原真机引导节点的运动门禁。这个版本没有真机运动输出。后续接硬件，需要单独实现并验证 URDF→SDK 映射、连续控制模式、看门狗、停止确认和坐标/夹爪标定；不能只把 IP 改成机械臂地址。

## OpenPI / π0 接口

借鉴项目的策略服务部署可继续使用。远端 π0 必须先在 Episode1 数据上微调，并使用相同的七维动作语义、30 Hz 时间基准、两路相机键。安装 OpenPI 官方 `openpi-client` 后：

```bash
episode-vla-server --backend openpi \
  --checkpoint /path/to/episode1_manifest.json \
  --openpi-host 127.0.0.1 --openpi-port 8000
```

manifest 至少包含 `schema`、`fps`、`action_names`。观测键遵循参考项目的 `observation/image`、`observation/wrist_image`、`observation/state`、`prompt`。这只是协议适配，不意味着参考仓库中的 π0 权重已经适合当前机械臂。

## 测试

```bash
EPISODE_VLA_SCENE=~/ros2_ws/vla_assets/scene.xml python -m pytest -q
# 已 source ROS 2 和工作空间时，额外运行实际 DDS / 服务集成测试：
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ROS_DOMAIN_ID=87 EPISODE_VLA_ROS_TEST=1 \
  EPISODE_VLA_SCENE=~/ros2_ws/vla_assets/scene.xml python -m pytest tests/test_ros_integration.py -q
```

测试覆盖 WebSocket 实际往返、坏消息、缺失相机、动作过期、取消后旧结果、断流锁止、关节边界，以及物理抓取和释放。未设置场景变量时会显式跳过物理测试，不能把跳过写成通过。

仿真示范、模型离线 loss、模型闭环成功率、真机验证是四种不同证据，结果必须分别记录。具体本机运行结果见 `VALIDATION.md`。

## 来源

- [joykraft/vla_pi0](https://github.com/joykraft/vla_pi0)：主要架构参考，策略服务和机器人端分离、双相机、动作分块。
- [Hugging Face LeRobot](https://github.com/huggingface/lerobot/tree/v0.4.4)：SmolVLA 训练和推理实现，Apache-2.0。
- [SmolVLA 基座](https://huggingface.co/lerobot/smolvla_base)：实际预训练权重，遵循其模型卡和许可证。
- [OpenPI](https://github.com/Physical-Intelligence/openpi)：可选远端 π0 策略服务。
- [厂商 ROS 2 模型下载](https://enpeicv.com/files/ros2/student_ros.zip)：Episode1 URDF、网格与原始惯性。厂商压缩包未找到明确再分发许可，因此不提交网格。

本包是围绕现有项目重新实现的适配与执行层，未把参考仓库整套复制进项目，也未把别人的训练结果写为本项目成绩。
