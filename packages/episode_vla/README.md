# Episode1 连续 VLA 与物理仿真

**当前状态（2026-11-20）：双目标仿真研究原型。** 已选定的成对指令 LoRA＋C++反馈衔接在24个开发任务中完成17次（70.8%，红10/12、蓝7/12、故障0）；同条件原系统6/24。独立新布局完成16/24（66.7%，红10/12、蓝6/12、故障1），原系统同批对照为7/24（29.2%，故障4）。详见[验证记录](VALIDATION.md)和[逐回合证据](evidence/dual_goal_2026-11-20.json)。这不是生产或真机成功率。

本包把相机、语言指令和关节状态交给 VLA，模型返回一段关节动作，执行端按 30 Hz 连续更新 MuJoCo 位置伺服器。它不通过 `MoveCartesian` 把每个动作变成一次“等到位再发下一步”的请求。原有 YOLO、标定、几何抓取和真机 SDK 链路保留，原文件及其中的学习注释不迁移。

机械臂来自厂商 Episode1 URDF 和 STL，保留六关节轴、连接变换、限位、质量和惯性。厂商包不含夹爪，因此夹爪是明确标注的平行夹爪近似；速度、驱动力、摩擦、相机安装位置也是仿真假设。后续真机需要重新核定这些参数，不能把仿真成功率写成真机成功率。

## 核心流程

ROS 启动入口运行 C++ 可执行文件 `vla_simulation`。C++ 负责观测采集、任务状态、WebSocket 客户端、动作缓存和 MuJoCo 物理执行。Python 的 `episode-vla-server` 负责加载 checkpoint、预处理、SmolVLA 推理和动作反归一化，两进程沿用同一 JSON WebSocket 协议。

ROS 控制线程拥有 MuJoCo 状态和 EGL 上下文，两路图像在同一物理状态下渲染。后台线程读取不可变观测快照，负责 PNG 编码和网络请求。控制线程按约 30 Hz 收取 Future、选择动作并推进物理，观测约 10 Hz 刷新。每个任务最多一个在途请求，单次网络交互使用 5 秒总截止时间。取消后返回的结果按任务 UUID 作废。

Python CLI 保留为已有评测与回放基线，训练和示范采集仍使用 Python。

```text
Episode1 MuJoCo（500 Hz 左右的物理子步）
  ├─ 固定相机 RGB + 腕部相机 RGB + 六关节 rad + 夹爪开度
  │                       ↓ 同一物理时刻，10 Hz 观测
  └─ 连续执行端 ← WebSocket 策略服务 ← SmolVLA / 远端 OpenPI
       ↑                 返回 N×7 动作块
       └─ 30 Hz 控制：六关节绝对角度 + 归一化夹爪开度
```

动作约定固定为 `joint1…joint6, gripper_opening`，六轴使用 **URDF 坐标下的弧度**，开度 0 闭合、1 打开。这不是厂商 SDK 电机角度，不能直接发给 `dynamic_move`。协议和 checkpoint 都记录 `episode1.urdf.absolute_rad_gripper01.v1`，不匹配就拒绝执行。

借鉴 `joykraft/vla_pi0` 的远端模型服务、双相机观测、动作分块和异步执行设计。这里进一步把一次推理限制为一个在途请求、保存最新动作块、以观测年龄给出局部衔接参考并结合实际反馈推进动作、按任务 UUID 隔离取消前的结果。没有复制参考项目中的默认假状态、固定跳过前六个动作、连接即回位等行为。

## 文件怎么读

| 文件 | 作用 |
|---|---|
| `episode_vla/model.py`、`assets.py` | 导入厂商模型并生成物理场景，记录来源和 SHA256 |
| `episode_vla/simulation.py` | 连续伺服、运动学、接触、释放和抓取成功判定 |
| `episode_vla/protocol.py` | 观测/动作协议、图像编码、模型与机器人约定校验 |
| `episode_vla/control.py`、`progress.py` | 异步推理、反馈进度、局部衔接、取消与断流停止 |
| `episode_vla/policy.py`、`server.py` | 实际 SmolVLA / OpenPI 模型接口与 WebSocket 服务 |
| `episode_vla/data.py`、`train.py` | 物理示范采集、episode 划分、归一化和微调 |
| `src/ros_node.cpp` | 当前 ROS 入口，发布相机、关节与任务状态，提供启停服务 |
| `src/policy_controller.cpp` | C++ 后台客户端、动作时效、任务隔离与超时 |
| `src/simulation.cpp` | MuJoCo C API、EGL 双相机渲染、限速执行与抓取判定 |
| `episode_vla/ros_node.py` | 原 Python ROS 节点，可用于对照 |
| `episode_vla/cli.py` | 无 ROS 的采集与模型评估入口，输出视频和逐帧日志 |

## 安装与运行

### 当前双目标版本（C++ ROS 执行）

本机已选定模型入口：/home/nayra/ros2_ws/vla_runs/dual_goal_selected_20261120/checkpoint。它链接到联合成对LoRA适配器，依赖原7100步基础检查点；不要删除基础模型。该版本只用两路RGB、实际七维状态与语言，输出七维绝对关节/夹爪动作；没有采用14维命令状态候选、固定裁剪、二值夹爪或几何纠偏。

先在一个WSL终端启动策略：

~~~bash
/home/nayra/ros2_ws/.venv-vla/bin/episode-vla-server \
  --checkpoint /home/nayra/ros2_ws/vla_runs/dual_goal_selected_20261120/checkpoint \
  --seed 8100 --gripper-endpoint-margin 0.15
~~~

另一个WSL终端运行下面的已记录开发摆放。它用于复现和链路检查，不属于独立成功率验收；两块位置明确指定，避免C++/NumPy随机数生成器不同导致同seed不同场景。

~~~bash
source /opt/ros/humble/setup.bash
source /home/nayra/ros2_ws/install/setup.bash
ros2 run episode_vla vla_simulation --ros-args \
  -p scene:=/home/nayra/ros2_ws/vla_runs/native_goal_20261120/fixtures/dev_000_v0.xml \
  -p seed:=20271119 \
  -p object_xy:='[0.2022707698487555, -0.0007749170797310325]' \
  -p blue_object_xy:='[0.29102476732562466, -0.0007749170797310325]'
~~~

第三个已source相同ROS环境的终端中：

~~~bash
ros2 service call /vla/start std_srvs/srv/Trigger '{}'
ros2 topic echo /vla/status
# 查看第一回合结果后结束echo，再切换蓝块；cancel/reset/start是独立操作。
ros2 service call /vla/cancel std_srvs/srv/Trigger '{}'
ros2 param set /vla/vla_simulation instruction 'Pick up the blue cube and hold it above the table.'
ros2 service call /vla/reset std_srvs/srv/Trigger '{}'
ros2 service call /vla/start std_srvs/srv/Trigger '{}'
~~~

也可使用launch入口（见后文），但成对复现时仍需显式设置两块坐标。当前节点和launch默认feedback_prefix_match=true、serial_grip_join=true；历史对照可显式设为false。策略服务不负责机械臂复位或发布ROS状态。Python CLI仍是对照路径，未启用这两个新C++默认参数，不用其成绩替代当前C++验收。

每回合只执行一条指令：Pick up the red cube and hold it above the table. 或blue对应句。切换目标时依次cancel、设置instruction、reset、start；不是把start/cancel/reset同时触发。两条指令成对比较时保持红蓝初始坐标、场景和seed完全一致。正式ROS只把目标颜色用于选择成功判定对象，不把颜色字段或目标三维坐标额外发送给模型。

开发集为6种几何布局×两种颜色占位×两条指令，共24回合、12份成对摆放。不同摆放位置会变化；不是始终固定两个位置，也不是每回合随意生成无限随机位置。20秒内指定物块中心比初始位置抬高60mm、双侧夹爪接触连续30控制步才成功。同步暂停物理推理的21/24属于另外一套协议，不能作为当前实时成功率。

正式ROS入口在同一开发摆放中实际完成红蓝两次抓取，录像在Windows的output/vla_dual_goal_selected_20261120_ros.mp4；它用于演示，不计入独立准确率。

初始50步端点在指定目标35mm内且比另一目标近的24/24只是粗定位诊断。14维命令状态短训候选完整实时只有12/24，未采用；候选小权重和失败记录保留，运行别名不会指向它。

### 早期单红块 Python 基线的录像与可视化

以下保留早期单红块3200步模型的复现方法，不是当前双目标最佳模型。已经准备好厂商资产、独立环境和对应checkpoint。两个 WSL 终端分别运行：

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

先启动策略服务，再构建和启动 C++ 节点。C++ 构建需要 Boost、libpng、EGL 开发包及 MuJoCo 3.3.7 的头文件与动态库。可用系统安装，或复用独立虚拟环境中的 MuJoCo wheel。若未被自动找到，向 colcon 加上 `--cmake-args -DMUJOCO_ROOT=<MuJoCo 安装或 wheel 目录>`。

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select episode_vla
source install/setup.bash
ros2 launch episode_vla vla_sim.launch.py \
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
| `/vla/status` | IDLE / WAITING / RUNNING / SUCCEEDED / CANCELLED / FAULT 状态、原因、执行统计及执行端标记 |
| `/vla/start`、`/vla/cancel`、`/vla/reset` | 启动语言任务、取消并保持、重置仿真 |

C++ 复用原场景、关节起始姿态和物理成功条件。C++ 与 NumPy 的随机数生成器不同，相同 seed 不保证得到相同方块位置。做成对对比时，用节点的 `object_xy` 参数指定同一个米制坐标，再调用 `/vla/reset`，随后启动任务。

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


## 2026-11-12：反馈驱动的动作块衔接

保留异步推理和每任务一个在途请求，没有改成“停下来等模型”的常规执行模式。C++ ROS 节点、Python CLI 和 Python ROS 节点都每周期传入当前实际关节状态和限幅后的上一目标；不拿约 10 Hz 的相机快照状态冒充约 30 Hz 的最新执行反馈。

执行逻辑：

1. 观测年龄只给出新动作块的参考下标；机器人自该观测以来几乎没动时，参考下标回到开头。仅在参考附近小范围比较，不遍历整块找全局最近姿态。
2. 综合当前关节位置、限幅后的目标、最近运动方向和夹爪命令判断能否衔接。推理期间夹爪跨过开闭阶段，即使后来回到原开度，旧结果也作废。
3. 同一块内使用单调执行进度，单次回调最多前进一步。根据“下发目标－实际关节”的跟踪误差，以及“模型目标－下发目标”的限幅差距减速或暂停进度；不要求每个中间点完全到位。
4. 不跳过尚未执行的明显夹爪命令变化。检查夹爪限幅后的命令是否跟上，不等待实际开度达到空载闭合值，避免接触物体后无限等待。
5. 进度持续卡住或动作块超龄时保持当前位置、作废在途旧预测，要求新观测后重新推理。任务内累计三次这类事件进入 FAULT；原来的任务期限、断流期限、任务 UUID 隔离仍有效。
6. 已有动作块可继续执行时，新预测在后台进行。衔接被拒绝会触发新请求，不能接上且无可用动作时仍保持并受断流期限约束。

当前参数是仿真调参起点，不是物理安全限值，也不是由实验优化得到的最优参数：

| 参数 | 默认值／语义 |
|---|---|
| 静止判据 | 六轴最大变化小于 0.02 rad，候选中心为 0 |
| 局部窗口 | 时间中心最多取 12，左右各 3 步；遇夹爪事件收缩 |
| 衔接关节误差 | 距实际状态最多 0.20 rad，距已下发目标最多 0.16 rad |
| 跟踪调速 | 0.02 rad 内正常，至 0.12 rad 线性减至暂停 |
| 限幅差距调速 | 0.02 rad 内正常，至 0.08 rad 线性减至暂停 |
| 夹爪阶段 | 命令开度 0.65／0.35 迟滞阈值；只表示命令阶段，不证明抓稳 |
| 卡住期限 | 0.75 秒无进度；使用新观测重规划 |
| 观测／动作年龄 | 返回时观测仍需落在原动作时域内；播放绝对截止为原时域加 0.5 秒 |

新指标：rejected_chunks、slow_ticks、replans、tracking_error_rad、limit_gap_rad、action_index。action_index 是当前块局部进度，不是跨块全局任务阶段。replans 统计卡住／超龄触发的重规划事件，普通临近末尾的后台预测不计入该指标。

代码入口：src/chunk_progress.hpp（C++）、episode_vla/progress.py（Python），集成分别在 src/policy_controller.cpp 和 episode_vla/control.py。tests/test_progress.py 用相同情景运行 Python 与编译后的生产 C++ 进度类；tests/test_control.py 检查当前反馈、夹爪变化后的新观测要求及卡住后的旧结果隔离。

验证：41 项离线／物理回归通过，另 1 项真实 DDS／C++ 节点集成测试通过；C++ colcon 构建通过。没有重新运行学习策略的抓取成功率评测，没有真机动作。前面的 1/10 等模型结果属于旧执行版本，不能作为本次改进的效果证据。

局限：局部位置与方向、夹爪命令历史只是阶段一致性的保守检查，不是语义阶段识别器；没有加入模型可读取的接触真值，也不能证明物体抓稳。阈值偏紧可能增加拒绝、停顿和 FAULT，下一步应在固定场景、固定模型下比较延迟、跟踪误差、拒绝次数与任务成功率，而不能只凭工程测试宣称抓取率提高。


## Real-failure expert takeover (opt-in, 2026-11-12)

The default ROS path remains C++ execution plus the Python SmolVLA server.
The separate vla_failure_rollout executable captures full MuJoCo integration state
only after an actual policy deviation. episode_vla.corrections restores that state,
runs the existing IK expert and writes synchronized observations/applied actions.
Explicit scene-group splits preserve the original validation set. train.py supports
--correction-fraction while retaining the base checkpoint normalization.

See [FAILURE_CORRECTION.md](FAILURE_CORRECTION.md) for actual commands, artifacts,
metrics and limitations. The 600-step experiment collected 3 successful expert
takeovers (858 frames), but both paired evaluation rounds had 0/6 policy successes
before and after. This is not a demonstrated policy improvement. Original weights
and data are preserved; the new checkpoint is not selected by default.


## 2026-11-13：仿真动作断流恢复

控制器按近期推理往返耗时提前补块。旧动作块到期后，在途响应仍按自身年龄、夹爪阶段和几何连续性校验。真实停滞仍要求新观测。运行中无可执行动作时保持，从最后一条可用动作起算 0.9–1.5 秒恢复预算。

固定权重和六个仿真场景，两轮前后对照断流终止 12/12 → 2/12，闭爪 5/12 → 12/12，抓取成功 0/12 → 4/12。两轮各复用同一组六个场景，统计的是执行次数。48 项回归通过。构建差异和实验口径见 [证据摘要](evidence/underrun_recovery_2026-11-13.json)。
