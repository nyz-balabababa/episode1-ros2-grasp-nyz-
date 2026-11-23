# Episode1 VLA 失败驱动纠偏实验

日期：2026-11-12。**已完成采集、600步续训、两轮配对闭环评测；尚未证明模型抓取能力改善。** 专家接管3/3成功不等于模型恢复3/3。新权重没有替换原权重，也没有切换为默认模型。

## 本轮边界与实际结果

采用“模型真实跑偏后，保存状态，再由现有 IK 专家接管”的流程。正式策略闭环没有专家回退，物体真值只用于偏位检测、专家标签和评测。仅处理张爪、偏位、闭爪前可修正的第一类失败。

| 轮次 | 成功/总数 | 闭爪前平均xy偏差 | 自主恢复/偏位触发 | 空抓数 | 闭爪次数 | FAULT次数 |
|---|---|---|---|---|---|---|
| 首轮·旧模型 | 0/6 | N/A（未闭爪） | 0/2 | 0 | 0 | 6 |
| 首轮·纠偏续训 | 0/6 | N/A（未闭爪） | N/A（0次触发） | 0 | 0 | 6 |
| 复测·旧模型 | 0/6 | 37.72 mm（2次） | 0/3 | 1 | 2 | 6 |
| 复测·纠偏续训 | 0/6 | N/A（未闭爪） | N/A（0次触发） | 0 | 0 | 6 |

两轮均使用同一组6个测试场景，每个场景各重复2次；不能把它们写成12个独立测试场景。若按执行次数合计，前后各0/12。微调前共5次偏位触发、0次恢复，2次进入闭爪、1次空抓；微调后没有进入闭爪，也没有满足偏位触发。零空抓、零偏位触发不是改进证据：轨迹提前终止造成指标缺失。

首轮旧模型5次动作断流、1次执行周期超时；其余三组均6次动作断流。新模型常在接纳1～3个动作块、触发重规划后退出。日志说明策略输出与冻结执行器的衔接仍有问题，不能仅凭这些结果断言是模型、阈值或异步时序中的哪一项单独导致。下一步应单独分析拒绝原因与重规划等待窗口，并为执行器改动重新建立前后基线，不能在这次数据对比中临时放宽阈值。

初轮微调后模型预热期间曾并行构建 C++；随后构建和测试全部结束，再顺序运行 before_repeat / after_repeat。首轮与复测全部保留，不择优报告。相同seed并不保证异步调度逐位相同。

未追加“等量正常示范、同训练步数”对照。主比较没有出现收益，且执行断流占主导，本轮不作“收益来自纠偏样本”的因果结论。

## 固定身份与已有改动保护

- 基准模型：/home/nayra/ros2_ws/vla_runs/smolvla_005/checkpoint；开工检查时没有更新的可用版本；3200步。
- 基准权重 SHA256：4c8826c50321b0f19eff3553fa39bf9a6e5408c4ba3520033f05a75c2390c051。
- 新模型：/home/nayra/ros2_ws/vla_runs/failure_correction_20261112_01/finetune/checkpoint；额外600步，累计3800步。
- 新权重 SHA256：eee125edcb78ba894263dd03c8ef77d419a402eb12ed9e7dce029cec751f97ee。
- 冻结执行器：/home/nayra/ros2_ws/vla_runs/failure_correction_20261112_01/failure_rollout；SHA256：c9309f58b7c706b72bc6740281b28fefe9cbe925892b7a5b36c1b446084d01d2。
- 测试场景 SHA256：4c875496c3ff373d9958958ff2037696fdf7e26775c151cfc9be33231cbc0e79。
- 源码冻结副本：executor_source；包含已有反馈动作块衔接版本。最终数据相关源码副本：implementation_source。
- 原工作区已有 C++迁移、Python对照及动作衔接改动均保留；本轮没有修改 policy_controller.cpp / chunk_progress.hpp 的控制算法。
- 没有提交 git，没有覆盖原始数据或checkpoint，没有运行真机。

## 真实偏位与专家接管

开发场景6个，其中3个满足触发条件；其余3个在捕获前发生动作断流，未伪造偏位样本。

| 来源场景组 | 触发仿真时间 | xy偏差 | 实际开度 | 左/右接触 | 纠偏帧数 | 专家结果 |
|---|---|---|---|---|---|---|
| development_00 | 3.433 s | 46.93 mm | 0.9972 | 无/无 | 286 | 成功 |
| development_01 | 3.367 s | 25.04 mm | 0.9941 | 无/无 | 286 | 成功 |
| development_05 | 3.700 s | 29.53 mm | 0.9734 | 无/无 | 286 | 成功 |

触发需连续3帧满足：至少30tick、尚未闭爪、实际及命令开度>0.75、xy偏差22～130mm、TCP高度25～110mm、物体高度<40mm、左右无接触。完整xyz偏差、控制目标、墙钟触发时间见各 takeover.json 中 trigger、diagnostics 和 trace。xy偏差由TCP与物体坐标计算，原始坐标也保留。

快照保存 mjSTATE_INTEGRATION（含仿真时间、qpos、qvel、act、暖启动、控制等积分状态）、独立qpos/qvel/ctrl、last_target和held_steps。恢复版本与时间步一致，首帧接续模型触发时刻；完整恢复最大误差0，初始速度均非零。现有专家依次重新对准上方、下降、闭爪、抬升、保持，未修改专家算法。

每帧保存动作前 front/wrist（224×224 RGB）、七维实际状态、原仿真时间，以及限速后实际下发动作。metadata保留原场景组、源模型/快照哈希、恢复结果、质量与成功结果。三个片段286帧/段，共858帧；专家接管全部成功。

## 混合数据与训练

- 原数据：/home/nayra/ros2_ws/vla_data/episode1_50，保留原40段训练/10段验证。
- 纠偏数据：/home/nayra/ros2_ws/vla_runs/failure_correction_20261112_01/corrections。
- 混合索引：/home/nayra/ros2_ws/vla_runs/failure_correction_20261112_01/mixed_dataset，原数据与纠偏目录软链接，不复制覆盖原始示范。
- 训练43段、12298帧；验证10段、2860帧。纠偏ID为1000～1002，归属development_00/01/05，全部train。
- 独立test.json在采集前固定，采集禁止使用test场景；混合入口检查测试场景group及精确位置交叉。数据加载器禁止同一group跨训练/验证。
- 从同一旧权重继续，保持原归一化统计、模型、七维动作和真实flow-matching训练目标。
- batch=2，梯度累积2，lr=2e-5，seed=42，600次优化器更新；每个训练样本50%概率来自纠偏帧、50%来自原始训练帧。
- AdamW重新初始化，不是恢复优化器动量。末次抽样验证损失0.027993，只是随机小批验证，不是完整验证集性能，更不能替代闭环成功率。

## 指标口径

- 闭爪前偏差：首次执行动作开度<0.65之前的xy距离；未闭爪为N/A。
- 恢复：偏位触发之后、闭爪之前，实际开度>0.65且xy偏差≤15mm。
- 空抓：已闭爪、实际开度<0.25、左右无接触、物体仍低于40mm且TCP高于60mm。该定义不是所有失败的总称。
- 成功：物体中心高度>75mm且双侧pad接触连续30个控制步。
- 每场景限25秒。两版使用同一个二进制、初始物体位置、seed顺序、成功判据；模型采样seed均42。

## 实际耗时

| 阶段 | 秒 | 计时范围 |
|---|---|---|
| 6个开发场景 | 22.60 | 各场景活动循环累计；未单独记录预热与场景间初始化 |
| 专家恢复与采集 | 34.78 | 采集入口墙钟总计 |
| 600步训练 | 275.16 | 到第600次更新；不含模型加载、末轮验证及权重保存 |
| C++构建 | 48.90 | colcon报告总计 |
| 完整回归 | 5.92 | pytest报告，46项通过 |

| 评测组 | 预热秒 | 场景运行及初始化秒 | 总秒 |
|---|---|---|---|
| before | 40.39 | 37.08 | 77.47 |
| after | 58.79 | 33.96 | 92.75 |
| before_repeat | 26.13 | 62.59 | 88.73 |
| after_repeat | 27.53 | 34.23 | 61.77 |

计时来源为训练日志、采集metadata、colcon、pytest及各report.json；没有测量的启动耗时不填估计值。

## 修改文件与验证

本次相对开工工作区增加/修改：

| 文件（均在packages/episode_vla下） | 作用 |
|---|---|
| CMakeLists.txt | 安装独立vla_failure_rollout入口 |
| src/execution.hpp、src/simulation.cpp | 只增加评测诊断与完整状态导出接口 |
| src/failure_rollout.cpp | 真实模型偏位捕获、固定场景评测、逐帧日志 |
| episode_vla/corrections.py | 完整状态恢复、现有专家接管、显式分组混合 |
| episode_vla/data.py | 支持显式划分，拒绝场景组跨训练/验证 |
| episode_vla/train.py | 继续微调保留统计量，按来源混合采样 |
| episode_vla/failure_experiment.py | 私有模型服务预热、冻结执行器评测与汇总 |
| tests/test_corrections.py | 状态连续性、来源限制与划分隔离回归 |
| evidence/failure_correction_2026-11-12.json | 完整结果、耗时、实现哈希和验证记录 |
| README.md | 补充可选采集与复现说明 |

46项回归全通过，包含恢复后下一物理步一致、非零速度、测试来源拒绝、分组隔离、原有C++/Python衔接及ROS测试。实际样本检查通过，七维动作变化不超过原有限速；旧权重哈希、旧统计、验证ID保持不变，新权重哈希变化。详情见 data_validation.json、tests_full.log、build.log。

Windows文档已同步更新：E:/nyz/project/robot/doc/vla-整体流程.md。原流程文档备份在实验目录vla-flow.before.md，保留原硬件说明。

## 已执行命令与复现

下面命令在WSL执行，使用绝对虚拟环境Python。本轮目录已经存在，采集/混合/训练/评测会拒绝覆盖。重复运行请为输出换新目录；不要删除原结果。

~~~bash
PY=/home/nayra/ros2_ws/.venv-vla/bin/python
RUN=/home/nayra/ros2_ws/vla_runs/failure_correction_20261112_01
BASE=/home/nayra/ros2_ws/vla_runs/smolvla_005/checkpoint
SCENE=/home/nayra/ros2_ws/vla_assets/scene.xml

# 开发场景采集：模型服务需单独终端启动，等待VLA policy ready
$PY -m episode_vla.server --checkpoint "$BASE" --port 8876 --seed 42
# 另一终端：末尾1启用捕获；0为纯策略评测
MUJOCO_GL=egl "$RUN/failure_rollout" "$SCENE" ws://127.0.0.1:8876 \
  "$RUN/development.json" "$RUN/development_capture" 1 25

$PY -m episode_vla.corrections collect --scene "$SCENE" \
  --captures "$RUN/development_capture" --output "$RUN/corrections" \
  --experiment "$RUN/experiment.json"

$PY -m episode_vla.corrections mix \
  --original /home/nayra/ros2_ws/vla_data/episode1_50 \
  --corrections "$RUN/corrections" --base "$BASE" \
  --output "$RUN/mixed_dataset" --test-scenes "$RUN/test.json"

$PY -m episode_vla.train --base "$BASE" --dataset "$RUN/mixed_dataset" \
  --output "$RUN/finetune" --steps 600 --batch-size 2 --accumulate 2 \
  --lr 0.00002 --correction-fraction 0.5 --validate-every 100 --seed 42

# helper自动启动/停止自己的模型服务；训练与评测顺序运行
$PY -m episode_vla.failure_experiment --experiment "$RUN" \
  --checkpoint "$BASE" --output "$RUN/before"
$PY -m episode_vla.failure_experiment --experiment "$RUN" \
  --checkpoint "$RUN/finetune/checkpoint" --output "$RUN/after"
# 第二轮：同样命令，输出分别before_repeat和after_repeat
~~~

构建与测试：

~~~bash
cd /home/nayra/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select episode_vla --cmake-args \
  -DMUJOCO_ROOT=/home/nayra/ros2_ws/.venv-vla/lib/python3.10/site-packages/mujoco
source install/setup.bash
cd src/episode1-ros2-grasp-nyz-/packages/episode_vla
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 EPISODE_VLA_ROS_TEST=1 \
EPISODE_VLA_SCENE=/home/nayra/ros2_ws/vla_assets/scene.xml \
/home/nayra/ros2_ws/.venv-vla/bin/python -m pytest -q tests
~~~

正常ROS launch不会启动纠偏采集。构建会生成vla_failure_rollout，但本轮前后始终使用实验目录中冻结的failure_rollout。若要复现编译，该目录executor_source保留了实际源文件，使用g++ C++17、MuJoCo3.3.7、EGL、PNG、pthread链接；二进制哈希是本轮运行身份。

## 面试可据实描述

“我搭建了失败驱动的数据改进闭环：在真实模型偏离后冻结完整仿真状态，由IK专家从同一位置、速度与控制目标接管，采集同步双相机、状态和实际下发动作；按原场景隔离训练与测试，从固定checkpoint混合续训600步，再用同一C++执行器进行配对评测。第一轮采得3段、858帧有效纠偏示范，46项验证通过。但两轮测试前后均没有抓取成功，新模型多数在闭爪前动作断流，因此我把它作为已完成的数据与实验基础设施，不声称成功率已经提升。”

不能写“纠偏后成功率提升”“实现可靠自主恢复”或把专家3/3当模型成绩。下一轮最有价值的证据是定位执行断流、建立稳定评测，再扩大真实偏位覆盖并加入等量正常示范对照。
