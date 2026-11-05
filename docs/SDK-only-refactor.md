# SDK 主链拆分与 D08 离线输入记录

日期：2026-11-05，北京时间。操作者：助手；以下是源码改动和离线开发验证，不是用户理解评分或真机验收。所有源码、文档与新增文件只写在 WSL 主仓库，没有创建 Windows 阅读副本或备份。

## 改动范围

- motion_server.cpp 只包含 SDK 任务管理，移除模拟对象、位置推进、模拟连接/卡住服务及运行时模式分支；保留 execute_step → execute_sdk_step 和原 Action/Service 名称。
- 模拟逻辑与对应学习注释迁入 motion_server_sim.cpp；状态源拆为 SDK 主 state_publisher.cpp 与独立 state_publisher_sim.cpp。
- 主客户端 move_joints.py 显式要求六关节目标和速度比例；模拟客户端为 move_joints_sim.py。主客户端不再沿用模拟默认目标。
- SDK 主启动仍为 sdk_motion.launch.py，默认只读；旧 motion_demo/reliability_demo 名称改为 SDK 别名。模拟启动全部显式用 sim_display/sim_motion/sim_reliability。
- 固定模拟演示迁入 sim_baseline_demo.py；旧 baseline_demo.py 只提示新入口后退出，不发送命令。
- 状态监控默认 SDK 来源，独立模拟启动显式指定模拟来源；公共关节映射、URDF/TF 与接口字段保持兼容。
- 用户 SDK 后端头文件的既有学习注释保留；本轮只清理其尾随空白，没有重写后台协议或停止判据。受影响函数的说明与迁移一并调整。
- 新增 episode_vision C++ 包：本地图片/视频 → bgr8 Image，并发布离线来源说明。支持固定回放频率、有限播放和显式循环；不发布 CameraInfo、深度或机器人命令。
- 新增人工几何素材生成工具及 D08 集成测试；素材默认写 /tmp，不把测试图说成真实采集数据。D09 识别尚未实现。

## 本轮验证结果

| 检查 | 结果 | 范围 |
|---|---|---|
| 最终工作空间构建 | 四个包成功，无编译 warning/error | episode_interfaces、episode_driver、episode_description、episode_vision |
| 既有 C++ 组件与教学模型检查 | 通过，零失败 | colcon test，驱动报告含包装共 17 项，模型含包装共 5 项；不将包装项当独立业务用例 |
| SDK 配置拒绝 | 8 组通过 | 缺失限位、非法单位/确认策略/端口/超时/比例/容差、SDK 主程序拒绝 backend=sim |
| SDK 本地 TCP 对端集成 | 14 组通过 | 默认只读、单次目标、反馈、夹爪、取消、超时、丢响应、断连、非法数据、停止失败、故障确认恢复与安装客户端 |
| 独立模拟运动、可靠性及固定演示 | 通过 | 正常、非法目标、忙碌、取消、故障、卡住、断连/恢复、不重跑、六步流程与报告保护 |
| 独立只读与状态桥接 | 通过 | 回环分片 TCP、单位转换、坏响应不造假、恢复、非法参数、SDK 桥接保留时间戳并丢弃失效缓存 |
| 健康监控与模拟 TF | 通过 | WAITING/READY/STALE/INVALID、重复样本不保鲜；两种关节映射情景的完整 TF |
| D08 图像集成测试 | 通过 | 实际安装 launch、像素/尺寸/bgr8、回放时刻、来源边界、视频结束无旧帧、循环、晚订阅最终状态、6 种启动拒绝 |
| 启动参数检查 | 通过 | SDK 旧名别名默认 SDK，D08 input_path 必填 |

D08 由 1 个集成测试组织上述多场景，colcon 报告含包装共 2 项，不扩大解释成真实摄像头测试。

## 日志与复现

本轮日志位于 WSL：/tmp/episode-sdk-split-build.log、/tmp/episode-sdk-d08-build.log、/tmp/episode-sdk-split-sdk.log、/tmp/episode-sdk-split-sdk/、/tmp/episode-sdk-split-baseline.log、/tmp/episode-sdk-d08-tests.log。/tmp 日志可能随清理消失，仓库保留本页结果、测试源码与复现命令。

构建与基础测试：

```bash
source /opt/ros/humble/setup.bash
cd /home/nayra/ros2_ws
MAKEFLAGS="-j2 -l2" colcon build --executor sequential --packages-up-to episode_description episode_vision
source install/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=178 colcon test --packages-select episode_driver episode_description episode_vision --event-handlers console_direct+
colcon test-result --verbose
```

SDK 脚本位于 packages/episode_driver/test/sdk_config_smoke.py 与 sdk_smoke.py；它们只使用自己创建的随机本地 TCP 对端。模拟脚本已改用 sim_ 启动入口。原状态烟测 offline_smoke.py 使用独立 state_publisher_sim 检查 fake，使用主 state_publisher 检查真实协议回环读取，不把两者混进一个运行实例。

## 未验收项与阅读入口

SDK 只读默认与实际限位等写入条件保持。尚未连接真实 Windows 上位机或机械臂，未验收实际停止与夹爪行为；教学 URDF/映射仍需实际标定。没有接入相机、真实图像、内参、深度或视觉抓取。离线图像时间戳是发布时刻，不是真实采样时刻；视频 END 不承诺能区分所有 EOF 与解码失败。

SDK 阅读见 docs/SDK-integration.md；D08 阅读见 docs/D08-offline-input.md，先看 C++ 的 main、构造函数、open_source、timer_callback。开发通过与用户 D06/D07 掌握情况分别记录，不自动评分或归档日终总结。
