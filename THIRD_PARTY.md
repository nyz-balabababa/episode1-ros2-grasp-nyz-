# 代码来源与依赖边界

- 本项目新增 ROS 2 节点位于 `packages/episode_driver`。
- `include/episode_driver/episode_state_client.hpp` 最初从 Windows 学习项目复制，原路径为 `E:/nyz/project/robot/src/cpp_api 2/include/episode_state_client.hpp`。原封装基于厂商 `episode_app.cpp` 的状态读取命令与 TCP 协议，不是 ROS 2 官方代码。历史快照来源摘要见同目录 `SDK_SOURCE.md`。
- 厂商下载包未发现清楚的许可证文件；项目及厂商代码的发布许可尚未确定，package.xml 暂以 `LicenseRef-Unspecified` 标记。SDK 适配来源与修改范围见下方记录。
- `packages/episode_driver/third_party/nlohmann` 复制自现有 SDK 附带的 nlohmann/json 3.11.3 头文件目录，保留其原有版权及 MIT 许可声明。只依赖头文件，不复制 Windows 构建产物。
- ROS 2 的 rclcpp、sensor_msgs 等通过 package.xml/CMake 声明并使用系统安装，不复制其源码到本仓库。
- 原始 Windows 文件保留，不进行自动双向同步；后续个人 ROS 功能以此 WSL 仓库为主。

- D04 的 demo_six_dof.urdf 为本项目新建教学几何，不来源于厂商，不表示真实机械臂尺寸或校准参数。robot_state_publisher、RViz 通过系统包提供。

## 2026-11-04 SDK 适配改造

原只读封装的 TCP 限时收发移动到 `episode_transport.hpp`，只读 `EpisodeStateClient` 保留原来的读取方法和六数字校验。`SDK_SOURCE.md` 中原快照指纹是历史来源记录，不代表拆分后头文件的当前指纹。

新增 `episode_command_client.hpp` 对照本地厂商 `vendor/episode_app.cpp` 的 `angle_mode`、`servo_gripper`、`emergency_stop` 构造相同的 JSON 命令。新增 `sdk_motion_backend.hpp` 和 ROS 任务管理为项目适配代码；没有复制或运行厂商示例 `main()`，原 Windows 厂商文件未修改。

## 2026-11-05 图像输入依赖

新包 `packages/episode_vision` 使用系统 OpenCV 与 ROS Humble cv_bridge，不复制其源码；依赖在 package.xml/CMakeLists.txt 声明。make_offline_samples.py 生成的简单几何图像/视频只是人工测试素材，不来自真实相机或厂家数据集；source.json 明确记录无标定和深度。
