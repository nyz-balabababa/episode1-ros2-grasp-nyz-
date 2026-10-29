# 代码来源与依赖边界

- 本项目新增 ROS 2 节点位于 `packages/episode_driver`。
- `include/episode_driver/episode_state_client.hpp` 是从 Windows 学习项目复制的只读客户端快照，原路径为 `E:/nyz/project/robot/src/cpp_api 2/include/episode_state_client.hpp`。原封装基于厂商 `episode_app.cpp` 的状态读取命令与 TCP 协议，不是独立重写的厂商 SDK，也不是 ROS 2 官方代码。快照来源摘要见同目录 `SDK_SOURCE.md`。
- 厂商下载包未发现清楚的许可证文件；项目及厂商代码的发布许可尚未确定，package.xml 暂以 `LicenseRef-Unspecified` 标记。尚未自动提交或上传这些文件。
- `packages/episode_driver/third_party/nlohmann` 复制自现有 SDK 附带的 nlohmann/json 3.11.3 头文件目录，保留其原有版权及 MIT 许可声明。只依赖头文件，不复制 Windows 构建产物。
- ROS 2 的 rclcpp、sensor_msgs 等通过 package.xml/CMake 声明并使用系统安装，不复制其源码到本仓库。
- 原始 Windows 文件保留，不进行自动双向同步；后续个人 ROS 功能以此 WSL 仓库为主。

- D04 的 demo_six_dof.urdf 为本项目新建教学几何，不来源于厂商，不表示真实机械臂尺寸或校准参数。robot_state_publisher、RViz 通过系统包提供。
