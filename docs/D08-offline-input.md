# D08：离线图像输入与源码阅读路线

日期：2026-11-05。当前没有摄像头，因此先实现文件回放输入；不是实际相机采集验收，不生成深度或内参，不开始 D09 识别，也不发送机器人命令。本页是学习与运行入口，不是每日总结或评分。

## 1. 这部分在项目中做什么

给后续目标识别提供标准 ROS 图像消息。当前用本地图片/视频替代尚未接入的相机，替代的是输入来源，不是伪造真实传感器数据。

```text
用户启动 offline_input.launch.py
  → 创建 OfflineImagePublisher 节点
  → 构造函数读取并检查启动参数
  → open_source 打开本地文件
  → 注册定时器
每次定时器到期
  → timer_callback 获取一帧
  → cv_bridge::CvImage 转成 sensor_msgs/Image
  → 发布 camera/color/image_raw
  → 发布 image_source 来源/状态说明
未来 D09 收到图像消息时
  → 才触发目标识别回调（本轮尚未实现）
```

不经过 motion_server，不调用运动 Action 或夹爪 Service。相机学习可以独立于真实机械臂联调推进。

## 2. 先看哪些文件

主仓库：`/home/nayra/ros2_ws/src/episode1-ros2-grasp-nyz-`。

| 顺序 | 文件 | 这轮看哪里 | 读到什么程度 |
|---|---|---|---|
| 1 | `packages/episode_vision/src/offline_image_publisher.cpp` | main → 构造函数 | 谁创建节点，谁读取参数，定时器何时注册；注册不是立即执行 |
| 2 | 同一 C++ 文件 | open_source | 图片加载一次，视频打开并验证第一帧；不打开摄像头或网络流 |
| 3 | 同一 C++ 文件 | timer_callback | 图片/视频如何取帧、怎样填 header、怎样转消息并发布；先顺图片正常链 |
| 4 | 同一 C++ 文件 | publish_source_info、stop_playback | 来源说明、视频结束和失败；本轮 return 与停止定时器的区别 |
| 5 | `packages/episode_vision/launch/offline_input.launch.py` | generate_launch_description | 终端参数如何进入 C++ 节点；本文件不会处理像素 |
| 6 | `packages/episode_vision/config/offline_input.yaml` | 参数样例 | 与直接 ros2 run 的 --params-file 配合；input_path 需要填写 |

`packages/episode_vision/scripts/make_offline_samples.py` 是生成练习素材的工具，先会运行即可，不要求现在学习 Python 图像绘制。`packages/episode_vision/test/test_offline_input.py` 是开发检查，CMakeLists.txt 和测试框架可以暂缓。

必要语法结合当前问题补：cv::Mat 是图像容器，Image 是 ROS 消息；cv_bridge 在两者之间转换；智能指针、成员函数回调、定时器与 SDK 节点里学过的形式相同。不需要一次通读 OpenCV 底层。

## 3. 输入输出契约

默认命名空间为 /vision：

| 项目 | 当前约定 |
|---|---|
| 图像话题 | /vision/camera/color/image_raw，sensor_msgs/msg/Image |
| 图像编码 | bgr8，三个 8 位通道；顺序 B、G、R |
| 图像 QoS | SensorDataQoS / best_effort；订阅者需要兼容 |
| 来源话题 | /vision/image_source，std_msgs/msg/String；transient_local 保留最近一条 |
| 时间戳 | 回放发布时刻；不是照片/视频原始拍摄时刻，不能作为设备真实新鲜度证明 |
| frame_id | offline_camera_optical_frame；只是名称，没有建立或标定相机到机械臂的 TF |
| 深度/CameraInfo | 不发布，不填虚构内参或深度；三维定位条件尚未具备 |

图片每轮重复回放同一内容，但会明确标注离线来源和已发布帧数。不能把这种“持续有消息”当作相机在线，也不能把它接入机器人状态监控后宣称真机健康。

参数在启动时读取并声明为只读：input_path 必填；source_type 为 image 或 video；publish_rate_hz 默认 5.0，范围 [0.1,60]；loop 默认 false，仅控制视频结束后是否重播；image_topic、frame_id、namespace 可配置。

视频按配置的回放频率逐帧读取，不宣称还原原视频拍摄时间或速度。read=false 时不能可靠区分 EOF 与解码中断，所以来源报告使用 END 并说明原因，不伪装成完美读完全部原始内容。loop=true 时显式重新打开文件，并增加 loop_count。

## 4. 在 WSL 运行

以下命令全部在 WSL Ubuntu-22.04 执行，代码只在 WSL 主仓库。新终端先 source，再生成素材或启动。

构建：

```bash
source /opt/ros/humble/setup.bash
cd /home/nayra/ros2_ws
MAKEFLAGS="-j2 -l2" colcon build --executor sequential --packages-up-to episode_description episode_vision
source install/setup.bash
```

这会构建新的图像包和现有 SDK 相关包，不启动任何设备。当前已检测到 OpenCV 4.5.4 和 Humble cv_bridge；换机器时按 package.xml 用 rosdep 核对依赖。

先生成一张带红色/绿色方块的人工图和一个移动红色方块视频：

```bash
ros2 run episode_vision make_offline_samples.py --output-dir /tmp/episode_d08_samples
```

它同时保存 source.json，明确记录素材是人工几何图，不是真实相机样本。已有同名素材不会覆盖；重复生成时选择另一个目录，或者不传 --output-dir 自动使用新的临时目录。下面路径需要与实际生成目录一致。

终端一，图片输入：

```bash
ros2 launch episode_vision offline_input.launch.py input_path:=/tmp/episode_d08_samples/scene.png
```

终端二先 source 系统与工作空间环境，再查看来源和图像消息头/尺寸：

```bash
ros2 topic echo /vision/image_source --once --qos-durability transient_local
ros2 topic echo /vision/camera/color/image_raw --once --no-arr --qos-reliability best_effort
```

如已安装 rqt_image_view，可以运行该工具选择图像话题查看画面；显示问题与消息是否正常发布分别核对。人工图尺寸为 320×240，编码 bgr8，应看见红色和绿色矩形，没有检测框或识别结果。

停止图片节点后，改为有限视频回放：

```bash
ros2 launch episode_vision offline_input.launch.py input_path:=/tmp/episode_d08_samples/scene.avi source_type:=video
```

默认视频发布 15 帧后，下一次读不到帧时取消回放定时器，来源状态变成 END；节点保留，便于查看最终状态。需要循环时显式加 loop:=true。按 Ctrl+C 才退出节点。

也可不使用 launch，直接运行 C++ 节点并设置相同参数：

```bash
ros2 run episode_vision offline_image_publisher --ros-args -r __ns:=/vision -p input_path:=/tmp/episode_d08_samples/scene.png
```

## 5. 错误处理与学习范围

- 启动时路径不存在、不是普通文件、图片损坏、视频首帧无法解码、参数非法：打印原因并以退出码 2 结束，不静默换数据源。
- 播放中异常或视频无法重开：停止定时器，发布 ERROR，不重复旧帧掩盖问题。
- 图片正常回放的一次 return/函数到末尾只结束本轮；stop_playback 中 cancel() 才停止后续回放定时器。它与机械臂任务成功、失败没有关系。
- 当前只要求能串起图片正常链、定位视频结束分支，并说明回放时间与真实采样时间的区别。不要求背所有 OpenCV 类型或测试条件。

开发测试：

```bash
cd /home/nayra/ros2_ws
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=178 colcon test --packages-select episode_vision --event-handlers console_direct+
colcon test-result --test-result-base build/episode_vision --verbose
```

测试使用临时人工素材，覆盖像素/尺寸/编码、来源标记、有限视频停止、循环、晚订阅来源状态和非法启动参数；不构成实际相机、真实数据识别或三维精度验收。

## 6. 与后续 D09 和真实摄像头的衔接

2026-11-06 补充：现已接通 Astra Pro UVC 真实彩色采集，独立入口和实测范围见 [D08-live-camera.md](D08-live-camera.md)。本页所述离线节点与协议不变，下文原计划中的真实彩色输入已由新入口实现；深度、内参及标定仍待办。

D09 将另建识别节点，订阅可配置图像话题，输出目标有效标记、像素区域和中心。当前没有提前实现识别，也不将像素坐标送入六关节目标。

相机到手后启动其正式驱动，D09 改订真实彩色话题并匹配 QoS，再核对实际编码、内参、深度对齐与时间。无需把摄像头分支塞回当前离线节点，也无需修改 SDK 主服务端的正常链。D08 真实采集、D10 三维定位和 D11 标定仍保持待办，不因离线回放通过自动记为完成。
