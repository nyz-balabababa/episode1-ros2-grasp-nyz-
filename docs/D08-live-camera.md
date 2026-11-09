# D08：Astra Pro 真实彩色采集与显示

更新：2026-11-06（北京时间）。当前接通真实彩色图像；保留独立离线回放。不包含 YOLO、三维定位、标定或机械臂动作。

## 当前连接与验证范围

Windows 枚举到 `Astra Pro HD Camera`，彩色接口 `2bc5:0501`，DirectShow 索引当时为 1。代码每次按名称与 USB ID 重新选择，不硬编码索引、不默认选择内置相机。另一个接口 `2bc5:0403` 在 Windows 显示 Code 10，本轮没有修改其驱动，也没有把彩色通过说成深度通过。

这台电脑使用 Windows + WSL NAT，尚未配置 usbipd。为只在 WSL 维护源码、利用已有 Windows OpenCV，本轮先使用 UVC 彩色采集桥；没有安装 Windows 驱动或转发服务，没有复制源码到 Windows，不需要启动上位机。未来若转用原生 Linux/USB 转发或厂家 RGB-D 驱动，可发布同样的 Image 接口，不能把本彩色桥当完整 Orbbec 深度驱动。

```text
USB 相机（彩色 UVC）
→ Windows Python 执行 WSL 提供的采集源码，持续读取真实帧
→ WSL windows_camera_bridge.py：只保留最新一帧，回环端口 12348
→ C++ LiveCameraPublisher：后台有期限请求，定时器收取新帧
→ /vision/camera/color/image_raw
→ rqt_image_view 显示
```

没有调用 move_joints、set_gripper 或任何机械臂 SDK。图像默认仅在内存/话题流转，不保存照片、MP4 或 rosbag。

## 启动与关闭

在 VS Code 的 WSL 终端执行：

```bash
source /opt/ros/humble/setup.bash
cd /home/nayra/ros2_ws
MAKEFLAGS="-j2 -l2" colcon build --executor sequential --packages-select episode_vision
source install/setup.bash
ros2 launch episode_vision live_camera.launch.py
```

前两条 source 提供 ROS 与当前工作空间环境；build 构建/安装本图像包；launch 启动采集桥、C++ 节点和 rqt 图像窗口。默认请求 640×480、采集 15Hz、发布 10Hz；实际值应以读回和测量为准。端口冲突时修改 bridge_port；不要同时在同一命名空间启动离线与真实图像发布者。

当前终端必须保持 launch 前台运行。不能使用一次性 WSL 命令启动后立即退出、期待 Windows 互操作子进程永久留在后台；初次这种留窗方法曾造成采集停止，已改为前台启动并复测。用户正常运行上面的 launch 不需要手动创建后台进程。

关闭 rqt 窗口，或者在启动终端按 Ctrl+C，会结束本次图像链并释放相机。只采集不显示可加 `view:=false`，此时在启动终端 Ctrl+C 停止。Windows 原生相机程序同时占用设备时可能打开失败，代码不会换用内置摄像头。

另一 WSL 终端（同样 source 环境）可以查看：

```bash
ros2 topic echo /vision/image_source --once --qos-durability transient_local
ros2 topic hz /vision/camera/color/image_raw
```

若手动查看画面：运行 `ros2 run rqt_image_view rqt_image_view` 后选择 `/vision/camera/color/image_raw`；不需自己写前端。窗口初始尺寸沿用 rqt 本机偏好，可手动拉大。

## 现在按什么顺序读

1. `packages/episode_vision/launch/live_camera.launch.py`：谁启动采集桥、C++ 节点、显示工具；它们通过端口和话题相连，不是 C++ 主动调用显示窗口。
2. `packages/episode_vision/src/live_camera_publisher.cpp`：先读 main → 构造函数 → timer_callback → publish_info。这是与已读 offline_image_publisher.cpp 对应的主链。区别是图像来自后台真实取帧，而不是本地文件。
3. 同一文件的 receive_frame/wait_socket/receive_exact 是传输辅助：按需理解“有限等待、完整帧、校验长度”，第一遍不必逐行钻 POSIX socket。
4. `scripts/windows_camera_bridge.py` 与 `scripts/windows_camera_capture.py`：前者管理采集进程和单帧缓存；后者准确选择设备、读取彩色帧。属于跨 Windows/WSL 适配，先知道职责即可。

每轮 timer_callback 返回不等于相机采集结束；定时器持续收取 future，新序号才发布。采集线程和 C++ 请求线程不会直接替 ROS 定时器发布消息。

## 图像和来源的含义

- Image：`bgr8`，frame_id=`camera_color_optical_frame`，图像 QoS 为 SensorDataQoS/best_effort。
- Image.header.stamp 保留 Windows 主机 camera.read 完成后的系统时间，不改写成每次发布的 now()；它不是硬件曝光时间，也不代表已经完成两机/设备时钟标定。
- image_source：transient_local 最近一条，区分 LIVE、WAITING、STREAMING、ERROR、STALE。采集失败不重复旧帧、不回放离线文件。重复序号不会再次发布，长时间没有新帧报告过期。
- rqt 可能保留最后一张画面；画面停住时应同时检查来源状态，不把屏幕上仍有图当成仍在采集。
- 不发布深度、CameraInfo 或相机到机械臂的 TF；未配置内参、深度配准或手眼标定。此时只适合图像显示和后续二维检测，不可直接推导机器人抓取坐标。

## 实测与回归

实际报告：`results/camera-live/2026-11-06.json`。前台启动方式下订阅到 300 帧真实图像，640×480、bgr8，最近 50 帧短时约 9.4Hz，时间戳严格递增。rqt 已看到真实彩色场景；报告只保存元数据，没有相机图片或视频。短时频率不是长期稳定性或性能上限。

新增隔离回归 `test/test_live_input.py` 使用随机本地假帧端口验证分片读取、像素/编码/源时间戳、重复帧和过期抑制、断流、超限元数据与恢复。它不连接真实相机。已有离线图像/视频测试同时通过。

## 后续 YOLO 选择（本轮未接入）

目标是手机，可先用官方 COCO 预训练检测权重 `yolo11s.pt`，类别 `cell phone`（零起始类别号 67）。本机识别到 RTX 5060 Laptop GPU，约 8GB 显存；选择 small 作为初始方案，实际速度和手机识别效果仍需后续测量。当前不下载权重、不安装推理栈、不编写 YOLO 或识别后的机器人代码。

手机尺寸、桌面俯视角度、背面朝上、遮挡与光照可能影响效果；先用真实画面验证，必要时再补数据微调。权重输出的类别框和像素中心不是机械臂可直接执行的六关节目标。

依据：[YOLO11 官方模型说明](https://docs.ultralytics.com/models/yolo11/)、[COCO 官方实现类别表](https://github.com/ultralytics/ultralytics/blob/main/ultralytics/cfg/datasets/coco.yaml)、[DirectShow 设备选择](https://learn.microsoft.com/en-us/windows/win32/directshow/selecting-a-capture-device)。


2026-11-07 相机稳定性更新：新增最新帧采集、有限断流恢复，以及保留原始时间的 RGB2 跨时钟域转换。现用时间语义与实测边界见 [相机稳定性记录](Camera-stability-2026-11-07.md)。早期原始 Windows 时间戳和帧率记录保留作历史结果。
