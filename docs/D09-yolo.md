# D09：本地 YOLO11 手机检测

当前功能：订阅 ROS Image，在本机执行 yolo11s 推理，发布二维检测框与带框图像。默认只检测 COCO `cell phone`（67）。不发送机器人命令、不计算深度、不自动录制。本次按用户要求不提交或上传仓库。

## 本地文件

- 权重：`/home/nayra/ros2_ws/models/yolo11s.pt`，从 Ultralytics 官方 assets v8.3.0 下载，约 19.3MB。
- SHA256：`85a76fe86dd8afe384648546b56a7a78580c7cb7b404fc595f97969322d502d5`。
- 来源元数据：同目录 yolo11s.source.json。权重在源码仓库外，不进入 Git。
- 推理 Python：`/home/nayra/ros2_ws/.venv-yolo/bin/python`，system-site-packages 可访问系统 ROS。
- 依赖：PyTorch 2.9.1/torchvision 0.24.1 官方 cu128，Ultralytics 8.4.202，NumPy 1.26.4、OpenCV Python 4.11.0.86。NumPy 保持 1.x 以兼容 Humble cv_bridge。

## 运行

在 WSL 前台终端执行，不需要手动激活 venv（launch 会选择推理 Python）：

```bash
source /opt/ros/humble/setup.bash
source /home/nayra/ros2_ws/install/setup.bash
ros2 launch episode_vision live_yolo.launch.py
```

这会启动原真实相机采集链、检测节点和带框图像窗口。相机依旧精确选择 Astra Pro HD Camera，不会使用内置摄像头。必须保持该终端运行；关闭带框窗口或 Ctrl+C 结束这次链路并释放相机。若相机已由另一个 launch 打开，不再运行 live_yolo：

```bash
ros2 launch episode_vision yolo.launch.py
```

独立节点也可订阅已有离线回放，检测数据仍只属于该离线素材，不是真实抓取验证。`device:=cpu` 显式用 CPU，默认 auto 在 CUDA 可用时选 0。空类别列表 `class_ids:="[]"` 检测全部 COCO 类别；默认 `[67]` 不显示人等其他类别。可修改 confidence、iou、imgsz（32 的倍数）、max_frame_age_s 等启动参数。不是运行中动态调参。

## 输出及含义

- `/vision/detections`，episode_interfaces/msg/Detection2DArray：对应原图 header、图像尺寸、结果 valid/status、推理耗时与框数组。
- 单框包含 class_id/class_name、confidence、原图 xyxy 和 center_u/center_v，单位为像素。Ultralytics 已把模型缩放/letterbox 的结果恢复到原图，不重复做一次缩放变换。
- valid=true 且空数组：该帧成功执行检测但未检出所选类别；valid=false：输入过期、推理错误或结果不可用。后续订阅者不能保留上一次框当成当前目标。
- `/vision/detections/image`，sensor_msgs/Image：带框画面，保留源帧的时间戳/frame_id。
- `/vision/detection_status`：保留最近状态，方便晚订阅者查看 WAITING/READY/ERROR/STALE。rqt 可能保留最后一张图片，画面未消失不代表输入仍在更新。

## 谁触发谁

```text
图像消息 → image_callback：替换最新一帧
定时器 → timer_callback：收取已完成结果、验证时效、发布框和带框图
       → 仅提交尚未处理的最新帧
worker → infer：cv_bridge 转图像 → model.predict → 原图像素框 → 画框
```

单 worker 同时只做一次推理，不为每个输入帧排队。主线程独占 ROS 发布，worker 不回复 ROS 或调用运动服务。默认同时检查原图时间戳与接收后的单调时钟时效；原图时钟不兼容时拒绝，不能仅以刚收到旧帧就当新图。过期结果丢弃；输入停止后发布无效结果，不重发旧检测框。首轮 GPU 初始化可能较慢，第一帧因超时被丢弃时会继续处理新帧，不自动下载或更换权重。

## 阅读顺序

1. launch/live_yolo.launch.py：组合谁启动谁；再看 launch/yolo.launch.py 如何选择 venv 和参数。
2. scripts/yolo_detector.py：main → 构造函数 → image_callback → timer_callback → infer → normalized_boxes。
3. packages/episode_interfaces/msg/Detection2DArray.msg 与 Detection2D.msg：确认输出是像素框，未包含三维/控制目标。
4. 推理层使用官方 Python API，ROS 相机节点仍为 C++；无需现在深入 PyTorch/CUDA 底层。

标定路线见 [Handeye-eye-to-hand.md](Handeye-eye-to-hand.md)。

## 安装复现

只在需要重新配置依赖时运行，普通启动不需要每次安装：

```bash
python3 -m venv --system-site-packages /home/nayra/ros2_ws/.venv-yolo
/home/nayra/ros2_ws/.venv-yolo/bin/python -m pip install torch==2.9.1 torchvision==0.24.1 --index-url https://download.pytorch.org/whl/cu128
/home/nayra/ros2_ws/.venv-yolo/bin/python -m pip install -r /home/nayra/ros2_ws/src/episode1-ros2-grasp-nyz-/packages/episode_vision/config/yolo_requirements.txt
```

构建新增消息及包：`colcon build --executor sequential --packages-up-to episode_vision episode_description`。不需要把模型复制进源码或改 motion_server。

## 本轮验证边界（2026-11-06）

权重下载/哈希、CUDA sm_120 运算、真实模型 GPU 推理、编译和消息调度回归均通过，pip check 无依赖缺失。真实相机链已收到有效结果与带框图像消息，原图/结果/带框图的 header 对应；最初一段有效结果未检出手机，推理平均约 18ms，不把空结果说成手机识别成功。

实测日志发现检测框被裁到右/下边缘时坐标可能为 int，已修复为浮点并新增边缘框消息构造回归，通过。用户随后用 Esc 停止界面操作并关闭显示窗口，采集/检测进程已退出；修复后最终手机框的实机显示尚未完成确认。下次直接运行上述 live_yolo 入口继续，不需重新下载模型或安装依赖。本次未进行手眼标定或机器人运动，未提交/上传仓库。
