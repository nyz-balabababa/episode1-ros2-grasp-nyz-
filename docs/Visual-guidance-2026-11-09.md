> 当前硬件接入流程见 [真实 SDK 与手眼采样接入](Hardware-integration-2026-11-10.md)。本文保留早期实现记录；教学入口现为 visual_guidance_sim.launch.py。

# YOLO 检测到 SDK 运动的同一条流程（2026-11-09）

## 本轮实现与边界

沿用相机、yolo_detector.py、Detection2DArray、MoveJoints Action、motion_server.cpp、SdkMotionBackend 和厂家 TCP 帧协议。没有复制一套 YOLO/Action 服务端。新增 visual_guidance.cpp 负责检测选择、像素定位、目标冻结、IK 和 Action 客户端。

当前是运动学/协议仿真：执行目标是本次 launch 自己创建的随机回环 TCP 模拟对端；不连接 Windows localhost:12345，不操作真机。SDK 主服务端仍执行命令确认、实际对端状态轮询、三新样本到位判断、取消/停止及故障锁。模拟对端生成的读回只代表内存关节，不代表设备传感器。

目标是接近手机所在平面上方，不执行夹爪或负压控制，不宣称抓取成功。没有碰撞环境、动力学、实时控制器或认证制动模型；简单关节插值检查不是避障规划。

## 当前运行链

```text
既有真实相机链 / 既有离线 Image 输入
 -> 既有 yolo_detector.py
 -> /vision/detections
 -> visual_guidance::detection_callback
 -> 校验 valid、源时间、坐标系、分辨率、类别与框
 -> 去畸变像素射线 + T_base_camera + 目标平面
 -> 基座目标点 + 接近高度 + 指定工具姿态
 -> 三个新源帧稳定 -> 发布 target_pose（此时不运动）
 -> 用户调用 guidance/move_to_target（冻结一个目标）
 -> URDF/KDL 六维 IK -> FK 回验 -> 关节限位/插值末端高度检查
 -> MoveJoints（SDK 源关节，rad，speed_rad_s=0）
 -> 原 motion_server.cpp -> 原 sdk_motion_backend.hpp
 -> 原 EpisodeCommandClient / TCP
 -> sdk_sim_peer.py（仅内存插值、角度读回、停止）
 -> 原 SDK 后端确认后连续三个新样本到位
 -> Action result -> 最终关节 FK 对照冻结目标
 -> guidance/status = SUCCEEDED
```

订阅回调不直接发送任务；Service 成功表示提交，不能当作任务结束。执行期间更新的框用于下一次候选，不能改变已冻结目标。一次请求对应一次 Action，没有自动重复追踪、重试或解锁。取消前后正常状态继续使用原 SDK 流程；取消成功后的新目标仍可能因原 SDK 本地故障锁而被拒绝。

## 启动：接着原来的 live_yolo

每个终端 source `/opt/ros/humble/setup.bash` 和 `/home/nayra/ros2_ws/install/setup.bash`，并保证 ROS_DOMAIN_ID / ROS_LOCALHOST_ONLY 一致。

```bash
ros2 launch episode_vision live_yolo.launch.py guidance:=true robot_view:=true
```

`guidance=false` 保留原本只检测和显示的行为。`robot_view=true` 额外打开教学机器人 RViz；它订阅 SDK 读回经模型映射后的关节状态，使用独立命名空间下的 TF。实际 YOLO 只显示手机类别，置信度不足、目标超出配置工作区或求不出 IK 都拒绝运动。

若相机和 YOLO 已在运行，只启动后续环节，不再次打开相机：

```bash
ros2 launch episode_vision visual_guidance.launch.py robot_view:=true
```

先查看状态；达到 TARGET_READY 后显式提交一次：

```bash
ros2 topic echo /vision/guidance/status
ros2 service call /vision/guidance/move_to_target std_srvs/srv/Trigger "{}"
ros2 service call /vision/guidance/cancel std_srvs/srv/Trigger "{}"
```

最后一条是取消入口，只在需要取消时调用。关闭原 YOLO 窗口或 Ctrl+C 结束组合启动。此版不提供硬件执行模式；把 execution_target 改成 sdk_hardware 会在启动时拒绝。

无摄像头时，可沿用 offline_input.launch.py 和 yolo.launch.py，给定一张实际图像；图像尺寸必须匹配配置，frame_id 指定 camera_color_optical_frame。离线图像所属内参/外参仅按教学设定解释，不能据此声称真实空间定位。

## 参数文件：更换数据，不重写计算流程

`packages/episode_vision/config/visual_guidance_teaching.json` 明确为 synthetic_teaching_not_handeye_measurement，physical_validated=false。内参、外参、平面、姿态和工作空间全部是教学数据，并没有将原 v2 候选冒充已经通过物理验证。

- camera_matrix / distortion：当前图像分辨率下的内参与畸变。
- T_base_camera：从相机光学坐标转基座，4x4 行主序，平移单位 m。
- target_plane_base：基座系平面 nx*x+ny*y+nz*z+d=0；默认 z=0.30m。它表示候选接触点所在的物体表面，不能把桌面和手机上表面混为同一高度。
- approach_height_m：沿平面法线的接近距离，默认 0.05m。
- tool_rotation_base：指定末端姿态；当前并未从 YOLO 估计物体姿态。
- model_from_sdk_scale / offset：q_model = scale * q_sdk + offset，提交 Action 时做逆映射。SDK 源关节状态按 joint1..joint6 排列；与旧显示 mapper 职责分开，旧 mapper 仍不负责下发控制。
- robot_model_file：启动参数选择 URDF，默认既有 demo_six_dof.urdf；真实机器人不得使用它代替已核实的运动学。

当前教学假设下，图像中心 (320,240) 对应基座物体点 (0.25,0,0.30)m，工具接近点为 (0.25,0,0.35)m。矩阵旋转与坐标方向、射线交点都经过检查，不直接把像素值塞成六个关节角。

以后可用 `prepare_visual_geometry.py` 装配本项目现有内参和手眼候选输出：

```bash
ros2 run episode_vision prepare_visual_geometry.py \
  --template <已核实平面、工具姿态及映射的配置.json> \
  --intrinsics <内参结果.json> --extrinsics <手眼结果.json> \
  --output <新的视觉配置.json>
ros2 launch episode_vision visual_guidance.launch.py geometry_file:=<新的视觉配置.json>
```

工具检查单位、坐标系、内参、刚体变换，拒绝覆盖文件，并保留候选/来源状态；不会把局部标定通过提升成系统实测通过。

只换外参可替换“相机到基座转换的数据”；若要转真机执行，还必须核实真实 URDF/FK/IK、源关节映射、TCP/工具偏置、目标表面、实际限位和路径。这些通过配置接口承接，但不是一组外参能够替代的内容。此轮仍只允许 SDK 模拟执行，未开放硬件自动运动。

## 阅读顺序

1. 已读 yolo_detector.py：重点对照 output.publish(array)。
2. visual_guidance.cpp：构造函数 -> detection_callback -> move -> Action 三个回调 -> joint_callback/tick。
3. visual_geometry.hpp：VisualGeometry 配置 -> pixel_to_base -> approach -> VisualKinematics::ik/fk。
4. 回到已经读过的 motion_server.cpp：handle_goal -> handle_accepted -> execute_sdk_step，无需再学一套服务端。
5. sdk_sim_peer.py：只用于理解本轮由谁执行目标和产生读回。
6. visual_guidance.launch.py：如何组合原 SDK 节点和本地模拟对端；live_yolo.launch.py 只增加可选 include。

现有 SDK/相机源码、用户注释、真实只读配置没有因本轮而改写。VLA 不属于本轮功能。

## 验证说明

数学与 ROS 集成结果见 results/visual-guidance/。集成回归一部分直接注入明确标记的检测消息；另一部分从 Image 开始，只替换神经网络预测器，仍运行原 YOLO 订阅、worker、定时器、框归一化和消息发布，再走完整运动链。后者属于确定性接口/调度验证，不能写成真实模型检出手机或真机视觉控制成功。

真实权重推理和相机的已有记录仍适用各自范围；本轮没有自动打开摄像头、采集现场图像或驱动真实机械臂。

适合简历的真实表述：实现 ROS 2 视觉引导链，串联二维检测、标定配置、平面定位、KDL 逆运动学与 SDK Action 控制，并通过本地 TCP 协议/运动学仿真验证闭环。不要写“完成高精度真机自主抓取”。

本轮最终结果：构建通过，CTest 10/10 组通过（24 个 pytest 用例和 1 个原生数学测试），无跳过、失败或错误；测试进程均已退出。组合启动参数检查通过。RViz 窗口和本轮真实手机识别到运动未做现场验证。

复现离线检查（不打开摄像头、不连接真机）：

```bash
cd /home/nayra/ros2_ws
ROS_DOMAIN_ID=185 ROS_LOCALHOST_ONLY=1 colcon test --executor sequential \
  --packages-select episode_vision --event-handlers console_direct+ \
  --return-code-on-test-failure --ctest-args -j1
```
