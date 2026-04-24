# FishBot 移植说明

这份说明只回答一件事：把当前毕业设计项目迁到鱼香 ROS FishBot 二驱车上，哪些部分直接沿用官方教程，哪些部分继续用你自己的代码。

## 1. 先定边界

你现在的项目主链是：

`相机 -> 车道检测/环境检测 -> 行为控制 -> /cmd_vel`

FishBot 官方教程已经帮你解决的是底盘和基础传感器接入，不需要你再重复造一层底盘协议。

在你已经跑通 `micro-ROS` 的前提下，建议按下面的边界迁移：

- FishBot 官方侧负责：`/cmd_vel` 底盘执行、`/odom`、`/imu`、`/scan`
- 你的项目侧负责：`/camera/image_raw`、车道检测、YOLO 环境识别、行为控制
- 两边的唯一核心控制接口保持为：`/cmd_vel`

这也是当前 `ros2_ws_fishbot` 的默认设计。

## 2. 对照官方接口

根据鱼香 ROS FishBot 教程和配套帖子，二驱 FishBot 的常见 ROS 2 接口是：

- 底盘控制输入：`/cmd_vel`
- 里程计输出：`/odom`
- IMU 输出：`/imu`
- 雷达输出：`/scan`
- `micro_ros_agent` 默认示例端口常见为 `udp4 --port 8888`

当前工作区环境变量也已经按这个约定预置在：

- [/project/ros2_ws_fishbot/.env.smart_car](/project/ros2_ws_fishbot/.env.smart_car)

如果你的真机实际 topic 名不同，只改这里，不要去硬改算法节点源码。

## 3. 你这个项目怎么迁

最小迁移方案不是改算法，而是把输入输出从仿真替换为 FishBot 真机接口。

### 3.1 底盘部分

不要再走仿真工作区 `ros2_ws` 的 Gazebo 链路。

直接切到 FishBot 工作区：

```bash
cd /project/ros2_ws_fishbot
source /opt/ros/humble/setup.bash
source .env.smart_car
colcon build
source install/setup.bash
```

启动 `micro_ros_agent`：

```bash
ros2 run micro_ros_agent micro_ros_agent \
  ${SMART_CAR_MICROROS_TRANSPORT} \
  --port ${SMART_CAR_MICROROS_PORT}
```

如果提示 `Package 'micro_ros_agent' not found`，不要继续排查端口，先确认当前工作区已经构建。`micro_ros_agent` 和 `micro_ros_msgs` 现在已经并入本工作区：

```bash
cd /project/ros2_ws_fishbot
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

另外，`--port ${SMART_CAR_MICROROS_PORT}` 不能单独敲到下一行；不加续行反斜杠时，shell 会把它当成新命令，报 `--port: command not found`。

先确认官方底盘链路是通的：

```bash
ros2 topic echo ${SMART_CAR_ODOM_TOPIC} --once
ros2 topic echo ${SMART_CAR_IMU_TOPIC} --once
# 如果雷达已经接入，再额外检查：
ros2 topic echo ${SMART_CAR_SCAN_TOPIC} --once
ros2 topic info /cmd_vel -v
```

如果底盘固件已经直接订阅 `/cmd_vel`，就不要再启动 `hardware_bringup.launch.py`。

`hardware_bringup.launch.py` 只适用于“你的 MCU 订阅自定义底盘消息”这种情况。FishBot stock firmware 通常不需要这一层。

### 3.2 相机部分

FishBot 官方教程默认重点是底盘、雷达、建图导航，不会替你解决视觉输入。

如果摄像头是直接接在小车上的，默认理解应该是：

- 小车上还有一台 Linux 主机在跑 ROS 2 相机节点
- 这台主机会把图像 topic 发布到同一个 ROS 2 网络
- 笔记本只负责订阅图像并运行感知/控制

不要尝试把相机图像走 `micro-ROS` 从 MCU 往外发，带宽和实现方式都不合适。

你当前 FishBot 的实际相机链路已经确认过：

- 相机驱动包已并入当前工作区：`/project/ros2_ws_fishbot/src/fishbot_camera`
- 验证命令：`ros2 run fishbot_camera camera_driver`
- 真实图像 topic：`/fishbot_camera_raw`
- 消息类型：`sensor_msgs/msg/Image`

所以你这套毕设项目当前应采用的接法，不是电脑端拉起本地 USB 相机，
而是让 `fishbot_upper_bringup.launch.py` 直接整合启动 `fishbot_camera`，
并让算法节点订阅 `/fishbot_camera_raw`。

你的项目要跑车道线和 YOLO，所以必须单独确认相机来源，二选一：

1. 笔记本直连 USB 相机

```bash
export SMART_CAR_ENABLE_CAMERA=true
export SMART_CAR_IMAGE_TOPIC=/camera/image_raw
```

然后启动：

```bash
ros2 launch smart_car_bringup fishbot_upper_bringup.launch.py
```

2. 图像由外部节点发布

```bash
export SMART_CAR_ENABLE_CAMERA=true
export SMART_CAR_CAMERA_DRIVER=fishbot
export SMART_CAR_IMAGE_TOPIC=/fishbot_camera_raw
```

这里的真实图像话题最好是 `sensor_msgs/msg/Image` 类型的原始图像。
你当前这套 FishBot 实际就是 `/fishbot_camera_raw`。
如果你拿到的是压缩图像 topic，例如 `/image_raw/compressed`，需要先在小车端或上位机端转回原始 `Image`。

然后同样启动：

```bash
ros2 launch smart_car_bringup fishbot_upper_bringup.launch.py
```

如果你不想改算法工作区里的 topic，也可以反过来把相机驱动 remap 成 `/camera/image_raw`：

```bash
ros2 run fishbot_camera camera_driver --ros-args -r fishbot_camera_raw:=/camera/image_raw
```

二选一就行，不要两边同时改。

先只检查图像是否稳定，不要一上来就跑全链：

```bash
ros2 topic list -t | grep -E 'image|camera'
ros2 topic info ${SMART_CAR_IMAGE_TOPIC} -v
ros2 topic hz ${SMART_CAR_IMAGE_TOPIC}
ros2 node info /lane_detector_node
ros2 node info /environment_detector_node
```

### 3.3 感知和控制部分

你自己的节点基本都可以原样沿用：

- `smart_car_lane`
- `smart_car_detection`
- `smart_car_control`

因为这三部分本来就只依赖：

- 输入：图像 topic、环境标签 topic、车道偏移 topic
- 输出：`/cmd_vel`

也就是说，真正完成移植的关键不是改算法，而是把 topic 和启动入口换成真机版本。

## 4. 当前工作区已经帮你做好的事

`ros2_ws_fishbot` 里已经有一个专门给 FishBot 用的上位机入口：

- [/project/ros2_ws_fishbot/src/smart_car_bringup/launch/fishbot_upper_bringup.launch.py](/project/ros2_ws_fishbot/src/smart_car_bringup/launch/fishbot_upper_bringup.launch.py)

它的职责是：

- 可选拉起本地 USB 相机
- 启动车道检测
- 启动环境识别
- 启动行为控制
- 直接把控制结果发到 `/cmd_vel`

这就是你现在应该使用的真机主入口。

## 5. 真机第一次联调建议顺序

建议按这个顺序，不要反过来：

1. 只启动 `micro_ros_agent`，确认 `odom/imu/scan` 都在。
2. 单独确认相机 topic 正常有帧率。
3. 启动 `fishbot_upper_bringup.launch.py`，先只开 `enable_lane:=true enable_detection:=false enable_control:=false`。
4. 看 `/perception/lane_offset` 是否稳定。
5. 再开 `enable_control:=true`，但先用保守速度参数。
6. 最后再切 `SMART_CAR_DETECTION_MODE=yolo`，接入模型识别。

## 6. 真机参数建议

真机和仿真最大的区别不是 topic，而是速度容错更小。

这次已经把 FishBot 工作区里最常调的真机参数改成了环境变量：

- `SMART_CAR_CONTROL_BASE_SPEED`
- `SMART_CAR_CONTROL_SLOW_SPEED`
- `SMART_CAR_CONTROL_MAX_ANGULAR_SPEED`
- `SMART_CAR_LANE_PUBLISH_DEBUG_IMAGES`

默认值偏保守，适合第一次跑车：

- `base_speed=0.12`
- `slow_speed=0.06`
- `max_angular_speed=1.00`
- `lane_debug=false`

如果真机出现左右摆动明显，先不要改代码，优先：

- 降低 `SMART_CAR_CONTROL_BASE_SPEED`
- 降低 `SMART_CAR_CONTROL_MAX_ANGULAR_SPEED`
- 检查相机视角是否偏斜
- 检查车道 ROI 是否过高

## 7. 哪些情况才需要改底层代码

只有下面几种情况，才需要继续改 `smart_car_hardware` 或 FishBot 固件：

- FishBot 固件并不直接订阅 `/cmd_vel`
- 你想改成自定义底盘消息而不是 `Twist`
- 你需要编码器、急停、状态机、上电安全链的自定义协议
- 你准备做导航，需要补更完整的 TF/URDF/传感器 frame 对齐

如果你当前目标只是“把毕设的视觉控制链跑到 FishBot 上”，这些都不是第一阶段阻塞项。

## 8. 一句话结论

你现在最合理的迁移方式不是重写项目，而是：

保留你现有的视觉和控制节点，把 FishBot 官方教程提供的底盘 `micro-ROS` 接口当作真实硬件后端，最终继续统一收敛到 `/cmd_vel`。
