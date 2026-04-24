# FishBot Workspace

路径：`/project/ros2_ws_fishbot`

用途：

- 鱼香 ROS FishBot 二驱移植工作区
- 电脑作为上位机，运行视觉感知、环境识别和行为控制
- 保持算法输出 `/cmd_vel`，直接对接 FishBot 默认底盘控制链

当前推荐主链：

- `lane_detector_node` 订阅图像并输出车道信息
- `environment_detector_node` 输出环境标签
- `behavior_controller_node` 综合车道与环境结果，发布 `/cmd_vel`
- FishBot 底盘侧通过 micro-ROS 接收 `/cmd_vel`，并回传 `/odom`
- FishBot 配套雷达板发布 `/scan`

边界：

- 默认不改 FishBot 原厂控制接口
- 默认不把 `chassis_adapter_node -> /chassis/drive_command` 当成主路径
- 如果后面要改成自定义串口/UDP/自研 MCU 协议，再在 `smart_car_hardware` 里补适配层

推荐启动：

```bash
cd /project/ros2_ws_fishbot
source /opt/ros/humble/setup.bash
source .env.smart_car
colcon build
source install/setup.bash
ros2 launch smart_car_bringup fishbot_upper_bringup.launch.py
```
