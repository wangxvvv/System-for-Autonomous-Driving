# 基于 ROS2 与 YOLOv5 的智能小车车道跟随与交通标志识别系统

## 项目概述

基于鱼香 ROS FishBot 二驱小车平台，在 ROS2 Humble 框架下实现了完整的自动驾驶感知-决策闭环系统。系统包含三大功能模块：基于 OpenCV 的车道线检测与跟随、基于 YOLOv5 的交通标志识别（停车牌/减速牌）、以及融合感知结果的行为控制策略。上位机（笔记本）运行全部感知与控制节点，通过 micro-ROS 与 FishBot 底盘通信，控制小车在真实环境中完成车道跟随和标志响应。

## 系统架构

```
FishBot 底盘（micro-ROS）              上位机（笔记本）
  ├─ 订阅 /cmd_vel         ◄────────┐
  ├─ 发布 /odom                      │
  ├─ 发布 /imu                       │
  └─ 发布 /scan                      │
                                     │
FishBot 相机模块                      │
  └─ /fishbot_camera_raw             │
     （重映射为 /camera/image_raw）   │
            │                        │
            ▼                        │
    车道检测节点 ──► /perception/lane_offset ──┐
    环境检测节点 ──► /perception/environment_label ──┤
                                     │          │
                          行为控制节点 ◄──────────┘
                                     │
                                     └──► /cmd_vel ──┘
```

## 功能模块

| 包名 | 功能 |
|---|---|
| `smart_car_lane` | 基于 OpenCV 的车道线检测：HLS/HSV 阈值化 → 二值 mask → 逐行扫描 → 多项式拟合 → 归一化偏移量 |
| `smart_car_detection` | 基于 YOLOv5（ultralytics）的交通标志识别：支持 mock 和 yolo 两种模式 |
| `smart_car_control` | 行为控制策略：融合车道偏移量 + 标志标签 → 生成 `/cmd_vel` 速度指令 |
| `smart_car_bringup` | Launch 编排：一键启动所有节点，支持分阶段调试 |
| `smart_car_hardware` | 底盘适配层（仅用于自定义 MCU 协议，FishBot 原厂固件不需要） |
| `smart_car_interfaces` | 自定义 ROS 消息类型 |
| `fishbot_camera` | FishBot 板载相机驱动，发布 `/camera/image_raw` |
| `micro_ros_agent` | micro-ROS 代理，桥接底盘与上位机通信 |
| `micro_ros_msgs` | micro-ROS 消息定义 |

## 目录结构

```
archive_staging/
├── README.md                  # 本文件
├── .gitignore
├── docs/                      # 项目文档
│   ├── ARCHITECTURE.md
│   ├── WORKSPACES.md
│   ├── PROJECT_CONTEXT.md
│   ├── 中期报告.md
│   ├── 中期报告_正文.docx
│   ├── 中期报告_正文.txt
│   └── 中期演示PPT架构.md
├── models/                    # 训练好的 YOLOv5 模型
│   └── best1.pt
└── ros2_ws_fishbot/           # ROS2 工作区主体
    ├── .env.smart_car         # 运行时配置（所有可调参数集中于此）
    ├── .gitignore
    ├── README.md
    ├── FISHBOT_PORTING.md
    ├── WORKSPACE_ROLE.md
    ├── models/                # 工作区内模型副本
    ├── tools/                 # 辅助工具脚本
    └── src/                   # ROS2 功能包源码
        ├── smart_car_bringup/
        ├── smart_car_lane/
        ├── smart_car_detection/
        ├── smart_car_control/
        ├── smart_car_hardware/
        ├── smart_car_interfaces/
        ├── fishbot_camera/
        ├── micro_ros_agent/
        └── micro_ros_msgs/
```

## 环境依赖

- 操作系统：Ubuntu 22.04 LTS
- ROS 版本：ROS2 Humble Hawksbill
- Python：3.10+
- OpenCV：python3-opencv
- NumPy：< 2.0（2.x 会导致 cv_bridge 崩溃）
- YOLOv5 推理：ultralytics
- cv_bridge：ROS 图像转换
- 硬件：鱼香 ROS FishBot 二驱小车 + 板载相机模块

## 构建与运行

### 构建

```bash
cd ros2_ws_fishbot
source /opt/ros/humble/setup.bash
source .env.smart_car
colcon build
source install/setup.bash
```

### 一键启动（完整栈）

```bash
ros2 launch smart_car_bringup fishbot_upper_bringup.launch.py
```

该命令同时启动 micro-ROS agent、相机驱动、车道检测、交通标志识别和行为控制节点。

### 分阶段调试

```bash
# 仅车道检测（不控制、不识别）
ros2 launch smart_car_bringup fishbot_upper_bringup.launch.py \
  enable_lane:=true enable_detection:=false enable_control:=false

# 车道 + 控制（不识别）
ros2 launch smart_car_bringup fishbot_upper_bringup.launch.py \
  enable_lane:=true enable_detection:=false enable_control:=true

# 完整栈
ros2 launch smart_car_bringup fishbot_upper_bringup.launch.py
```

### 单元测试

```bash
pytest src/smart_car_lane/test/test_lane_processing.py -v
pytest src/smart_car_control/test/test_control_policy.py -v
pytest src/smart_car_detection/test/test_detection_logic.py -v
```

## 配置说明

所有运行参数集中在 `.env.smart_car` 文件中，无需修改代码即可调整行为。

| 参数 | 默认值 | 说明 |
|---|---|---|
| `SMART_CAR_CONTROL_BASE_SPEED` | `0.10` | 基础前进速度（m/s） |
| `SMART_CAR_LANE_ROI_START_RATIO` | `0.55` | ROI 起始比例，裁掉图像顶部 55% |
| `SMART_CAR_DETECTION_MODE` | `yolo` | 检测模式：`yolo` 使用模型推理，`mock` 用于手动测试 |
| `SMART_CAR_DETECTION_MODEL_PATH` | `/project/best1.pt` | YOLOv5 模型路径 |
| `SMART_CAR_LANE_COLOR_MODE` | `white` | 车道线颜色模式：white / yellow / white_yellow |
| `SMART_CAR_MICROROS_TRANSPORT` | `udp4` | micro-ROS 传输协议 |
| `SMART_CAR_MICROROS_PORT` | `8888` | micro-ROS 通信端口 |
| `SMART_CAR_CAMERA_DRIVER` | `fishbot` | 相机驱动类型 |

## 模型说明

- `models/best1.pt` — 第一版训练模型
- `ros2_ws_fishbot/models/best2.pt` — 最新训练模型（推荐使用，如存在）
- 识别类别：`stop`（停车标志）、`decelerate`（减速标志）
- 推理框架：YOLOv5 via ultralytics
- 建议使用 Git LFS 管理 `.pt` 文件

## 已知问题

1. **numpy 2.x 兼容性**：安装 ultralytics 可能升级 numpy 到 2.x，会导致 cv_bridge 崩溃。解决方案：`pip install "numpy<2"`
2. **不要对 FishBot 原厂固件使用 `hardware_bringup.launch.py`**：该 launch 将 `/cmd_vel` 转换为自定义底盘消息，原厂固件不识别
3. **相机图像不能走 micro-ROS 通道**：带宽不足，图像必须由上位机 ROS 节点发布
4. **多工作区冲突**：不要在同一 shell 中 source 多个工作区的 `.env.smart_car`

## 作者

（请在此填写姓名、学号、指导教师等信息）

## 许可证

（请选择适合的开源许可证，如 MIT、Apache 2.0 等）
