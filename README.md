# 🤖 OpenArm 机械臂智能抓取系统

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros" alt="ROS2 Humble">
  <img src="https://img.shields.io/badge/MoveIt2-运动规划-green" alt="MoveIt2">
  <img src="https://img.shields.io/badge/MuJoCo-物理仿真-orange" alt="MuJoCo">
  <img src="https://img.shields.io/badge/YOLOv8-目标检测-red" alt="YOLOv8">
  <img src="https://img.shields.io/badge/License-Apache%202.0-lightgrey" alt="License">
</p>

基于 **ROS2 Humble** 的 OpenArm 机械臂运动规划与目标抓取仿真系统。整合 **MoveIt2** 运动规划框架和 **MuJoCo** 物理仿真引擎，支持两种视觉检测方案：传统颜色识别和 **YOLOv8 深度学习目标检测**。

---

## 📋 目录

- [功能特点](#-功能特点)
- [系统架构](#-系统架构)
- [环境要求](#-环境要求)
- [安装指南](#-安装指南)
- [快速开始](#-快速开始)
- [使用说明](#-使用说明)
- [项目结构](#-项目结构)
- [API 参考](#-api-参考)
- [常见问题](#-常见问题)
- [许可证](#-许可证)

---

## ✨ 功能特点

### 🎯 双视觉检测方案

| 方案 | 技术 | 特点 |
|------|------|------|
| **方案一** | HSV 颜色识别 | 轻量级、低延迟、适合特定颜色物体 |
| **方案二** | YOLOv8 深度学习 | 支持 80+ 类别、高鲁棒性、可扩展 |

### 🔧 核心功能

- ✅ **MoveIt2 运动规划** - 基于 OMPL 的轨迹规划
- ✅ **MuJoCo 物理仿真** - 真实物理引擎交互
- ✅ **TF2 坐标变换** - 相机到世界坐标系变换
- ✅ **动态目标切换** - 运行时修改检测目标
- ✅ **完整抓取流程** - 张开→接近→抓取→抬起
- ✅ **RViz 可视化** - 实时查看机器人状态

### 🍎 支持的物体类别 (YOLO 方案)

```
食物: banana, apple, orange, sandwich, pizza, donut, cake, carrot, broccoli
容器: bottle, cup, bowl, wine glass
餐具: fork, knife, spoon
家具: chair, couch, bed, dining table
电器: tv, laptop, cell phone, keyboard, mouse, remote
其他: backpack, umbrella, clock, vase, scissors, teddy bear, toothbrush
动物: cat, dog, bird, horse, sheep, cow, elephant, bear, zebra, giraffe
... 共 80 个类别
```

---

## 🏗️ 系统架构

```
┌─────────────────────────────────────────────────────────────────────┐
│                      OpenArm 抓取系统架构                            │
├─────────────────────────────────────────────────────────────────────┤
│                                                                     │
│   ┌─────────────┐    ┌──────────────────┐    ┌─────────────────┐   │
│   │  MoveIt2    │◄──►│   ROS2 Core      │◄──►│   MuJoCo        │   │
│   │  运动规划   │    │   话题/服务/参数   │    │   物理仿真      │   │
│   └─────────────┘    └──────────────────┘    └─────────────────┘   │
│          │                    ▲                       │            │
│          ▼                    │                       ▼            │
│   ┌─────────────┐    ┌──────────────────┐    ┌─────────────────┐   │
│   │ Grasp       │    │  视觉检测模块     │    │   深度相机      │   │
│   │ Planner     │◄───│  (HSV / YOLO)    │◄───│   (RGB-D)       │   │
│   └─────────────┘    └──────────────────┘    └─────────────────┘   │
│          │                                                         │
│          ▼                                                         │
│   ┌─────────────────────────────────────────────────────────────┐ │
│   │                    RViz 可视化界面                           │ │
│   └─────────────────────────────────────────────────────────────┘ │
│                                                                     │
└─────────────────────────────────────────────────────────────────────┘
```

---

## 💻 环境要求

### 系统要求

- **操作系统**: Ubuntu 22.04 LTS
- **ROS 版本**: ROS2 Humble Hawksbill
- **Python**: 3.10+

### 依赖项

| 依赖 | 说明 |
|------|------|
| `ros-humble-moveit` | MoveIt2 运动规划框架 |
| `ros-humble-ros2-control` | ROS2 控制框架 |
| `mujoco` | MuJoCo 物理仿真引擎 |
| `ultralytics` | YOLOv8 深度学习框架 (方案二) |
| `opencv-python` | 图像处理库 |
| `cv_bridge` | ROS2 与 OpenCV 桥接 |
| `tf2_ros` | TF2 坐标变换 |

---

## 📦 安装指南

### 1. 安装 ROS2 Humble

```bash
# 参考官方文档
# https://docs.ros.org/en/humble/Installation.html
```

### 2. 创建工作空间并克隆代码

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
# 克隆项目代码
git clone <repository-url> .
```

### 3. 安装依赖

```bash
cd ~/ros2_ws

# 初始化 rosdep
sudo rosdep init
rosdep update

# 安装 ROS 依赖
rosdep install --from-paths src -y --ignore-src -r

# 安装 Python 依赖
pip install mujoco ultralytics opencv-python
```

### 4. 编译工作空间

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

---

## 🚀 快速开始

### 方案一：颜色检测方案

适合检测特定颜色的物体（如黄色香蕉）。

```bash
# 终端1：启动 MoveIt2 + RViz
cd ~/ros2_ws
source install/setup.bash
ros2 launch openarm_moveit_config_n demo.launch.py use_fake_system:=true

# 终端2：启动 MuJoCo 物理仿真
cd ~/ros2_ws/src/openarm_description/mujoco
source ~/ros2_ws/install/setup.bash
python3 mujoco_bridge.py

# 终端3：启动抓取规划器
cd ~/ros2_ws/src/openarm_description/mujoco
source ~/ros2_ws/install/setup.bash
python3 banana_planner.py

# 终端4：发送抓取指令
ros2 topic pub --once /banana/target_point geometry_msgs/msg/PointStamped \
  "{header: {frame_id: 'openarm_body_link0'}, point: {x: 0.27, y: 0.3, z: 0.355}}"
```

### 方案二：YOLO 智能检测方案 ⭐推荐

支持 80+ 类别物体的智能检测与抓取。

#### 首次使用需安装额外依赖

```bash
pip install ultralytics opencv-python
```

#### 分步启动

```bash
# 终端1：启动 MoveIt2 + RViz
cd ~/ros2_ws
source install/setup.bash
ros2 launch openarm_moveit_config_n demo.launch.py use_fake_system:=true

# 终端2：启动 MuJoCo 物理仿真
cd ~/ros2_ws/src/openarm_description/mujoco
source ~/ros2_ws/install/setup.bash
python3 mujoco_bridge.py

# 终端3：启动 YOLO 检测器
cd ~/ros2_ws/src/openarm_description/mujoco
source ~/ros2_ws/install/setup.bash
python3 yolo_detector.py

# 终端4：启动抓取规划器
cd ~/ros2_ws/src/openarm_description/mujoco
source ~/ros2_ws/install/setup.bash
python3 yolo_grasp_planner.py
```

#### 一键启动 (推荐)

```bash
cd ~/ros2_ws/src/openarm_description/mujoco
source ~/ros2_ws/install/setup.bash

# 默认检测香蕉
python3 launch_yolo_system.py

# 指定目标类别
python3 launch_yolo_system.py --target apple

# 开启自动抓取模式
python3 launch_yolo_system.py --target cup --auto-grasp

# 仅启动检测器
python3 launch_yolo_system.py --detector-only
```

---

## 📖 使用说明

### 动态切换目标类别

```bash
# 切换到检测苹果
ros2 param set /yolo_detector target_class "apple"

# 切换到检测杯子
ros2 param set /yolo_detector target_class "cup"

# 切换到检测瓶子
ros2 param set /yolo_detector target_class "bottle"
```

### 调整检测参数

```bash
# 调整置信度阈值 (0.0-1.0)
ros2 param set /yolo_detector confidence_threshold 0.6

# 使用 GPU 加速 (需要 CUDA)
ros2 param set /yolo_detector device "cuda:0"
```

### 手动触发抓取

```bash
ros2 topic pub --once /grasp/trigger std_msgs/msg/Bool '{data: true}'
```

### 监控检测结果

```bash
# 查看所有检测到的物体
ros2 topic echo /yolo/all_detections

# 查看目标点坐标
ros2 topic echo /yolo/target_point

# 查看抓取状态
ros2 topic echo /grasp/status
```

---

## 📁 项目结构

```
ros2_ws/
├── README.md                           # 本文档
├── A启动说明 必看！.txt                  # 快速启动说明
├── test_final.urdf                     # 测试用 URDF 文件
│
├── src/
│   ├── openarm_description/            # 机器人描述包
│   │   ├── urdf/                       # URDF 模型文件
│   │   ├── meshes/                     # 3D 网格模型
│   │   ├── config/                     # 配置文件
│   │   ├── launch/                     # 启动文件
│   │   └── mujoco/                     # MuJoCo 仿真相关
│   │       ├── mujoco_bridge.py        # MuJoCo-ROS2 桥接
│   │       ├── banana_detector.py      # 颜色检测器 (方案一)
│   │       ├── banana_planner.py       # 颜色方案规划器
│   │       ├── yolo_detector.py        # YOLO 检测器 (方案二) ⭐
│   │       ├── yolo_grasp_planner.py   # YOLO 方案规划器 ⭐
│   │       ├── launch_yolo_system.py   # 一键启动脚本 ⭐
│   │       ├── YOLO_SYSTEM_README.md   # YOLO 系统技术文档
│   │       ├── models/                 # YOLO 模型目录
│   │       │   └── README.md           # 模型说明
│   │       ├── scene_with_table.xml    # MuJoCo 场景文件
│   │       └── openarm_bimanual*.xml   # 机器人模型文件
│   │
│   ├── openarm_moveit_config_n/        # MoveIt 配置包
│   │   ├── config/                     # MoveIt 配置
│   │   │   ├── openarm.srdf            # 语义描述
│   │   │   ├── ompl_planning.yaml      # OMPL 规划配置
│   │   │   ├── kinematics.yaml         # 运动学配置
│   │   │   └── ...
│   │   └── launch/                     # 启动文件
│   │       └── demo.launch.py          # 演示启动文件
│   │
│   ├── openarm_ros2/                   # ROS2 硬件接口包
│   │   ├── openarm_hardware/           # 硬件接口
│   │   └── openarm_bringup/            # 启动配置
│   │
│   ├── openarm_control/                # 控制包
│   ├── ompl/                           # OMPL 规划库
│   ├── geometric_shapes/               # 几何形状库
│   └── srdfdom/                        # SRDF 解析库
│
└── easy_handeye2/                      # 手眼标定工具 (可选)
```

---

## 📚 API 参考

### YOLO 检测器 (yolo_detector.py)

#### 参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `model_path` | string | `yolov8n.pt` | YOLO 模型路径 |
| `target_class` | string | `banana` | 目标物体类别 |
| `confidence_threshold` | float | `0.5` | 置信度阈值 |
| `device` | string | `cpu` | 推理设备 (cpu/cuda) |

#### 话题

| 话题 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `/yolo/target_point` | PointStamped | 发布 | 目标 3D 坐标 |
| `/yolo/debug_image` | Image | 发布 | 调试可视化 |
| `/yolo/all_detections` | String | 发布 | 所有检测 (JSON) |
| `/yolo/target_class` | String | 发布 | 当前目标类别 |

### 抓取规划器 (yolo_grasp_planner.py)

#### 参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `auto_grasp` | bool | `false` | 自动抓取模式 |
| `lift_height` | float | `0.15` | 抬起高度 (米) |
| `approach_distance` | float | `0.05` | 接近距离 (米) |

#### 话题

| 话题 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `/yolo/target_point` | PointStamped | 订阅 | 目标点 |
| `/grasp/trigger` | Bool | 订阅 | 手动触发 |
| `/grasp/status` | String | 发布 | 抓取状态 |

---

## ❓ 常见问题

### Q1: MoveIt2 启动失败

**问题**: `demo.launch.py` 报错

**解决**:
```bash
# 确保编译完成并 source 环境
cd ~/ros2_ws
colcon build
source install/setup.bash
```

### Q2: YOLO 模型下载失败

**问题**: 网络问题导致模型无法下载

**解决**: 手动下载并放置到 `models/` 目录
```bash
wget https://github.com/ultralytics/assets/releases/download/v8.2.0/yolov8n.pt
mv yolov8n.pt ~/ros2_ws/src/openarm_description/mujoco/models/
```

### Q3: TF 变换失败

**问题**: `TF变换失败: ...` 警告

**解决**: 确保 MoveIt2 和 MuJoCo 都正确启动，TF 树完整

```bash
# 查看 TF 树
ros2 run tf2_tools view_frames
```

### Q4: 检测不到目标物体

**解决方案**:
1. 降低置信度阈值
   ```bash
   ros2 param set /yolo_detector confidence_threshold 0.3
   ```
2. 确认目标类别名称正确 (使用 COCO 英文名)
3. 查看调试图像
   ```bash
   ros2 run rqt_image_view rqt_image_view /yolo/debug_image
   ```

### Q5: MuJoCo 窗口无法打开

**问题**: 在 WSL 或远程服务器上运行

**解决**: 需要配置 X11 转发或使用 VNC

---

## 🤝 贡献

欢迎提交 Issue 和 Pull Request！

---

## 📄 许可证

本项目采用 [Apache License 2.0](LICENSE) 许可证。

---

## 🙏 致谢

- [ROS2](https://ros.org/) - 机器人操作系统
- [MoveIt2](https://moveit.ros.org/) - 运动规划框架
- [MuJoCo](https://mujoco.org/) - 物理仿真引擎
- [Ultralytics YOLOv8](https://github.com/ultralytics/ultralytics) - 目标检测
- [OpenArm](https://github.com/enactic/openarm_ros2) - 机械臂平台

---

<p align="center">
  <b>🌟 如果这个项目对你有帮助，请给一个 Star！</b>
</p>
