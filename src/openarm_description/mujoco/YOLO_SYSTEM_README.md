# YOLO 物体检测系统技术文档

## 概述

本系统是 OpenArm 机械臂抓取系统的视觉检测升级版本，基于 **Ultralytics YOLOv8** 深度学习模型，支持 COCO 80+ 类别的物体识别与定位。

## 系统架构

```
┌─────────────────────────────────────────────────────────────────────────┐
│                        YOLO 检测抓取系统架构                              │
├─────────────────────────────────────────────────────────────────────────┤
│                                                                         │
│  ┌───────────────┐                                                      │
│  │  深度相机      │                                                      │
│  │  (MuJoCo)     │                                                      │
│  └───────┬───────┘                                                      │
│          │                                                              │
│          ▼                                                              │
│  ┌───────────────────────────────────────────────────────┐              │
│  │                    ROS2 话题                          │              │
│  │  /depth_camera/image_raw      (RGB 图像)              │              │
│  │  /depth_camera/depth/image_raw (深度图)               │              │
│  │  /depth_camera/camera_info    (相机内参)              │              │
│  └───────────────────────────────────────────────────────┘              │
│                          │                                              │
│                          ▼                                              │
│  ┌───────────────────────────────────────────────────────┐              │
│  │              yolo_detector.py                         │              │
│  │  ┌─────────────────────────────────────────────────┐  │              │
│  │  │  YOLOv8 推理引擎                                 │  │              │
│  │  │  - 物体检测 (80 类)                              │  │              │
│  │  │  - 置信度过滤                                   │  │              │
│  │  │  - 目标类别匹配                                 │  │              │
│  │  └─────────────────────────────────────────────────┘  │              │
│  │  ┌─────────────────────────────────────────────────┐  │              │
│  │  │  3D 坐标计算                                    │  │              │
│  │  │  - 像素坐标 → 相机坐标                          │  │              │
│  │  │  - TF2 变换 → 世界坐标                          │  │              │
│  │  └─────────────────────────────────────────────────┘  │              │
│  └───────────────────────────────────────────────────────┘              │
│                          │                                              │
│                          ▼                                              │
│  ┌───────────────────────────────────────────────────────┐              │
│  │                    ROS2 话题 (输出)                   │              │
│  │  /yolo/target_point      (目标 3D 坐标)               │              │
│  │  /yolo/debug_image       (调试可视化)                 │              │
│  │  /yolo/all_detections    (所有检测结果 JSON)          │              │
│  │  /yolo/target_class      (当前目标类别)               │              │
│  └───────────────────────────────────────────────────────┘              │
│                          │                                              │
│                          ▼                                              │
│  ┌───────────────────────────────────────────────────────┐              │
│  │              yolo_grasp_planner.py                    │              │
│  │  ┌─────────────────────────────────────────────────┐  │              │
│  │  │  MoveIt2 运动规划                                │  │              │
│  │  │  1. 张开手爪                                    │  │              │
│  │  │  2. 接近目标                                    │  │              │
│  │  │  3. 到达抓取点                                  │  │              │
│  │  │  4. 闭合手爪                                    │  │              │
│  │  │  5. 抬起物体                                    │  │              │
│  │  └─────────────────────────────────────────────────┘  │              │
│  └───────────────────────────────────────────────────────┘              │
│                          │                                              │
│                          ▼                                              │
│  ┌───────────────────────────────────────────────────────┐              │
│  │              MuJoCo 物理仿真                          │              │
│  │              (mujoco_bridge.py)                       │              │
│  └───────────────────────────────────────────────────────┘              │
│                                                                         │
└─────────────────────────────────────────────────────────────────────────┘
```

## 文件结构

```
mujoco/
├── yolo_detector.py          # YOLO 检测节点 (核心)
├── yolo_grasp_planner.py     # YOLO 抓取规划器
├── launch_yolo_system.py     # 一键启动脚本
├── models/
│   ├── README.md             # 模型说明文档
│   └── yolov8n.pt            # YOLO 模型文件 (首次运行自动下载)
├── banana_detector.py        # 原有颜色检测器 (保留)
├── banana_planner.py         # 原有抓取规划器 (保留)
└── mujoco_bridge.py          # MuJoCo 桥接节点
```

## 核心组件说明

### 1. yolo_detector.py

**功能**: 基于 YOLOv8 的物体检测节点

**ROS2 参数**:

| 参数名 | 类型 | 默认值 | 说明 |
|--------|------|--------|------|
| `model_path` | string | `yolov8n.pt` | YOLO 模型路径 |
| `target_class` | string | `banana` | 目标物体类别 |
| `confidence_threshold` | float | `0.5` | 置信度阈值 |
| `device` | string | `cpu` | 推理设备 (cpu/cuda:0) |
| `rgb_topic` | string | `/depth_camera/image_raw` | RGB 图像话题 |
| `depth_topic` | string | `/depth_camera/depth/image_raw` | 深度图话题 |
| `target_frame` | string | `openarm_body_link0` | 世界坐标系 |

**订阅话题**:

| 话题 | 消息类型 | 说明 |
|------|----------|------|
| `/depth_camera/image_raw` | `sensor_msgs/Image` | RGB 图像 |
| `/depth_camera/depth/image_raw` | `sensor_msgs/Image` | 深度图 |
| `/depth_camera/camera_info` | `sensor_msgs/CameraInfo` | 相机内参 |

**发布话题**:

| 话题 | 消息类型 | 说明 |
|------|----------|------|
| `/yolo/target_point` | `geometry_msgs/PointStamped` | 目标 3D 世界坐标 |
| `/yolo/debug_image` | `sensor_msgs/Image` | 带标注的调试图像 |
| `/yolo/all_detections` | `std_msgs/String` | 所有检测结果 (JSON) |
| `/yolo/target_class` | `std_msgs/String` | 当前目标类别 |

### 2. yolo_grasp_planner.py

**功能**: 接收检测结果并执行抓取动作

**ROS2 参数**:

| 参数名 | 类型 | 默认值 | 说明 |
|--------|------|--------|------|
| `auto_grasp` | bool | `false` | 是否自动抓取 |
| `grasp_offset_x/y/z` | float | `0.0` | 抓取点偏移 |
| `lift_height` | float | `0.15` | 抬起高度 (米) |
| `approach_distance` | float | `0.05` | 接近距离 (米) |

**订阅话题**:

| 话题 | 消息类型 | 说明 |
|------|----------|------|
| `/yolo/target_point` | `geometry_msgs/PointStamped` | YOLO 检测的目标点 |
| `/banana/target_point` | `geometry_msgs/PointStamped` | 兼容原有接口 |
| `/grasp/trigger` | `std_msgs/Bool` | 手动触发抓取 |

**发布话题**:

| 话题 | 消息类型 | 说明 |
|------|----------|------|
| `/grasp/status` | `std_msgs/String` | 抓取状态 |

## 使用指南

### 安装依赖

```bash
# 安装 Ultralytics YOLO
pip install ultralytics

# 安装 OpenCV (通常已安装)
pip install opencv-python

# 验证安装
python3 -c "from ultralytics import YOLO; print('YOLO 安装成功!')"
```

### 启动系统

#### 方式一: 分步启动

```bash
# 终端1: MoveIt2
cd ~/ros2_ws && source install/setup.bash
ros2 launch openarm_moveit_config_n demo.launch.py use_fake_system:=true

# 终端2: MuJoCo
cd ~/ros2_ws/src/openarm_description/mujoco && source ~/ros2_ws/install/setup.bash
python3 mujoco_bridge.py

# 终端3: YOLO 检测器
python3 yolo_detector.py

# 终端4: 抓取规划器
python3 yolo_grasp_planner.py
```

#### 方式二: 一键启动

```bash
cd ~/ros2_ws/src/openarm_description/mujoco
source ~/ros2_ws/install/setup.bash

# 基本启动
python3 launch_yolo_system.py

# 自定义启动
python3 launch_yolo_system.py --target cup --confidence 0.6 --auto-grasp
```

### 运行时操作

```bash
# 切换目标类别
ros2 param set /yolo_detector target_class "apple"

# 调整置信度
ros2 param set /yolo_detector confidence_threshold 0.7

# 手动触发抓取
ros2 topic pub --once /grasp/trigger std_msgs/msg/Bool '{data: true}'

# 查看检测结果
ros2 topic echo /yolo/all_detections

# 查看抓取状态
ros2 topic echo /grasp/status
```

## 支持的物体类别 (COCO 80类)

### 完整列表

| 类别ID | 英文名 | 中文名 |
|--------|--------|--------|
| 0 | person | 人 |
| 1 | bicycle | 自行车 |
| 2 | car | 汽车 |
| 3 | motorcycle | 摩托车 |
| 4 | airplane | 飞机 |
| 5 | bus | 公交车 |
| 6 | train | 火车 |
| 7 | truck | 卡车 |
| 8 | boat | 船 |
| 14 | bird | 鸟 |
| 15 | cat | 猫 |
| 16 | dog | 狗 |
| 17 | horse | 马 |
| 18 | sheep | 羊 |
| 19 | cow | 牛 |
| 20 | elephant | 大象 |
| 21 | bear | 熊 |
| 22 | zebra | 斑马 |
| 23 | giraffe | 长颈鹿 |
| 24 | backpack | 背包 |
| 25 | umbrella | 雨伞 |
| 26 | handbag | 手提包 |
| 27 | tie | 领带 |
| 28 | suitcase | 行李箱 |
| 39 | bottle | 瓶子 |
| 40 | wine glass | 酒杯 |
| 41 | cup | 杯子 |
| 42 | fork | 叉子 |
| 43 | knife | 刀 |
| 44 | spoon | 勺子 |
| 45 | bowl | 碗 |
| 46 | **banana** | **香蕉** |
| 47 | apple | 苹果 |
| 48 | sandwich | 三明治 |
| 49 | orange | 橙子 |
| 50 | broccoli | 西兰花 |
| 51 | carrot | 胡萝卜 |
| 52 | hot dog | 热狗 |
| 53 | pizza | 披萨 |
| 54 | donut | 甜甜圈 |
| 55 | cake | 蛋糕 |
| 56 | chair | 椅子 |
| 57 | couch | 沙发 |
| 58 | potted plant | 盆栽 |
| 59 | bed | 床 |
| 60 | dining table | 餐桌 |
| 62 | tv | 电视 |
| 63 | laptop | 笔记本电脑 |
| 64 | mouse | 鼠标 |
| 65 | remote | 遥控器 |
| 66 | keyboard | 键盘 |
| 67 | cell phone | 手机 |
| 73 | book | 书 |
| 74 | clock | 时钟 |
| 75 | vase | 花瓶 |
| 76 | scissors | 剪刀 |
| 77 | teddy bear | 泰迪熊 |
| 79 | toothbrush | 牙刷 |

## 与原有系统对比

| 特性 | banana_detector (颜色) | yolo_detector (深度学习) |
|------|------------------------|--------------------------|
| 检测方法 | HSV 颜色阈值 | YOLOv8 神经网络 |
| 支持类别 | 仅黄色物体 | **80+ 类别** |
| 动态切换 | ❌ | ✅ 参数动态配置 |
| 光照鲁棒性 | 差 | **强** |
| 计算开销 | 低 (~5ms) | 中等 (~50ms CPU) |
| GPU 加速 | ❌ | ✅ 支持 CUDA |

## 性能优化建议

### 1. 使用 GPU 加速

```bash
# 安装 CUDA 版本的 PyTorch
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu118

# 启动时指定设备
ros2 param set /yolo_detector device "cuda:0"
```

### 2. 使用更轻量的模型

```bash
# yolov8n (最快) → yolov8s → yolov8m → yolov8l → yolov8x (最准)
ros2 run ... --ros-args -p model_path:=yolov8n.pt
```

### 3. 调整推理参数

```bash
# 提高置信度阈值减少误检
ros2 param set /yolo_detector confidence_threshold 0.7
```

## 常见问题

### Q1: 模型下载失败

**解决方案**: 手动下载模型文件并放置到 `models/` 目录
```bash
wget https://github.com/ultralytics/assets/releases/download/v8.2.0/yolov8n.pt
mv yolov8n.pt ~/ros2_ws/src/openarm_description/mujoco/models/
```

### Q2: TF 变换失败

**原因**: 相机坐标系未正确发布

**解决方案**: 检查 MuJoCo 场景中的相机配置，确保 `frame_id` 正确

### Q3: 检测不到目标

**可能原因**:
1. 目标不在 COCO 80 类中
2. 置信度阈值过高
3. 物体过小或被遮挡

**解决方案**:
```bash
# 降低置信度
ros2 param set /yolo_detector confidence_threshold 0.3

# 查看所有检测结果
ros2 topic echo /yolo/all_detections
```

---

*文档版本: 1.0 | 更新日期: 2026-01*
