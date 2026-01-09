# YOLO 模型文件目录

## 说明

此目录用于存放 YOLO 模型文件。

## 支持的模型

| 模型名称 | 大小 | mAP | 推理速度 | 推荐用途 |
|---------|------|-----|---------|---------|
| `yolov8n.pt` | 6.2 MB | 37.3 | 最快 | **开发测试** |
| `yolov8s.pt` | 21.5 MB | 44.9 | 快 | 一般应用 |
| `yolov8m.pt` | 49.7 MB | 50.2 | 中等 | 平衡性能 |
| `yolov8l.pt` | 83.7 MB | 52.9 | 较慢 | 高精度需求 |
| `yolov8x.pt` | 130.5 MB | 53.9 | 慢 | 最高精度 |

## 下载模型

### 方式 1: 自动下载 (推荐)

首次运行 `yolo_detector.py` 时，如果模型文件不存在，会自动从 Ultralytics 官方下载 `yolov8n.pt`。

### 方式 2: 手动下载

```bash
# 使用 pip 安装 ultralytics (如果还没安装)
pip install ultralytics

# 下载模型
python -c "from ultralytics import YOLO; YOLO('yolov8n.pt')"

# 将下载的模型移动到此目录
mv yolov8n.pt ~/ros2_ws/src/openarm_description/mujoco/models/
```

### 方式 3: 直接下载

- [yolov8n.pt](https://github.com/ultralytics/assets/releases/download/v8.2.0/yolov8n.pt)
- [yolov8s.pt](https://github.com/ultralytics/assets/releases/download/v8.2.0/yolov8s.pt)

## 使用自定义模型

如果你训练了自己的 YOLO 模型，可以将 `.pt` 文件放在此目录，然后通过参数指定:

```bash
ros2 run openarm_description yolo_detector.py --ros-args -p model_path:=models/my_custom_model.pt
```

## 支持的物体类别 (COCO 80类)

```
person, bicycle, car, motorcycle, airplane, bus, train, truck, boat,
traffic light, fire hydrant, stop sign, parking meter, bench, bird, cat, 
dog, horse, sheep, cow, elephant, bear, zebra, giraffe, backpack, umbrella,
handbag, tie, suitcase, frisbee, skis, snowboard, sports ball, kite,
baseball bat, baseball glove, skateboard, surfboard, tennis racket, bottle,
wine glass, cup, fork, knife, spoon, bowl, banana, apple, sandwich, orange,
broccoli, carrot, hot dog, pizza, donut, cake, chair, couch, potted plant,
bed, dining table, toilet, tv, laptop, mouse, remote, keyboard, cell phone,
microwave, oven, toaster, sink, refrigerator, book, clock, vase, scissors,
teddy bear, hair drier, toothbrush
```
