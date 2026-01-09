#!/usr/bin/env python3
"""
YOLO 物体检测器 - ROS2 节点
基于 Ultralytics YOLOv8/v11，支持动态指定目标类别，输出 3D 世界坐标

功能特点:
- 支持 COCO 80+ 类别的物体检测
- 动态切换目标类别 (通过 ROS2 参数)
- 输出目标物体的 3D 世界坐标 (TF2 变换)
- 兼容 MuJoCo 仿真环境

作者: OpenArm ROS2 Team
日期: 2026-01
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rcl_interfaces.msg import SetParametersResult

import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String

import tf2_ros
from tf2_geometry_msgs import do_transform_point

import os
from pathlib import Path

# YOLO 依赖 - 延迟导入以提供更友好的错误信息
try:
    from ultralytics import YOLO
    YOLO_AVAILABLE = True
except ImportError:
    YOLO_AVAILABLE = False


class YoloDetector(Node):
    """
    YOLO 物体检测 ROS2 节点
    
    订阅:
        - /depth_camera/image_raw (RGB 图像)
        - /depth_camera/depth/image_raw (深度图)
        - /depth_camera/camera_info (相机内参)
    
    发布:
        - /yolo/debug_image (带标注的调试图像)
        - /yolo/target_point (目标物体的 3D 世界坐标)
        - /yolo/target_class (当前目标类别)
        - /yolo/all_detections (所有检测到的物体信息)
    
    参数:
        - model_path: YOLO 模型路径 (默认: yolov8n.pt)
        - target_class: 目标类别名称 (默认: banana)
        - confidence_threshold: 置信度阈值 (默认: 0.5)
        - device: 推理设备 cpu/cuda:0 (默认: cpu)
    """
    
    def __init__(self):
        super().__init__('yolo_detector')
        
        # 检查 YOLO 是否可用
        if not YOLO_AVAILABLE:
            self.get_logger().error(
                "❌ ultralytics 库未安装! 请运行: pip install ultralytics"
            )
            return
        
        # ================= 声明参数 =================
        self.declare_parameter('model_path', 'yolov8n.pt')
        self.declare_parameter('target_class', 'banana')
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('enable_tracking', False)  # 是否启用跟踪
        
        # 话题配置参数
        self.declare_parameter('rgb_topic', '/depth_camera/image_raw')
        self.declare_parameter('depth_topic', '/depth_camera/depth/image_raw')
        self.declare_parameter('camera_info_topic', '/depth_camera/camera_info')
        self.declare_parameter('target_frame', 'openarm_body_link0')
        
        # 检测模式参数
        self.declare_parameter('publish_all_detections', True)
        self.declare_parameter('auto_trigger_grasp', False)  # 是否自动触发抓取
        
        # ================= 读取参数 =================
        self.model_path = self.get_parameter('model_path').value
        self.target_class = self.get_parameter('target_class').value
        self.conf_threshold = self.get_parameter('confidence_threshold').value
        self.device = self.get_parameter('device').value
        self.enable_tracking = self.get_parameter('enable_tracking').value
        
        self.rgb_topic = self.get_parameter('rgb_topic').value
        self.depth_topic = self.get_parameter('depth_topic').value
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        self.target_frame = self.get_parameter('target_frame').value
        
        self.publish_all_detections = self.get_parameter('publish_all_detections').value
        self.auto_trigger_grasp = self.get_parameter('auto_trigger_grasp').value
        
        # ================= 设置参数回调 =================
        self.add_on_set_parameters_callback(self.parameter_callback)
        
        # ================= 初始化 YOLO 模型 =================
        self._init_yolo_model()
        
        # ================= 初始化其他组件 =================
        self.bridge = CvBridge()
        self.camera_intrinsics = None
        self.last_depth_image = None
        self.camera_frame_id = None
        self.detection_count = 0
        
        # TF2 监听器
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # QoS 设置 (兼容 MuJoCo Best Effort)
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Reliable QoS for publishing
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # ================= 订阅者 =================
        self.create_subscription(
            CameraInfo, self.camera_info_topic, 
            self.info_callback, qos_profile=qos
        )
        self.create_subscription(
            Image, self.rgb_topic, 
            self.rgb_callback, qos_profile=qos
        )
        self.create_subscription(
            Image, self.depth_topic, 
            self.depth_callback, qos_profile=qos
        )
        
        # ================= 发布者 =================
        self.debug_pub = self.create_publisher(Image, '/yolo/debug_image', 10)
        self.target_pub = self.create_publisher(PointStamped, '/yolo/target_point', 10)
        self.class_pub = self.create_publisher(String, '/yolo/target_class', 10)
        self.detections_pub = self.create_publisher(String, '/yolo/all_detections', 10)
        
        # 定时器: 定期发布当前目标类别
        self.create_timer(1.0, self.publish_target_class)
        
        # 打印支持的类别
        self._print_supported_classes()
        
        self.get_logger().info(f"🎯 YOLO 检测器已启动!")
        self.get_logger().info(f"   当前目标类别: {self.target_class}")
        self.get_logger().info(f"   置信度阈值: {self.conf_threshold}")
        self.get_logger().info(f"   推理设备: {self.device}")

    def _init_yolo_model(self):
        """初始化 YOLO 模型"""
        self.get_logger().info(f"正在加载 YOLO 模型: {self.model_path}")
        
        try:
            # 检查模型文件是否存在
            model_file = Path(self.model_path)
            if not model_file.exists():
                # 尝试在当前脚本目录下查找
                script_dir = Path(__file__).parent
                model_file = script_dir / "models" / self.model_path
                
                if not model_file.exists():
                    # 使用默认的 yolov8n (会自动下载)
                    self.get_logger().warn(
                        f"模型文件 {self.model_path} 不存在，将自动下载 yolov8n.pt"
                    )
                    model_file = "yolov8n.pt"
            
            self.model = YOLO(str(model_file))
            self.model.to(self.device)
            
            # 获取类别名称映射
            self.class_names = self.model.names  # {0: 'person', 1: 'bicycle', ...}
            self.class_name_to_id = {v: k for k, v in self.class_names.items()}
            
            self.get_logger().info(
                f"✅ YOLO 模型加载成功! 支持 {len(self.class_names)} 个类别"
            )
            self.model_loaded = True
            
        except Exception as e:
            self.get_logger().error(f"❌ YOLO 模型加载失败: {e}")
            self.model_loaded = False

    def _print_supported_classes(self):
        """打印支持的类别列表"""
        if not self.model_loaded:
            return
            
        self.get_logger().info("📋 支持的物体类别 (COCO 80类):")
        
        # 分类显示
        categories = {
            "人物/动物": ["person", "bird", "cat", "dog", "horse", "sheep", "cow", 
                      "elephant", "bear", "zebra", "giraffe"],
            "交通工具": ["bicycle", "car", "motorcycle", "airplane", "bus", "train", 
                     "truck", "boat"],
            "食物": ["banana", "apple", "sandwich", "orange", "broccoli", "carrot", 
                   "hot dog", "pizza", "donut", "cake"],
            "家具/日用品": ["chair", "couch", "bed", "dining table", "toilet", 
                       "potted plant", "tv", "laptop", "bottle", "cup", "fork", 
                       "knife", "spoon", "bowl"],
            "其他": ["backpack", "umbrella", "handbag", "tie", "suitcase", "clock", 
                   "vase", "scissors", "teddy bear", "toothbrush"]
        }
        
        for category, items in categories.items():
            available = [item for item in items if item in self.class_name_to_id]
            if available:
                self.get_logger().info(f"   {category}: {', '.join(available[:5])}...")

    def parameter_callback(self, params):
        """动态参数更新回调"""
        for param in params:
            if param.name == 'target_class':
                new_class = param.value
                if new_class in self.class_name_to_id:
                    self.target_class = new_class
                    self.get_logger().info(f"🔄 目标类别已更新为: {self.target_class}")
                else:
                    self.get_logger().warn(
                        f"⚠️ 不支持的类别: {new_class}，保持原类别: {self.target_class}"
                    )
                    return SetParametersResult(successful=False, 
                                               reason=f"不支持的类别: {new_class}")
                    
            elif param.name == 'confidence_threshold':
                self.conf_threshold = param.value
                self.get_logger().info(f"🔄 置信度阈值已更新为: {self.conf_threshold}")
                
            elif param.name == 'auto_trigger_grasp':
                self.auto_trigger_grasp = param.value
                status = "开启" if self.auto_trigger_grasp else "关闭"
                self.get_logger().info(f"🔄 自动触发抓取已{status}")
                
        return SetParametersResult(successful=True)
    
    def publish_target_class(self):
        """定时发布当前目标类别"""
        msg = String()
        msg.data = self.target_class
        self.class_pub.publish(msg)

    def info_callback(self, msg):
        """相机内参回调"""
        if self.camera_intrinsics is None:
            self.fx = msg.k[0]
            self.cx = msg.k[2]
            self.fy = msg.k[4]
            self.cy = msg.k[5]
            self.camera_frame_id = msg.header.frame_id
            self.get_logger().info(
                f"📷 相机内参已接收: fx={self.fx:.2f}, fy={self.fy:.2f}, "
                f"cx={self.cx:.2f}, cy={self.cy:.2f}"
            )
            self.get_logger().info(f"   相机坐标系: {self.camera_frame_id}")
            self.camera_intrinsics = msg

    def depth_callback(self, msg):
        """深度图回调"""
        try:
            self.last_depth_image = self.bridge.imgmsg_to_cv2(msg, "passthrough")
        except Exception as e:
            self.get_logger().debug(f"深度图转换失败: {e}")

    def rgb_callback(self, msg):
        """RGB 图像回调 - 主处理逻辑"""
        if not self.model_loaded:
            return
            
        if self.camera_intrinsics is None or self.last_depth_image is None:
            return
        
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"图像转换失败: {e}")
            return
        
        # ================= YOLO 推理 =================
        if self.enable_tracking:
            results = self.model.track(
                cv_image, conf=self.conf_threshold, 
                persist=True, verbose=False
            )
        else:
            results = self.model(
                cv_image, conf=self.conf_threshold, verbose=False
            )
        
        all_detections = []
        target_found = False
        best_target = None
        best_conf = 0.0
        
        # 处理检测结果
        for result in results:
            boxes = result.boxes
            for box in boxes:
                cls_id = int(box.cls[0])
                cls_name = self.class_names[cls_id]
                conf = float(box.conf[0])
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                
                # 记录所有检测
                detection_info = {
                    'class': cls_name,
                    'confidence': conf,
                    'bbox': [x1, y1, x2, y2]
                }
                all_detections.append(detection_info)
                
                # 绘制检测框
                is_target = (cls_name == self.target_class)
                if is_target:
                    color = (0, 255, 255)  # 黄色高亮目标
                    thickness = 3
                else:
                    color = (128, 128, 128)  # 灰色其他物体
                    thickness = 1
                
                cv2.rectangle(cv_image, (x1, y1), (x2, y2), color, thickness)
                
                label = f"{cls_name} {conf:.2f}"
                label_size, _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 2)
                cv2.rectangle(cv_image, (x1, y1 - label_size[1] - 10), 
                             (x1 + label_size[0], y1), color, -1)
                cv2.putText(cv_image, label, (x1, y1 - 5), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2)
                
                # 检查是否为目标类别，选择置信度最高的
                if is_target and conf > best_conf:
                    target_found = True
                    best_conf = conf
                    best_target = {
                        'cx': int((x1 + x2) / 2),
                        'cy': int((y1 + y2) / 2),
                        'box': (x1, y1, x2, y2),
                        'conf': conf
                    }
        
        # 发布所有检测结果 (JSON 格式)
        if self.publish_all_detections and all_detections:
            det_msg = String()
            import json
            det_msg.data = json.dumps(all_detections, ensure_ascii=False)
            self.detections_pub.publish(det_msg)
        
        # ================= 处理目标物体 =================
        if target_found and best_target:
            self._process_target(cv_image, msg, best_target)
        
        # 绘制状态信息
        self._draw_status_info(cv_image, target_found, len(all_detections))
        
        # 发布调试图像
        try:
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(cv_image, "bgr8"))
        except Exception as e:
            self.get_logger().debug(f"发布调试图像失败: {e}")

    def _process_target(self, cv_image, msg, target):
        """处理检测到的目标物体，计算3D坐标并发布"""
        cX, cY = target['cx'], target['cy']
        x1, y1, x2, y2 = target['box']
        
        # 高亮绘制目标
        cv2.rectangle(cv_image, (x1-2, y1-2), (x2+2, y2+2), (0, 255, 0), 2)
        cv2.circle(cv_image, (cX, cY), 8, (0, 0, 255), -1)
        cv2.circle(cv_image, (cX, cY), 12, (0, 255, 0), 2)
        
        # 获取深度值
        h, w = self.last_depth_image.shape
        if not (0 <= cY < h and 0 <= cX < w):
            return
            
        d = float(self.last_depth_image[cY, cX])
        
        # 处理无效深度 - 尝试使用周围区域的平均深度
        if d <= 0 or np.isnan(d):
            # 使用目标区域的中值深度
            roi = self.last_depth_image[max(0,y1):min(h,y2), max(0,x1):min(w,x2)]
            valid_depths = roi[roi > 0]
            if len(valid_depths) > 0:
                d = float(np.median(valid_depths))
            else:
                return
        
        # 相机坐标系下的 3D 坐标
        z_cam = d
        x_cam = (cX - self.cx) * z_cam / self.fx
        y_cam = (cY - self.cy) * z_cam / self.fy
        
        # 构建 PointStamped 消息
        point_cam = PointStamped()
        point_cam.header.frame_id = self.camera_frame_id
        point_cam.header.stamp = self.get_clock().now().to_msg()
        point_cam.point.x = x_cam
        point_cam.point.y = y_cam
        point_cam.point.z = z_cam
        
        # TF 变换到世界坐标系
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame, 
                self.camera_frame_id,
                rclpy.time.Time()
            )
            point_world = do_transform_point(point_cam, transform)
            
            # 记录日志
            self.detection_count += 1
            if self.detection_count % 30 == 1:  # 每30帧打印一次，避免刷屏
                self.get_logger().info(
                    f"🎯 [{self.target_class}] 世界坐标 ({self.target_frame}): "
                    f"X={point_world.point.x:.3f}, "
                    f"Y={point_world.point.y:.3f}, "
                    f"Z={point_world.point.z:.3f} "
                    f"(置信度: {target['conf']:.2f})"
                )
            
            # 发布目标点
            self.target_pub.publish(point_world)
            
            # 在图像上显示坐标信息
            coord_text = f"World: X={point_world.point.x:.2f} Y={point_world.point.y:.2f} Z={point_world.point.z:.2f}"
            cv2.putText(cv_image, coord_text, (cX - 100, cY + 30), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
            
        except Exception as e:
            self.get_logger().warn(f"TF变换失败: {e}")
            # 显示相机坐标
            coord_text = f"Cam: Z={z_cam:.2f}m (TF失败)"
            cv2.putText(cv_image, coord_text, (cX - 50, cY + 30), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 2)

    def _draw_status_info(self, cv_image, target_found, num_detections):
        """在图像上绘制状态信息"""
        h, w = cv_image.shape[:2]
        
        # 状态栏背景
        cv2.rectangle(cv_image, (0, 0), (w, 60), (40, 40, 40), -1)
        
        # 目标类别
        target_status = "✓ 已锁定" if target_found else "✗ 搜索中"
        status_color = (0, 255, 0) if target_found else (0, 165, 255)
        cv2.putText(cv_image, f"目标: {self.target_class} {target_status}", 
                   (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, status_color, 2)
        
        # 检测数量
        cv2.putText(cv_image, f"检测到 {num_detections} 个物体", 
                   (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        
        # 提示信息
        hint_text = "ros2 param set /yolo_detector target_class <类别名>"
        cv2.putText(cv_image, hint_text, (w - 400, 50), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.4, (150, 150, 150), 1)


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetector()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("检测器已停止")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
