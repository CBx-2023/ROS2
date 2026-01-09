# #!/usr/bin/env python3
# import rclpy
# from rclpy.node import Node
# from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
# import cv2
# import numpy as np
# from cv_bridge import CvBridge
# from sensor_msgs.msg import Image, CameraInfo

# class BananaDetector(Node):
#     def __init__(self):
#         super().__init__('banana_detector')

#         # ================= 配置区域 =================
#         self.rgb_topic = '/depth_camera/image_raw' 
#         self.depth_topic = '/depth_camera/depth/image_raw'
#         self.camera_info_topic = '/depth_camera/camera_info'
#         # ==========================================

#         self.bridge = CvBridge()
#         self.camera_intrinsics = None
#         self.last_depth_image = None # 用来存储最新的深度图

#         # 定义 QoS: 兼容 MuJoCo 的 Best Effort
#         qos_policy = QoSProfile(
#             reliability=ReliabilityPolicy.BEST_EFFORT,
#             history=HistoryPolicy.KEEP_LAST,
#             depth=1
#         )

#         # 1. 订阅内参
#         self.create_subscription(CameraInfo, self.camera_info_topic, self.info_callback, qos_profile=qos_policy)

#         # 2. 分别订阅 RGB 和 Depth (不再使用 message_filters)
#         self.create_subscription(Image, self.rgb_topic, self.rgb_callback, qos_profile=qos_policy)
#         self.create_subscription(Image, self.depth_topic, self.depth_callback, qos_profile=qos_policy)

#         # 3. 发布话题
#         self.debug_pub = self.create_publisher(Image, '/banana/debug_image', 10)
#         self.mask_pub = self.create_publisher(Image, '/banana/mask_image', 10) # 新增：发布黑白掩膜，方便调试

#         self.get_logger().info("🍌 MuJoCo 香蕉探测器启动 (异步模式)...")

#     def info_callback(self, msg):
#         if self.camera_intrinsics is None:
#             self.fx = msg.k[0]
#             self.cx = msg.k[2]
#             self.fy = msg.k[4]
#             self.cy = msg.k[5]
#             self.get_logger().info(f"相机内参已接收: fx={self.fx:.2f}, cx={self.cx:.2f}")
#             self.camera_intrinsics = msg

#     def depth_callback(self, msg):
#         # 只要收到深度图，就存起来备用
#         try:
#             # MuJoCo 的深度图通常是 float32 (米)
#             self.last_depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
#         except Exception as e:
#             pass

#     def rgb_callback(self, msg):
#         if self.camera_intrinsics is None or self.last_depth_image is None:
#             # 如果还没收到过深度图或内参，先跳过
#             return

#         try:
#             # 1. 转换图像
#             # 注意：这里我们先转成 BGR，这是 OpenCV 的标准
#             cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
#         except Exception as e:
#             self.get_logger().error(f"图像转换失败: {e}")
#             return

#         # 2. 颜色空间转换
#         # MuJoCo 特坑：有时候发过来的说是 BGR，其实是 RGB
#         # 如果你发现香蕉是蓝色的，或者怎么都识别不到，说明通道反了
#         hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        
#         # 宽泛的黄色范围
#         lower_yellow = np.array([10, 50, 50]) 
#         upper_yellow = np.array([40, 255, 255])

#         # 创建掩膜
#         mask = cv2.inRange(hsv, lower_yellow, upper_yellow)
        
#         # 形态学去噪
#         kernel = np.ones((5, 5), np.uint8)
#         mask = cv2.erode(mask, kernel, iterations=1)
#         mask = cv2.dilate(mask, kernel, iterations=2)

#         # 发布黑白掩膜图 (调试神器：如果这是全黑的，说明颜色参数不对)
#         self.mask_pub.publish(self.bridge.cv2_to_imgmsg(mask, "mono8"))

#         # 3. 寻找轮廓
#         contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

#         if len(contours) > 0:
#             c = max(contours, key=cv2.contourArea)
#             if cv2.contourArea(c) > 50: # 面积阈值
#                 M = cv2.moments(c)
#                 if M["m00"] != 0:
#                     cX = int(M["m10"] / M["m00"])
#                     cY = int(M["m01"] / M["m00"])

#                     # 4. 去查最近一次收到的深度图
#                     # 检查坐标是否越界
#                     h, w = self.last_depth_image.shape
#                     if 0 <= cY < h and 0 <= cX < w:
#                         d = self.last_depth_image[cY, cX]
                        
#                         # 处理可能的单位问题 (MuJoCo 默认通常是米，但也可能是归一化的)
#                         if msg.encoding == '16UC1': d = d / 1000.0
                        
#                         if d > 0 and not np.isnan(d):
#                             real_z = d
#                             real_x = (cX - self.cx) * real_z / self.fx
#                             real_y = (cY - self.cy) * real_z / self.fy

#                             self.get_logger().info(f"🍌 发现香蕉! X={real_x:.3f}, Y={real_y:.3f}, Z={real_z:.3f}")

#                             # 画图
#                             cv2.drawContours(cv_image, [c], -1, (0, 255, 0), 2)
#                             cv2.circle(cv_image, (cX, cY), 5, (0, 0, 255), -1)
#                             cv2.putText(cv_image, f"Z:{real_z:.2f}m", (cX, cY-10), 
#                                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255), 2)

#         # 发布画了圈的图
#         self.debug_pub.publish(self.bridge.cv2_to_imgmsg(cv_image, "bgr8"))

# def main(args=None):
#     rclpy.init(args=args)
#     node = BananaDetector()
#     rclpy.spin(node)
#     node.destroy_node()
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()

#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.duration import Duration
import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
# --- 新增依赖 ---
import tf2_ros
from tf2_geometry_msgs import do_transform_point
from geometry_msgs.msg import PointStamped

class BananaDetector(Node):
    def __init__(self):
        super().__init__('banana_detector')

        # ================= 配置区域 (请根据实际情况修改) =================
        self.rgb_topic = '/depth_camera/image_raw' 
        self.depth_topic = '/depth_camera/depth/image_raw'
        self.camera_info_topic = '/depth_camera/camera_info'
        
        # 你的机械臂基座坐标系名字 (请检查 frames.pdf)
        # MuJoCo 中通常是 'world' 或 'base_link'
        self.target_frame = 'openarm_body_link0' 
        # ==============================================================

        self.bridge = CvBridge()
        self.camera_intrinsics = None
        self.last_depth_image = None
        self.camera_frame_id = None # 自动获取相机的 frame_id

        # --- TF2 监听器初始化 ---
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # QoS 设置
        qos_policy = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.create_subscription(CameraInfo, self.camera_info_topic, self.info_callback, qos_profile=qos_policy)
        self.create_subscription(Image, self.rgb_topic, self.rgb_callback, qos_profile=qos_policy)
        self.create_subscription(Image, self.depth_topic, self.depth_callback, qos_profile=qos_policy)

        self.debug_pub = self.create_publisher(Image, '/banana/debug_image', 10)
        
        # --- 新增: 发布 3D 目标点 (给 RViz 看，也给 MoveIt 用) ---
        self.target_pub = self.create_publisher(PointStamped, '/banana/target_point', 10)

        self.get_logger().info("🍌 香蕉探测器升级版 (TF变换) 已启动...")

    def info_callback(self, msg):
        if self.camera_intrinsics is None:
            self.fx = msg.k[0]
            self.cx = msg.k[2]
            self.fy = msg.k[4]
            self.cy = msg.k[5]
            # 记录相机的坐标系名字 (关键!)
            self.camera_frame_id = msg.header.frame_id 
            self.get_logger().info(f"相机内参已接收. Frame ID: {self.camera_frame_id}")
            self.camera_intrinsics = msg

    def depth_callback(self, msg):
        try:
            self.last_depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except Exception:
            pass

    def rgb_callback(self, msg):
        if self.camera_intrinsics is None or self.last_depth_image is None:
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except:
            return

        # 颜色识别
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV) # 还没解决颜色问题就改回 RGB2HSV
        lower_yellow = np.array([10, 50, 50]) 
        upper_yellow = np.array([40, 255, 255])
        mask = cv2.inRange(hsv, lower_yellow, upper_yellow)
        
        # 形态学去噪
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.erode(mask, kernel, iterations=1)
        mask = cv2.dilate(mask, kernel, iterations=2)

        contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

        if len(contours) > 0:
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) > 50:
                M = cv2.moments(c)
                if M["m00"] != 0:
                    cX = int(M["m10"] / M["m00"])
                    cY = int(M["m01"] / M["m00"])

                    h, w = self.last_depth_image.shape
                    if 0 <= cY < h and 0 <= cX < w:
                        d = self.last_depth_image[cY, cX]
                        if msg.encoding == '16UC1': d = d / 1000.0
                        
                        if d > 0 and not np.isnan(d):
                            # 1. 计算相机坐标系下的坐标
                            z_cam = d
                            x_cam = (cX - self.cx) * z_cam / self.fx
                            y_cam = (cY - self.cy) * z_cam / self.fy

                            # 2. 构建 PointStamped 消息
                            point_cam = PointStamped()
                            point_cam.header.frame_id = self.camera_frame_id
                            point_cam.header.stamp = self.get_clock().now().to_msg()
                            z_cam = float(d) 
                            x_cam = float((cX - self.cx) * z_cam / self.fx)
                            y_cam = float((cY - self.cy) * z_cam / self.fy)

                            # 3. 核心步骤: TF 坐标变换
                            try:
                                # 查询变换关系 (等待最多 1秒)
                                transform = self.tf_buffer.lookup_transform(
                                    self.target_frame, # 目标坐标系 (world)
                                    self.camera_frame_id, # 源坐标系 (camera)
                                    rclpy.time.Time()) # 获取最新变换

                                # 执行变换
                                point_world = do_transform_point(point_cam, transform)
                                
                                # 打印最终的世界坐标
                                self.get_logger().info(
                                    f"🌍 世界坐标 ({self.target_frame}): X={point_world.point.x:.3f}, Y={point_world.point.y:.3f}, Z={point_world.point.z:.3f}")

                                # 发布出去给 RViz 显示
                                self.target_pub.publish(point_world)

                                # 画图
                                cv2.drawContours(cv_image, [c], -1, (0, 255, 0), 2)
                                cv2.circle(cv_image, (cX, cY), 5, (0, 0, 255), -1)
                                cv2.putText(cv_image, f"World Z:{point_world.point.z:.2f}", (cX, cY-10), 
                                          cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255), 2)

                            except Exception as e:
                                self.get_logger().warn(f"TF变换失败: {e}")
                                # 如果变换失败，就只显示相机坐标
                                cv2.putText(cv_image, f"Cam Z:{z_cam:.2f}", (cX, cY-10), 
                                          cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255), 2)

        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(cv_image, "bgr8"))

def main(args=None):
    rclpy.init(args=args)
    node = BananaDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()