import time
import math
import numpy as np
import mujoco
import mujoco.viewer
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState, CameraInfo
from cv_bridge import CvBridge
import cv2

XML_FILE = "mjmodel.xml"

class MujocoRosBridge(Node):
    def __init__(self):
        super().__init__('mujoco_ros_bridge')
        
        print(f"正在加载模型: {XML_FILE} ...")
        self.model = mujoco.MjModel.from_xml_path(XML_FILE)
        self.data = mujoco.MjData(self.model)
        
        # --- 发布者 ---
        self.img_pub = self.create_publisher(Image, '/camera/image_raw', 10)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', 10) # 新增
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        
        self.bridge = CvBridge()
        
        # --- 相机参数配置 ---
        self.width = 640
        self.height = 320
        self.fovy = 45 # 对应 XML 里的 fovy
        self.camera_name = "eye_to_hand_cam"
        
        self.renderer = mujoco.Renderer(self.model, height=self.height, width=self.width)
        
        # 计算并构建固定的 CameraInfo 消息
        self.camera_info_msg = self.build_camera_info()

        # 设置初始姿态
        self.fixed_pose = {
            # --- 左臂 (不用管，让它垂下或稍微抬起都行) ---
            "openarm_left_joint2": -0.5,   # 左肩稍微抬起一点，别挡路

            # --- 右臂 (拿着标定板，这是主角) ---
            "openarm_right_joint1": 0.5,   # 右肩向内转 (把手伸到中间来)
            "openarm_right_joint2": 1.0,   # 右肩抬起 (高度适中)
            "openarm_right_joint3": 0.0,   # 上臂旋转 (调整手腕朝向)
            "openarm_right_joint4": 1.5,   # 右肘弯曲 (把手伸向相机)
            
            # --- 右手腕调整 (关键：把二维码正对相机) ---
            "openarm_right_joint5": 0.0,
            "openarm_right_joint6": -1.57, # 手腕下压/上抬
            "openarm_right_joint7": 0.0    # 手腕旋转
        }
        self.set_pose()

        self.timer = self.create_timer(0.1, self.timer_callback)
        print("✅ 节点启动成功！正在发布图像 + 相机内参...")

    def build_camera_info(self):
        """ 根据 MuJoCo fovy 计算相机内参矩阵 """
        # fovy 是垂直视场角 (度)
        f_y = (self.height / 2) / np.tan(np.deg2rad(self.fovy) / 2)
        f_x = f_y # 假设像素是正方形
        c_x = self.width / 2
        c_y = self.height / 2

        msg = CameraInfo()
        msg.width = self.width
        msg.height = self.height
        msg.distortion_model = "plumb_bob"
        msg.d = [0.0, 0.0, 0.0, 0.0, 0.0] # MuJoCo 相机是理想的，无畸变
        # 内参矩阵 K
        msg.k = [f_x, 0.0, c_x, 
                 0.0, f_y, c_y, 
                 0.0, 0.0, 1.0]
        # 投影矩阵 P
        msg.p = [f_x, 0.0, c_x, 0.0,
                 0.0, f_y, c_y, 0.0,
                 0.0, 0.0, 1.0, 0.0]
        return msg

    def set_pose(self):
        for name, angle in self.fixed_pose.items():
            joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint_id != -1:
                addr = self.model.jnt_qposadr[joint_id]
                self.data.qpos[addr] = angle
                self.data.qvel[addr] = 0

    def timer_callback(self):
        self.set_pose()
        mujoco.mj_forward(self.model, self.data)

        # 渲染
        self.renderer.update_scene(self.data, camera=self.camera_name)
        img_rgb = self.renderer.render()
        
        timestamp = self.get_clock().now().to_msg()
        frame_id = "eye_to_hand_cam"

        # 发布图像
        try:
            img_msg = self.bridge.cv2_to_imgmsg(img_rgb, encoding="rgb8")
            img_msg.header.stamp = timestamp
            img_msg.header.frame_id = frame_id
            self.img_pub.publish(img_msg)
            
            # 发布内参 (frame_id 和时间戳必须与图像一致)
            self.camera_info_msg.header.stamp = timestamp
            self.camera_info_msg.header.frame_id = frame_id
            self.info_pub.publish(self.camera_info_msg)
            
        except Exception as e:
            self.get_logger().error(f"发布失败: {e}")

        # 发布关节
        js_msg = JointState()
        js_msg.header.stamp = timestamp
        js_msg.name = list(self.fixed_pose.keys())
        js_msg.position = [self.fixed_pose[k] for k in js_msg.name]
        self.joint_pub.publish(js_msg)

def main(args=None):
    rclpy.init(args=args)
    node = MujocoRosBridge()
    
    # --- 【关键修改】 Headless 模式 (无窗口) ---
    # 不再启动 viewer，直接进入死循环处理 ROS 回调
    # 这样 CPU 只需要负责 calculate + render to memory，不需要 render to screen
    print("🚀 仿真正在后台运行 (Headless Mode)... 请使用 RQT 查看图像")
    print("按 Ctrl+C 退出")
    
    try:
        # 使用 rclpy.spin 来代替手写的 while 循环
        # 这会让 ROS 的定时器运行得更精准
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()