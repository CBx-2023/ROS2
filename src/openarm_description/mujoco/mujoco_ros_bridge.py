import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, JointState
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
import mujoco
import numpy as np
from cv_bridge import CvBridge
# import tf_transformations # 如果直接填四元数，这个库其实可以不导入，但保留着也没坏处

class MujocoRosBridge(Node):
    def __init__(self):
        super().__init__('mujoco_ros_bridge')
        
        # ==========================================
        # [核心修改区域] 已填入你的标定文件数据
        # ==========================================
        # 来源: openarm_calib.yaml
        # 类型: eye_on_base (相机固定，看着机械臂)
        
        # 1. 平移向量 (Translation: x, y, z)
        self.calib_pos = [
            -0.19780548833563677, 
             0.2964048765734253, 
             0.3238434973155607
        ]

        # 2. 旋转四元数 (Rotation: x, y, z, w)
        # 注意：ROS 的标准顺序通常是 (x, y, z, w)，你的 YAML 文件也是这个顺序
        self.calib_quat = [
             0.30830606809056, 
            -0.050056492391640006, 
            -0.3183517932815545, 
             0.8950384637893515
        ]
        # ==========================================

        # 1. 加载模型
        xml_path = '/home/tata/ros2_ws/src/openarm_description/mujoco/scene_with_table.xml'
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        
        self.renderer = mujoco.Renderer(self.model, height=240, width=320)
        self.target_joint_positions = {}
        
        self.img_pub = self.create_publisher(Image, '/depth_camera/image_raw', 10)
        self.depth_pub = self.create_publisher(Image, '/depth_camera/depth/image_raw', 10)
        self.info_pub = self.create_publisher(CameraInfo, '/depth_camera/camera_info', 10)
        self.joint_state_pub = self.create_publisher(JointState, '/joint_states', 10)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.static_tf_published = False 
        
        self.bridge = CvBridge()
        
        self.joint_sub = self.create_subscription(JointState, '/joint_commands', self.joint_callback, 10)
        
        self.joint_names = [
            "openarm_left_joint1", "openarm_left_joint2", "openarm_left_joint3", 
            "openarm_left_joint4", "openarm_left_joint5", "openarm_left_joint6", "openarm_left_joint7",
            "openarm_left_finger_joint1", "openarm_left_finger_joint2",
            "openarm_right_joint1", "openarm_right_joint2", "openarm_right_joint3", 
            "openarm_right_joint4", "openarm_right_joint5", "openarm_right_joint6", "openarm_right_joint7",
            "openarm_right_finger_joint1", "openarm_right_finger_joint2"
        ]

        self.camera_info = self.get_camera_info(320, 240, 60.0) 
        self.timer = self.create_timer(0.02, self.timer_callback)

    def get_camera_info(self, width, height, fovy):
        info = CameraInfo()
        f = height / (2 * np.tan(np.deg2rad(fovy) / 2))
        info.width, info.height = width, height
        info.distortion_model = "plumb_bob"
        info.k = [f, 0.0, width/2, 0.0, f, height/2, 0.0, 0.0, 1.0]
        info.p = [f, 0.0, width/2, 0.0, 0.0, f, height/2, 0.0, 0.0, 0.0, 1.0, 0.0]
        info.header.frame_id = "depth_camera_frame" 
        return info

    def joint_callback(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.target_joint_positions[name] = pos

    def broadcast_static_camera_tf(self):
        if self.static_tf_published:
            return

        t_cam = TransformStamped()
        t_cam.header.stamp = self.get_clock().now().to_msg()
        # 父坐标系：YAML中的 robot_base_frame (world)
        t_cam.header.frame_id = "world" 
        # 子坐标系：我们统一使用的相机帧名字
        t_cam.child_frame_id = "depth_camera_frame" 
        
        t_cam.transform.translation.x = float(self.calib_pos[0])
        t_cam.transform.translation.y = float(self.calib_pos[1])
        t_cam.transform.translation.z = float(self.calib_pos[2])
        
        t_cam.transform.rotation.x = float(self.calib_quat[0])
        t_cam.transform.rotation.y = float(self.calib_quat[1])
        t_cam.transform.rotation.z = float(self.calib_quat[2])
        t_cam.transform.rotation.w = float(self.calib_quat[3])
        
        self.static_broadcaster.sendTransform(t_cam)
        self.static_tf_published = True
        self.get_logger().info(f"已发布手眼标定静态变换: {self.calib_pos}")

    def broadcast_dynamic_objects_tf(self, time_msg):
        try:
            banana_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "banana")
            if banana_id != -1:
                t = TransformStamped()
                t.header.stamp = time_msg
                t.header.frame_id = "world"
                t.child_frame_id = "banana_frame"
                
                pos = self.data.xpos[banana_id]
                quat = self.data.xquat[banana_id] # MuJoCo (w,x,y,z)
                
                t.transform.translation.x = pos[0]
                t.transform.translation.y = pos[1]
                t.transform.translation.z = pos[2]
                t.transform.rotation.w = quat[0] # ROS (x,y,z,w)
                t.transform.rotation.x = quat[1]
                t.transform.rotation.y = quat[2]
                t.transform.rotation.z = quat[3]
                
                self.tf_broadcaster.sendTransform(t)
        except Exception:
            pass

    def timer_callback(self):
        for name, pos in self.target_joint_positions.items():
            try:
                joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
                if joint_id != -1:
                    qpos_adr = self.model.jnt_qposadr[joint_id]
                    self.data.qpos[qpos_adr] = pos
            except:
                continue

        mujoco.mj_step(self.model, self.data) 
        current_time = self.get_clock().now().to_msg()
        
        # 发布静态标定参数和动态物体
        self.broadcast_static_camera_tf()
        self.broadcast_dynamic_objects_tf(current_time)

        # 发布关节状态
        joint_msg = JointState()
        joint_msg.header.stamp = current_time
        joint_msg.name = self.joint_names
        joint_msg.position = []
        for name in self.joint_names:
            try:
                joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
                qpos_adr = self.model.jnt_qposadr[joint_id]
                joint_msg.position.append(self.data.qpos[qpos_adr])
            except:
                joint_msg.position.append(0.0)
        self.joint_state_pub.publish(joint_msg)

        # 渲染图像
        self.renderer.update_scene(self.data, camera="depth_camera") 
        
        self.renderer.disable_depth_rendering()
        rgb_image = self.renderer.render()
        
        self.renderer.enable_depth_rendering()
        depth_image = self.renderer.render()
        self.renderer.disable_depth_rendering()
        
        img_msg = self.bridge.cv2_to_imgmsg(rgb_image, encoding='rgb8')
        img_msg.header.stamp = current_time
        img_msg.header.frame_id = 'depth_camera_frame' 
        self.img_pub.publish(img_msg)
        
        depth_msg = self.bridge.cv2_to_imgmsg(depth_image, encoding='32FC1')
        depth_msg.header.stamp = current_time
        depth_msg.header.frame_id = 'depth_camera_frame'
        self.depth_pub.publish(depth_msg)

        self.camera_info.header.stamp = current_time
        self.info_pub.publish(self.camera_info)

def main():
    rclpy.init()
    node = MujocoRosBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
