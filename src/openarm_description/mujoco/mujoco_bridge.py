import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import mujoco
import mujoco.viewer
import numpy as np

class MujocoBridge(Node):
    def __init__(self):
        super().__init__('mujoco_bridge')
        
        # 1. 加载 MuJoCo 模型
        # 请确保路径指向你那个没有报错的 XML 文件（去掉之前有争议的 extension 标签）
        self.model = mujoco.MjModel.from_xml_path('scene_with_table.xml')
        self.data = mujoco.MjData(self.model)
        
        # 2. 建立关节名称与 MuJoCo 索引的映射
        # MuJoCo 的 qpos 顺序可能与 ROS 话题不同，必须手动对齐
        self.joint_map = {}
        for i in range(self.model.njnt):
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, i)
            self.joint_map[name] = self.model.jnt_qposadr[i]

        # 3. 订阅 MoveIt 的关节状态
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10)
            
        # 4. 启动 MuJoCo 可视化窗口
        self.viewer = mujoco.viewer.launch_passive(self.model, self.data)
        self.get_logger().info("MuJoCo 同步桥接已启动...")

    def joint_state_callback(self, msg):
        # 将接收到的 ROS 关节角度同步到 MuJoCo
        for i, name in enumerate(msg.name):
            if name in self.joint_map:
                qpos_idx = self.joint_map[name]
                self.data.qpos[qpos_idx] = msg.position[i]
        
        # 物理步进并更新渲染
        mujoco.mj_step(self.model, self.data)
        self.viewer.sync()

def main():
    rclpy.init()
    node = MujocoBridge()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()


