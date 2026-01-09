#!/usr/bin/env python3
"""
YOLO 抓取规划器 - ROS2 节点
与 yolo_detector.py 配合使用，接收 YOLO 检测的目标点并执行抓取动作

功能:
- 订阅 /yolo/target_point 话题获取目标位置
- 使用 MoveIt2 进行运动规划
- 执行完整的抓取流程 (张开手爪 -> 移动到目标 -> 闭合手爪 -> 抬起)

作者: OpenArm ROS2 Team
日期: 2026-01
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, PoseStamped
from std_msgs.msg import String, Bool
from moveit.planning import MoveItPy, PlanRequestParameters
from moveit_configs_utils import MoveItConfigsBuilder
from moveit.core.robot_state import RobotState
from ament_index_python.packages import get_package_share_directory
import os
import yaml
import time


def load_yaml(package_name, file_path):
    """加载 YAML 配置文件"""
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except Exception as e:
        print(f"Error loading yaml: {e}")
        return None


class YoloGraspPlanner(Node):
    """
    YOLO 抓取规划器
    
    订阅:
        - /yolo/target_point: YOLO 检测器输出的目标点
        - /yolo/target_class: 当前目标类别
        - /grasp/trigger: 手动触发抓取 (Bool)
    
    发布:
        - /grasp/status: 抓取状态
    
    参数:
        - auto_grasp: 是否自动抓取 (收到目标点后)
        - grasp_offset_z: 抓取点 Z 轴偏移
        - lift_height: 抬起高度
    """
    
    def __init__(self):
        super().__init__('yolo_grasp_planner')
        
        # ================= 声明参数 =================
        self.declare_parameter('auto_grasp', False)  # 默认不自动抓取
        self.declare_parameter('grasp_offset_z', 0.0)  # Z 轴偏移
        self.declare_parameter('grasp_offset_x', 0.0)  # X 轴偏移
        self.declare_parameter('grasp_offset_y', 0.0)  # Y 轴偏移
        self.declare_parameter('lift_height', 0.15)    # 抬起高度
        self.declare_parameter('approach_distance', 0.05)  # 接近距离
        
        # ================= 读取参数 =================
        self.auto_grasp = self.get_parameter('auto_grasp').value
        self.grasp_offset_z = self.get_parameter('grasp_offset_z').value
        self.grasp_offset_x = self.get_parameter('grasp_offset_x').value
        self.grasp_offset_y = self.get_parameter('grasp_offset_y').value
        self.lift_height = self.get_parameter('lift_height').value
        self.approach_distance = self.get_parameter('approach_distance').value
        
        # ================= 状态变量 =================
        self.is_busy = False
        self.current_target_class = "unknown"
        self.last_target_point = None
        self.moveit_ready = False
        
        # ================= 初始化 MoveIt =================
        self._init_moveit()
        
        if not self.moveit_ready:
            self.get_logger().error("MoveIt 初始化失败，节点无法正常工作")
            return
        
        # ================= 订阅者 =================
        self.create_subscription(
            PointStamped, '/yolo/target_point',
            self.target_point_callback, 10
        )
        self.create_subscription(
            String, '/yolo/target_class',
            self.target_class_callback, 10
        )
        self.create_subscription(
            Bool, '/grasp/trigger',
            self.manual_trigger_callback, 10
        )
        # 同时支持原有的 banana 话题
        self.create_subscription(
            PointStamped, '/banana/target_point',
            self.target_point_callback, 10
        )
        
        # ================= 发布者 =================
        self.status_pub = self.create_publisher(String, '/grasp/status', 10)
        
        self.get_logger().info("🤖 YOLO 抓取规划器已启动!")
        self.get_logger().info(f"   自动抓取: {'开启' if self.auto_grasp else '关闭'}")
        self.get_logger().info("   手动触发: ros2 topic pub --once /grasp/trigger std_msgs/msg/Bool '{data: true}'")

    def _init_moveit(self):
        """初始化 MoveIt2"""
        self.get_logger().info("正在初始化 MoveIt2...")
        
        try:
            builder = MoveItConfigsBuilder(
                "openarm", 
                package_name="openarm_moveit_config_n"
            ) \
                .robot_description(file_path="config/openarm.urdf.xacro") \
                .robot_description_semantic(file_path="config/openarm.srdf") \
                .planning_scene_monitor(
                    publish_robot_description=True, 
                    publish_robot_description_semantic=True
                )
            
            moveit_config_dict = builder.to_moveit_configs().to_dict()
            
        except Exception as e:
            self.get_logger().error(f"MoveIt 配置加载失败: {e}")
            return
        
        # 注入 OMPL 配置
        ompl_yaml = load_yaml("openarm_moveit_config_n", "config/ompl_planning.yaml")
        if ompl_yaml:
            moveit_config_dict['planning_pipelines'] = {
                "pipeline_names": ["ompl"],
                "default_planning_pipeline": "ompl",
                "ompl": ompl_yaml
            }
            moveit_config_dict["moveit_py"] = {
                "default_planning_pipeline": "ompl",
                "planning_pipelines": ["ompl"]
            }
        
        # 初始化 MoveItPy
        try:
            self.moveit = MoveItPy(node_name="moveit_py_yolo", config_dict=moveit_config_dict)
            self.left_arm = self.moveit.get_planning_component("left_arm")
            self.left_hand = self.moveit.get_planning_component("left_hand")
            self.moveit_ready = True
            self.get_logger().info("✅ MoveIt2 初始化成功!")
            
        except Exception as e:
            self.get_logger().error(f"MoveItPy 初始化失败: {e}")
            self.moveit_ready = False

    def _get_plan_params(self, planning_time=5.0, attempts=50):
        """获取规划参数"""
        params = PlanRequestParameters(self.moveit, "ompl")
        params.planning_attempts = attempts
        params.planning_time = planning_time
        params.planning_pipeline = "ompl"
        return params

    def _publish_status(self, status: str):
        """发布抓取状态"""
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)
        self.get_logger().info(f"状态: {status}")

    def target_class_callback(self, msg):
        """更新当前目标类别"""
        self.current_target_class = msg.data

    def target_point_callback(self, msg):
        """目标点回调"""
        self.last_target_point = msg
        
        # 如果开启自动抓取且不忙，则执行抓取
        if self.auto_grasp and not self.is_busy:
            self.execute_grasp(msg)

    def manual_trigger_callback(self, msg):
        """手动触发抓取回调"""
        if msg.data and not self.is_busy:
            if self.last_target_point is not None:
                self.get_logger().info("📍 收到手动触发指令，开始抓取...")
                self.execute_grasp(self.last_target_point)
            else:
                self.get_logger().warn("⚠️ 尚未检测到目标点，无法执行抓取")

    def execute_grasp(self, target_msg: PointStamped):
        """执行完整的抓取流程"""
        if self.is_busy:
            self.get_logger().warn("抓取器忙碌中，请稍候...")
            return
            
        self.is_busy = True
        self._publish_status("STARTED")
        
        # 获取目标坐标 (添加偏移)
        target_x = target_msg.point.x + self.grasp_offset_x
        target_y = target_msg.point.y + self.grasp_offset_y
        target_z = target_msg.point.z + self.grasp_offset_z
        frame_id = target_msg.header.frame_id
        
        self.get_logger().info(
            f"🎯 抓取目标 [{self.current_target_class}]: "
            f"X={target_x:.3f}, Y={target_y:.3f}, Z={target_z:.3f} "
            f"(frame: {frame_id})"
        )
        
        robot_model = self.moveit.get_robot_model()
        success = True
        
        # ================= 步骤 1: 张开手爪 =================
        self._publish_status("STEP1_OPENING_GRIPPER")
        self.get_logger().info("步骤 1/4: 正在张开手爪...")
        
        try:
            open_state = RobotState(robot_model)
            open_state.set_joint_group_positions("left_hand", [0.04, 0.04])
            
            self.left_hand.set_start_state_to_current_state()
            self.left_hand.set_goal_state(robot_state=open_state)
            
            open_plan = self.left_hand.plan(single_plan_parameters=self._get_plan_params(2.0, 20))
            if open_plan:
                self.moveit.execute(open_plan.trajectory, controllers=[])
                time.sleep(0.5)
            else:
                self.get_logger().warn("张开手爪规划失败，继续执行...")
        except Exception as e:
            self.get_logger().warn(f"步骤1 异常: {e}")
        
        # ================= 步骤 2: 移动到目标上方 (预接近) =================
        self._publish_status("STEP2_APPROACHING")
        self.get_logger().info("步骤 2/4: 正在接近目标...")
        
        try:
            approach_pose = PoseStamped()
            approach_pose.header.frame_id = frame_id
            approach_pose.pose.position.x = target_x
            approach_pose.pose.position.y = target_y
            approach_pose.pose.position.z = target_z + self.approach_distance
            # 手爪朝下
            approach_pose.pose.orientation.x = 1.0
            approach_pose.pose.orientation.y = 0.0
            approach_pose.pose.orientation.z = 0.0
            approach_pose.pose.orientation.w = 6.123e-17
            
            self.left_arm.set_start_state_to_current_state()
            self.left_arm.set_goal_state(
                pose_stamped_msg=approach_pose, 
                pose_link="openarm_left_hand_tcp"
            )
            
            approach_plan = self.left_arm.plan(
                single_plan_parameters=self._get_plan_params(10.0, 100)
            )
            
            if approach_plan:
                self.moveit.execute(approach_plan.trajectory, controllers=[])
                time.sleep(0.5)
            else:
                self.get_logger().error("接近动作规划失败!")
                success = False
        except Exception as e:
            self.get_logger().error(f"步骤2 异常: {e}")
            success = False
        
        if not success:
            self._publish_status("FAILED")
            self.is_busy = False
            return
        
        # ================= 步骤 3: 下降到抓取点 =================
        self._publish_status("STEP3_REACHING")
        self.get_logger().info("步骤 3/4: 正在到达抓取点...")
        
        try:
            target_pose = PoseStamped()
            target_pose.header.frame_id = frame_id
            target_pose.pose.position.x = target_x
            target_pose.pose.position.y = target_y
            target_pose.pose.position.z = target_z
            target_pose.pose.orientation.x = 1.0
            target_pose.pose.orientation.y = 0.0
            target_pose.pose.orientation.z = 0.0
            target_pose.pose.orientation.w = 6.123e-17
            
            self.left_arm.set_start_state_to_current_state()
            self.left_arm.set_goal_state(
                pose_stamped_msg=target_pose, 
                pose_link="openarm_left_hand_tcp"
            )
            
            reach_plan = self.left_arm.plan(
                single_plan_parameters=self._get_plan_params(5.0, 50)
            )
            
            if reach_plan:
                self.moveit.execute(reach_plan.trajectory, controllers=[])
                time.sleep(0.3)
        except Exception as e:
            self.get_logger().warn(f"步骤3 异常: {e}")
        
        # ================= 步骤 4: 闭合手爪 =================
        self._publish_status("STEP4_GRASPING")
        self.get_logger().info("步骤 4/4: 正在闭合手爪...")
        
        try:
            grasp_state = RobotState(robot_model)
            grasp_state.set_joint_group_positions("left_hand", [0.005, 0.005])
            
            self.left_hand.set_start_state_to_current_state()
            self.left_hand.set_goal_state(robot_state=grasp_state)
            
            grasp_plan = self.left_hand.plan(
                single_plan_parameters=self._get_plan_params(2.0, 20)
            )
            
            if grasp_plan:
                self.moveit.execute(grasp_plan.trajectory, controllers=[])
                time.sleep(1.0)  # 等待物理引擎稳定
        except Exception as e:
            self.get_logger().warn(f"步骤4 异常: {e}")
        
        # ================= 步骤 5: 抬起 =================
        self._publish_status("STEP5_LIFTING")
        self.get_logger().info("步骤 5/4: 正在抬起物体...")
        
        try:
            lift_pose = PoseStamped()
            lift_pose.header.frame_id = frame_id
            lift_pose.pose.position.x = target_x
            lift_pose.pose.position.y = target_y
            lift_pose.pose.position.z = target_z + self.lift_height
            lift_pose.pose.orientation.x = 1.0
            lift_pose.pose.orientation.y = 0.0
            lift_pose.pose.orientation.z = 0.0
            lift_pose.pose.orientation.w = 6.123e-17
            
            self.left_arm.set_start_state_to_current_state()
            self.left_arm.set_goal_state(
                pose_stamped_msg=lift_pose, 
                pose_link="openarm_left_hand_tcp"
            )
            
            lift_plan = self.left_arm.plan(
                single_plan_parameters=self._get_plan_params(5.0, 50)
            )
            
            if lift_plan:
                self.moveit.execute(lift_plan.trajectory, controllers=[])
        except Exception as e:
            self.get_logger().warn(f"步骤5 异常: {e}")
        
        # ================= 完成 =================
        self._publish_status("COMPLETED")
        self.get_logger().info(f"✅ 抓取 [{self.current_target_class}] 流程完成!")
        self.is_busy = False


def main():
    rclpy.init()
    node = YoloGraspPlanner()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("抓取规划器已停止")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
