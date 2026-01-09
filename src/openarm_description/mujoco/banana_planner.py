#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, PoseStamped
from moveit.planning import MoveItPy, PlanRequestParameters
from moveit_configs_utils import MoveItConfigsBuilder
from moveit.core.robot_state import RobotState
from ament_index_python.packages import get_package_share_directory
import os
import yaml
import time

def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except Exception as e:
        print(f"Error loading yaml: {e}")
        return None

class BananaPlanner(Node):
    def __init__(self):
        super().__init__('banana_planner')

        # 1. 加载 MoveIt 配置
        try:
            builder = MoveItConfigsBuilder("openarm", package_name="openarm_moveit_config_n") \
                            .robot_description(file_path="config/openarm.urdf.xacro") \
                            .robot_description_semantic(file_path="config/openarm.srdf") \
                            .planning_scene_monitor(publish_robot_description=True, publish_robot_description_semantic=True)
            
            moveit_config_dict = builder.to_moveit_configs().to_dict()
        except Exception as e:
            self.get_logger().error(f"Builder 加载失败: {e}")
            return

        # 2. 注入 OMPL 配置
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

        # 3. 初始化 MoveItPy 组件
        try:
            self.moveit = MoveItPy(node_name="moveit_py", config_dict=moveit_config_dict)
            self.left_arm = self.moveit.get_planning_component("left_arm")
            self.left_hand = self.moveit.get_planning_component("left_hand")
            self.get_logger().info("✅ MoveItPy 初始化成功！")
        except Exception as e:
            self.get_logger().error(f"MoveItPy 初始化失败: {e}")
            return

        self.create_subscription(PointStamped, '/banana/target_point', self.plan_callback, 10)
        self.is_busy = False

    def get_plan_params(self, p_time=5.0, attempts=50):
        params = PlanRequestParameters(self.moveit, "ompl")
        params.planning_attempts = attempts
        params.planning_time = p_time
        params.planning_pipeline = "ompl"
        return params

    def plan_callback(self, _msg):
        if self.is_busy:
            return
        self.is_busy = True
        
        FIXED_X, FIXED_Y, FIXED_Z = 0.27, 0.3, 0.355
        self.get_logger().info(f"🍌 收到触发信号！目标点: [{FIXED_X}, {FIXED_Y}, {FIXED_Z}]")

        robot_model = self.moveit.get_robot_model()

        # --- 步骤 1: 张开手爪 ---
        self.get_logger().info("步骤 1: 正在张开手爪...")
        open_state = RobotState(robot_model)
        open_state.set_joint_group_positions("left_hand", [0.04, 0.04]) 
        
        self.left_hand.set_start_state_to_current_state()
        self.left_hand.set_goal_state(robot_state=open_state)
        
        open_plan = self.left_hand.plan(single_plan_parameters=self.get_plan_params(2.0, 20))
        if open_plan:
            # ✅ 修复 1：去掉组名和 blocking
            self.moveit.execute(open_plan.trajectory, controllers=[])
        
        # --- 步骤 2: Reach (抵达抓取点) ---
        self.get_logger().info("步骤 2: 正在抵达抓取点...")
        target_pose = PoseStamped()
        target_pose.header.frame_id = "openarm_body_link0"
        target_pose.pose.position.x = FIXED_X
        target_pose.pose.position.y = FIXED_Y
        target_pose.pose.position.z = FIXED_Z
        target_pose.pose.orientation.x, target_pose.pose.orientation.y, target_pose.pose.orientation.z, target_pose.pose.orientation.w = 1.0, 0.0, 0.0, 6.123e-17
        
        self.left_arm.set_start_state_to_current_state()
        self.left_arm.set_goal_state(pose_stamped_msg=target_pose, pose_link="openarm_left_hand_tcp")
        
        reach_plan = self.left_arm.plan(single_plan_parameters=self.get_plan_params(10.0, 100))
        if reach_plan:
             # ✅ 修复 2
            self.moveit.execute(reach_plan.trajectory, controllers=[])
        else:
            self.get_logger().error("抵达动作规划失败")
            self.is_busy = False
            return

        # --- 步骤 3: Grasp (闭合抓取) ---
        self.get_logger().info("步骤 3: 正在闭合手爪...")
        grasp_state = RobotState(robot_model)
        grasp_state.set_joint_group_positions("left_hand", [0.005, 0.005]) 
        
        self.left_hand.set_start_state_to_current_state()
        self.left_hand.set_goal_state(robot_state=grasp_state)
        
        grasp_plan = self.left_hand.plan(single_plan_parameters=self.get_plan_params(2.0, 20))
        if grasp_plan:
             # ✅ 修复 3
            self.moveit.execute(grasp_plan.trajectory, controllers=[])
        
        time.sleep(1.0) # 物理引擎稳定接触时间

        # --- 步骤 4: Lift (抬起) ---
        self.get_logger().info("步骤 4: 正在抬起...")
        target_pose.pose.position.z = FIXED_Z + 0.15
        self.left_arm.set_start_state_to_current_state()
        self.left_arm.set_goal_state(pose_stamped_msg=target_pose, pose_link="openarm_left_hand_tcp")
        
        lift_plan = self.left_arm.plan(single_plan_parameters=self.get_plan_params(5.0, 50))
        if lift_plan:
             # ✅ 修复 4
            self.moveit.execute(lift_plan.trajectory, controllers=[])

        self.get_logger().info("✅ 抓取流程全部完成！")
        self.is_busy = False

def main():
    rclpy.init()
    node = BananaPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
