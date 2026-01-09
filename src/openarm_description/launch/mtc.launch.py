import os
import yaml
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution, Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

def load_file(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return file.read()
    except EnvironmentError:
        return None

def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None

def generate_launch_description():
    moveit_config_pkg = 'openarm_moveit_config_n'
    description_pkg = 'openarm_description'

    # 1. 加载 Robot Description (URDF)
    # ✅ 修复：添加 on_stderr='ignore' 忽略 xacro 警告，防止 crash
    # 同时指向源文件 v10.urdf.xacro
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution([FindPackageShare(description_pkg), "urdf", "robot", "v10.urdf.xacro"]),
        ],
        on_stderr='ignore'
    )
    robot_description = {"robot_description": robot_description_content}

    # 2. 加载 SRDF
    robot_description_semantic_content = load_file(moveit_config_pkg, "config/openarm.srdf")
    robot_description_semantic = {"robot_description_semantic": robot_description_semantic_content}

    # 3. 加载 Kinematics
    kinematics_yaml = load_yaml(moveit_config_pkg, "config/kinematics.yaml")
    
    # 4. 加载 OMPL
    ompl_yaml = load_yaml(moveit_config_pkg, "config/ompl_planning.yaml")

    # 5. 组合参数
    mtc_node_params = {}
    mtc_node_params.update(robot_description)
    mtc_node_params.update(robot_description_semantic)
    mtc_node_params.update({"robot_description_kinematics": kinematics_yaml})
    mtc_node_params.update({"ompl": ompl_yaml})

    # 6. 定义 MTC 节点
    mtc_node = Node(
        package=description_pkg,
        executable='mtc_node',
        name='mtc_banana_picker',
        output='screen',
        parameters=[mtc_node_params]
    )

    return LaunchDescription([mtc_node])
