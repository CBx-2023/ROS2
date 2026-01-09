import os
import yaml
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution, Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

# --- 辅助函数：加载文件内容 ---
def load_file(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return file.read()
    except EnvironmentError:
        return None

# --- 辅助函数：加载 YAML ---
def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None

def generate_launch_description():
    # ---------------------------------------------------------
    # 1. 配置路径和变量
    # ---------------------------------------------------------
    moveit_config_pkg = 'openarm_moveit_config_n'
    description_pkg = 'openarm_description'
    
    # ---------------------------------------------------------
    # 2. 加载 MoveIt 参数 (解决 Kinematics 报错的关键)
    # ---------------------------------------------------------
    
    # A. 加载 Robot Description (URDF)
    # 我们使用 xacro 命令动态生成 URDF
    # 注意：这里假设 openarm.urdf.xacro 在 config 目录下 (标准 MoveIt 结构)
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution([FindPackageShare(moveit_config_pkg), "config", "openarm.urdf.xacro"]),
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    # B. 加载 Robot Description Semantic (SRDF)
    # 这是必须的，否则 MTC 不知道 "left_arm" 包含哪些关节
    robot_description_semantic_content = load_file(moveit_config_pkg, "config/openarm.srdf")
    robot_description_semantic = {"robot_description_semantic": robot_description_semantic_content}

    # C. 加载 Kinematics (运动学求解器配置)
    # 🌟 这一步解决了 "[WARN] No kinematics plugins defined" 🌟
    kinematics_yaml = load_yaml(moveit_config_pkg, "config/kinematics.yaml")
    robot_description_kinematics = {"robot_description_kinematics": kinematics_yaml}
    
    # D. (可选) 加载 OMPL 规划器配置
    ompl_yaml = load_yaml(moveit_config_pkg, "config/ompl_planning.yaml")
    ompl_planning = {"ompl": ompl_yaml}

    # ---------------------------------------------------------
    # 3. 组装参数字典
    # ---------------------------------------------------------
    mtc_node_params = {}
    mtc_node_params.update(robot_description)
    mtc_node_params.update(robot_description_semantic)
    mtc_node_params.update(robot_description_kinematics)
    mtc_node_params.update(ompl_planning)

    # ---------------------------------------------------------
    # 4. 定义节点和进程
    # ---------------------------------------------------------

    # [终端 1] 启动 MoveIt Demo (基础环境)
    moveit_pkg_path = FindPackageShare(moveit_config_pkg)
    moveit_demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([moveit_pkg_path, 'launch', 'demo.launch.py'])
        ]),
        launch_arguments={'use_fake_system': 'true'}.items()
    )

    # [终端 2] 启动 MuJoCo Bridge
    home_dir = os.environ['HOME']
    mujoco_script_dir = os.path.join(home_dir, 'ros2_ws/src/openarm_description/mujoco')
    mujoco_script_path = os.path.join(mujoco_script_dir, 'mujoco_bridge.py')
    
    mujoco_bridge = ExecuteProcess(
        cmd=['python3', mujoco_script_path],
        cwd=mujoco_script_dir, # 关键：确保能找到 xml 文件
        output='screen',
        name='mujoco_bridge'
    )

    # [终端 3] 启动 MTC Node (C++ 核心)
    # 现在它拥有了完整的 MoveIt 参数，能够进行 IK 求解了
    mtc_node = Node(
        package=description_pkg,
        executable='mtc_node',
        name='mtc_banana_picker',
        output='screen',
        parameters=[mtc_node_params] # 注入参数
    )

    # ---------------------------------------------------------
    # 5. 组织启动顺序
    # ---------------------------------------------------------
    return LaunchDescription([
        # 1. 启动 MoveIt
        moveit_demo,

        # 2. 延迟 3秒 启动 MuJoCo
        TimerAction(
            period=3.0,
            actions=[mujoco_bridge]
        ),

        # 3. 延迟 8秒 启动 MTC (等待 MoveIt 和 MuJoCo 就绪)
        TimerAction(
            period=8.0,
            actions=[mtc_node]
        ),
    ])
