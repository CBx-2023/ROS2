import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 因为 Python 脚本现在自己会加载 MoveIt 配置，
    # Launch 文件只需要负责把脚本跑起来就行了，不需要传巨型参数字典。
    
    planner_node = Node(
        package="openarm_description",    # 你的包名
        executable="banana_planner.py",   # 你的脚本名
        name="banana_planner",
        output="screen",
        parameters=[
            {"use_sim_time": True},       # 唯一需要传的参数：开启仿真时间
        ],
    )

    return LaunchDescription([
        planner_node
    ])