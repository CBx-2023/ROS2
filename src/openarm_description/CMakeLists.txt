cmake_minimum_required(VERSION 3.8)
project(openarm_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. 查找所有必要的依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(moveit_task_constructor_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)

# 2. 安装 Python 脚本 (保留你原有的配置)
install(PROGRAMS
  mujoco/banana_detector.py
  mujoco/banana_planner.py
  mujoco/mujoco_ros_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

# 3. 安装资源目录 (launch, config, urdf 等)
install(DIRECTORY launch meshes rviz urdf config
  DESTINATION share/${PROJECT_NAME}
)

# 4. 编译 MTC C++ 节点
add_executable(mtc_node src/mtc_node.cpp)

# 强制使用 C++17 (MoveIt2 需要)
target_compile_features(mtc_node PUBLIC cxx_std_17)

# 关键修复：使用 ament_target_dependencies 统一管理所有 ROS 依赖
# 这会自动处理 include 路径和 library 链接，解决 ld returned 1 exit status 错误
ament_target_dependencies(mtc_node
  rclcpp
  moveit_core
  moveit_ros_planning_interface
  moveit_task_constructor_core
  moveit_task_constructor_msgs
  tf2_geometry_msgs
  tf2_eigen
)

# 5. 安装 C++ 可执行文件
install(TARGETS mtc_node
  DESTINATION lib/${PROJECT_NAME}
)

# 6.最后调用 ament_package (必须在最后!)
ament_package()
