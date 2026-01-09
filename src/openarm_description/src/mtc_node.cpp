#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>

#if __has_include(<tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#else
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#endif
#include <tf2_eigen/tf2_eigen.hpp>

using namespace moveit::task_constructor;

class MTCBananaPicker : public rclcpp::Node {
public:
    MTCBananaPicker(const rclcpp::NodeOptions& options) : Node("mtc_banana_picker", options) {
        // 构造函数留空，初始化逻辑移到 initTask()
        // 因为 shared_from_this() 不能在构造函数中调用
    }

    void initTask() {
        task_.reset(); // 重置任务
        task_.stages()->setName("Pick Banana Task");
        
        // ✅ 修正 1: 使用 shared_from_this() 加载机器人模型
        task_.loadRobotModel(shared_from_this());

        const std::string arm_group_name = "left_arm";
        const std::string hand_group_name = "left_hand";
        const std::string hand_frame = "openarm_left_hand_tcp";

        // --- Solvers ---
        auto cartesian_planner = std::make_shared<solvers::CartesianPath>();
        cartesian_planner->setMaxVelocityScalingFactor(0.5);
        cartesian_planner->setMaxAccelerationScalingFactor(0.5);
        cartesian_planner->setStepSize(0.01);

        auto sampling_planner = std::make_shared<solvers::PipelinePlanner>(shared_from_this());

        // --- Stage 1: Current State ---
        auto stage_state_current = std::make_unique<stages::CurrentState>("current");
        task_.add(std::move(stage_state_current));

        // --- Stage 2: Open Hand ---
        auto stage_open_hand = std::make_unique<stages::MoveTo>("open hand", sampling_planner);
        stage_open_hand->setGroup(hand_group_name);
        stage_open_hand->setGoal("open");
        task_.add(std::move(stage_open_hand));

        // --- Stage 3: Connect ---
        // ✅ 修正 2: 显式构造 GroupPlannerVector，解决编译器的类型推导歧义
        stages::Connect::GroupPlannerVector planners;
        planners.push_back({arm_group_name, sampling_planner});
        
        auto stage_move_to_pick = std::make_unique<stages::Connect>("move to pick", planners);
        stage_move_to_pick->setTimeout(5.0);
        stage_move_to_pick->properties().configureInitFrom(Stage::PARENT);
        task_.add(std::move(stage_move_to_pick));

        // --- Stage 4: Pick Container ---
        auto grasp = std::make_unique<SerialContainer>("pick object");
        
        // 4.1 Approach
        {
            auto stage = std::make_unique<stages::MoveRelative>("approach object", cartesian_planner);
            stage->properties().set("marker_ns", "approach_object");
            stage->setGroup(arm_group_name);
            stage->setMinMaxDistance(0.05, 0.15);

            geometry_msgs::msg::Vector3Stamped vec;
            vec.header.frame_id = hand_frame;
            vec.vector.z = 0.1;
            stage->setDirection(vec);
            grasp->insert(std::move(stage));
        }

        // 4.2 & 4.3 Generate Pose & IK
// 4.2 & 4.3 Generate Pose & IK
        {
             // Generate Pose
             auto stage = std::make_unique<stages::GeneratePose>("generate pose");
             stage->properties().configureInitFrom(Stage::PARENT);
             stage->setMonitoredStage(task_.stages()->findChild("current"));
             
             geometry_msgs::msg::PoseStamped p;
             p.header.frame_id = "openarm_body_link0";
             p.pose.position.x = 0.27;
             p.pose.position.y = 0.30;
             p.pose.position.z = 0.34; // 黄金高度
             
             // 姿态：让 TCP Z轴朝下 (绕 Y 转 90度)
             tf2::Quaternion q;
             q.setRPY(0, M_PI/2, 0); 
             p.pose.orientation = tf2::toMsg(q);
             stage->setPose(p);

             // Compute IK
             // ✅ 修正 1: 使用 std::move(stage) 移交所有权给 ComputeIK
             auto wrapper = std::make_unique<stages::ComputeIK>("grasp pose IK", std::move(stage));
             wrapper->setMaxIKSolutions(8);
             wrapper->setMinSolutionDistance(1.0);
             wrapper->setIKFrame(hand_frame);
             wrapper->properties().configureInitFrom(Stage::PARENT, { "eef" });
             
             // ✅ 修正 2: 必须显式设置 IK 求解的组名！(之前漏了这行)
             wrapper->setGroup(arm_group_name); 

             // ❌ 删除下面这行！这就是导致报错的原因
             // wrapper->properties().set("target_pose", "generate pose"); 
             
             // Allow Collision
             auto allow_collision = std::make_unique<stages::ModifyPlanningScene>("allow collision");
             allow_collision->allowCollisions("banana",
                 task_.getRobotModel()->getJointModelGroup(hand_group_name)->getLinkModelNamesWithCollisionGeometry(),
                 true);
             
             grasp->insert(std::move(allow_collision));
             grasp->insert(std::move(wrapper));
        }

        // 4.5 Close Hand
        {
            auto stage = std::make_unique<stages::MoveTo>("close hand", sampling_planner);
            stage->setGroup(hand_group_name);
            stage->setGoal("close");
            grasp->insert(std::move(stage));
        }

        // 4.6 Attach Object
        {
            auto stage = std::make_unique<stages::ModifyPlanningScene>("attach object");
            stage->attachObject("banana", hand_frame);
            grasp->insert(std::move(stage));
        }

        // 4.7 Lift
        {
            auto stage = std::make_unique<stages::MoveRelative>("lift object", cartesian_planner);
            stage->setGroup(arm_group_name);
            stage->setMinMaxDistance(0.1, 0.3);
            
            geometry_msgs::msg::Vector3Stamped vec;
            vec.header.frame_id = "openarm_body_link0";
            vec.vector.z = 0.2;
            stage->setDirection(vec);
            grasp->insert(std::move(stage));
        }

        task_.add(std::move(grasp));
    }

    void doTask() {
        spawnObject();
        initTask(); // 在这里调用初始化

        try {
            task_.init();
        } catch (moveit::task_constructor::InitStageException& e) { // ✅ 修正 4: 完整命名空间
            RCLCPP_ERROR_STREAM(get_logger(), "任务初始化失败: " << e.what());
            return;
        }

        if (!task_.plan(5)) {
            RCLCPP_ERROR_STREAM(get_logger(), "任务规划失败!");
            return;
        }

        task_.introspection().publishSolution(*task_.solutions().front());

        auto result = task_.execute(*task_.solutions().front());
        if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
            RCLCPP_ERROR_STREAM(get_logger(), "任务执行失败!");
        } else {
            RCLCPP_INFO(get_logger(), "🎉 任务执行成功!");
        }
    }

private:
    moveit::task_constructor::Task task_;

    void spawnObject() {
        moveit::planning_interface::PlanningSceneInterface psi;
        moveit_msgs::msg::CollisionObject o;
        o.id = "banana";
        o.header.frame_id = "openarm_body_link0";
        o.primitives.resize(1);
        o.primitives[0].type = shape_msgs::msg::SolidPrimitive::SPHERE;
        o.primitives[0].dimensions = { 0.02 };
        o.primitive_poses.resize(1);
        o.primitive_poses[0].position.x = 0.27;
        o.primitive_poses[0].position.y = 0.30;
        o.primitive_poses[0].position.z = 0.34;
        o.operation = moveit_msgs::msg::CollisionObject::ADD;
        psi.applyCollisionObject(o);
        RCLCPP_INFO(get_logger(), "🍌 小球已生成到规划场景中");
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<MTCBananaPicker>(options);
    
    // 给一点时间让 ROS 网络连接
    std::this_thread::sleep_for(std::chrono::seconds(1));
    
    // 在主线程执行任务
    node->doTask();
    
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
