#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <geometry_msgs/msg/pose.hpp>

using namespace std::chrono_literals;

class MoveItTestMotion : public rclcpp::Node
{
public:
    MoveItTestMotion() : Node("moveit_test_motion")
    {
        RCLCPP_INFO(this->get_logger(), "MoveIt2 测试运动节点启动中...");
    }

    void initialize()
    {
        // 等待MoveGroup服务就绪
        std::this_thread::sleep_for(3s);

        try
        {
            // 初始化MoveGroup接口
            move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
                shared_from_this(), "manipulator");

            move_group_->setPlanningTime(10.0);
            move_group_->setMaxVelocityScalingFactor(0.2);
            move_group_->setMaxAccelerationScalingFactor(0.2);

            // 初始化可视化工具
            visual_tools_ = std::make_shared<moveit_visual_tools::MoveItVisualTools>(
                shared_from_this(),
                "base_link",
                "moveit_visual_markers",
                move_group_->getRobotModel());

            visual_tools_->deleteAllMarkers();
            visual_tools_->loadRemoteControl();

            RCLCPP_INFO(this->get_logger(), "初始化完成，3秒后开始执行测试运动...");
            std::this_thread::sleep_for(3s);

            // 执行测试序列
            executeTestSequence();
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "错误: %s", e.what());
        }
    }

private:
    void executeTestSequence()
    {
        RCLCPP_INFO(this->get_logger(), "\n========== 开始测试序列 ==========\n");

        // 测试1: 移动到Home位置（如果SRDF中有定义）
        RCLCPP_INFO(this->get_logger(), "测试 1: 移动到Home位置");
        if (moveToNamedTarget("home"))
        {
            RCLCPP_INFO(this->get_logger(), "✓ 测试 1 完成\n");
            std::this_thread::sleep_for(2s);
        }

        // 测试2: 关节空间运动 - 移动到指定关节位置
        RCLCPP_INFO(this->get_logger(), "测试 2: 关节空间运动");
        std::vector<double> joint_positions_1 = {0.0, -0.5, 0.5, -0.5, 0.5, 0.0};
        if (moveToJointPositions(joint_positions_1))
        {
            RCLCPP_INFO(this->get_logger(), "✓ 测试 2 完成\n");
            std::this_thread::sleep_for(2s);
        }

        // 测试3: 再次移动到不同的关节位置
        RCLCPP_INFO(this->get_logger(), "测试 3: 关节空间运动 - 位置2");
        std::vector<double> joint_positions_2 = {0.5, -1.0, 1.0, -1.0, 1.0, 0.5};
        if (moveToJointPositions(joint_positions_2))
        {
            RCLCPP_INFO(this->get_logger(), "✓ 测试 3 完成\n");
            std::this_thread::sleep_for(2s);
        }

        // 测试4: 笛卡尔空间运动 - 相对当前位置移动
        RCLCPP_INFO(this->get_logger(), "测试 4: 笛卡尔空间运动");
        geometry_msgs::msg::Pose current_pose = move_group_->getCurrentPose().pose;
        geometry_msgs::msg::Pose target_pose = current_pose;
        target_pose.position.z += 0.1; // 向上移动10cm

        if (moveToPose(target_pose))
        {
            RCLCPP_INFO(this->get_logger(), "✓ 测试 4 完成\n");
            std::this_thread::sleep_for(2s);
        }

        // 测试5: 笛卡尔路径规划 - 画一个正方形
        RCLCPP_INFO(this->get_logger(), "测试 5: 笛卡尔路径 - 画正方形");
        std::vector<geometry_msgs::msg::Pose> waypoints;

        geometry_msgs::msg::Pose start_pose = move_group_->getCurrentPose().pose;
        waypoints.push_back(start_pose);

        // 正方形的4个角
        geometry_msgs::msg::Pose corner1 = start_pose;
        corner1.position.y += 0.05;
        waypoints.push_back(corner1);

        geometry_msgs::msg::Pose corner2 = corner1;
        corner2.position.z += 0.05;
        waypoints.push_back(corner2);

        geometry_msgs::msg::Pose corner3 = corner2;
        corner3.position.y -= 0.05;
        waypoints.push_back(corner3);

        geometry_msgs::msg::Pose corner4 = corner3;
        corner4.position.z -= 0.05;
        waypoints.push_back(corner4);

        if (executeCartesianPath(waypoints))
        {
            RCLCPP_INFO(this->get_logger(), "✓ 测试 5 完成\n");
            std::this_thread::sleep_for(2s);
        }

        // 测试6: 返回Home位置
        RCLCPP_INFO(this->get_logger(), "测试 6: 返回Home位置");
        if (moveToNamedTarget("home"))
        {
            RCLCPP_INFO(this->get_logger(), "✓ 测试 6 完成\n");
        }

        RCLCPP_INFO(this->get_logger(), "\n========== 测试序列完成 ==========\n");
        RCLCPP_INFO(this->get_logger(), "所有测试运动已执行完毕");
    }

    bool moveToNamedTarget(const std::string &target_name)
    {
        move_group_->setNamedTarget(target_name);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        bool success = (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

        if (success)
        {
            visualizePlan(plan);
            move_group_->execute(plan);
            return true;
        }
        return false;
    }

    bool moveToJointPositions(const std::vector<double> &joint_positions)
    {
        move_group_->setJointValueTarget(joint_positions);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        bool success = (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

        if (success)
        {
            visualizePlan(plan);
            move_group_->execute(plan);
            return true;
        }
        return false;
    }

    bool moveToPose(const geometry_msgs::msg::Pose &target_pose)
    {
        move_group_->setPoseTarget(target_pose);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        bool success = (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

        if (success)
        {
            visualizePlan(plan);
            move_group_->execute(plan);
            return true;
        }
        return false;
    }

    bool executeCartesianPath(const std::vector<geometry_msgs::msg::Pose> &waypoints)
    {
        moveit_msgs::msg::RobotTrajectory trajectory;
        double fraction = move_group_->computeCartesianPath(
            waypoints, 0.01, 0.0, trajectory);

        RCLCPP_INFO(this->get_logger(), "笛卡尔路径完成度: %.2f%%", fraction * 100.0);

        if (fraction > 0.8)
        {
            moveit::planning_interface::MoveGroupInterface::Plan plan;
            plan.trajectory_ = trajectory;

            visualizePlan(plan);
            move_group_->execute(plan);
            return true;
        }
        return false;
    }

    void visualizePlan(const moveit::planning_interface::MoveGroupInterface::Plan &plan)
    {
        visual_tools_->deleteAllMarkers();
        visual_tools_->publishTrajectoryLine(
            plan.trajectory_,
            move_group_->getRobotModel()->getJointModelGroup(move_group_->getName()));
        visual_tools_->trigger();
    }

    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
    std::shared_ptr<moveit_visual_tools::MoveItVisualTools> visual_tools_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<MoveItTestMotion>();

    // 初始化MoveIt接口（必须在shared_ptr创建后调用）
    node->initialize();

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);

    // 启动节点运行一段时间后自动退出
    std::thread([&executor]()
                { executor.spin(); })
        .detach();

    std::this_thread::sleep_for(60s); // 60秒后退出

    rclcpp::shutdown();
    return 0;
}
