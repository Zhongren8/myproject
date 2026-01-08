#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_visual_tools/moveit_visual_tools.h>

class MoveItControlNode : public rclcpp::Node
{
public:
    MoveItControlNode() : Node("moveit_control_node")
    {
        RCLCPP_INFO(this->get_logger(), "MoveIt2 控制节点启动中...");
    }

    void initialize()
    {
        // 等待MoveGroup服务就绪
        std::this_thread::sleep_for(std::chrono::seconds(2));

        try
        {
            // 初始化MoveGroup接口 - 使用manipulator作为规划组
            move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
                shared_from_this(), "manipulator");

            // 设置规划参数
            move_group_->setPlanningTime(10.0);
            move_group_->setMaxVelocityScalingFactor(0.1);
            move_group_->setMaxAccelerationScalingFactor(0.1);

            // 获取机器人信息
            const auto &joint_names = move_group_->getJointNames();
            const auto &link_names = move_group_->getLinkNames();

            RCLCPP_INFO(this->get_logger(), "======== 机器人信息 ========");
            RCLCPP_INFO(this->get_logger(), "规划组: %s", move_group_->getName().c_str());
            RCLCPP_INFO(this->get_logger(), "参考坐标系: %s",
                        move_group_->getPlanningFrame().c_str());
            RCLCPP_INFO(this->get_logger(), "末端执行器坐标系: %s",
                        move_group_->getEndEffectorLink().c_str());

            RCLCPP_INFO(this->get_logger(), "关节数量: %zu", joint_names.size());
            for (size_t i = 0; i < joint_names.size(); ++i)
            {
                RCLCPP_INFO(this->get_logger(), "  关节 %zu: %s", i, joint_names[i].c_str());
            }

            // 初始化Visual Tools用于RViz可视化
            visual_tools_ = std::make_shared<moveit_visual_tools::MoveItVisualTools>(
                shared_from_this(),
                "base_link",
                "moveit_visual_markers",
                move_group_->getRobotModel());

            visual_tools_->deleteAllMarkers();
            visual_tools_->loadRemoteControl();

            RCLCPP_INFO(this->get_logger(), "MoveIt2 控制节点已就绪");
            RCLCPP_INFO(this->get_logger(), "可以通过服务或话题发送运动命令");
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "初始化失败: %s", e.what());
            rclcpp::shutdown();
        }
    }

    // 移动到命名位置
    bool moveToNamedTarget(const std::string &target_name)
    {
        RCLCPP_INFO(this->get_logger(), "移动到命名位置: %s", target_name.c_str());

        move_group_->setNamedTarget(target_name);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        bool success = (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

        if (success)
        {
            RCLCPP_INFO(this->get_logger(), "规划成功，开始执行...");
            move_group_->execute(plan);
            RCLCPP_INFO(this->get_logger(), "执行完成");
            return true;
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "规划失败");
            return false;
        }
    }

    // 移动到指定关节位置
    bool moveToJointPositions(const std::vector<double> &joint_positions)
    {
        RCLCPP_INFO(this->get_logger(), "移动到指定关节位置");

        move_group_->setJointValueTarget(joint_positions);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        bool success = (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

        if (success)
        {
            RCLCPP_INFO(this->get_logger(), "规划成功，开始执行...");
            visualizePlan(plan);
            move_group_->execute(plan);
            RCLCPP_INFO(this->get_logger(), "执行完成");
            return true;
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "规划失败");
            return false;
        }
    }

    // 移动到指定笛卡尔位置
    bool moveToPose(const geometry_msgs::msg::Pose &target_pose)
    {
        RCLCPP_INFO(this->get_logger(), "移动到笛卡尔位置");

        move_group_->setPoseTarget(target_pose);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        bool success = (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

        if (success)
        {
            RCLCPP_INFO(this->get_logger(), "规划成功，开始执行...");
            visualizePlan(plan);
            move_group_->execute(plan);
            RCLCPP_INFO(this->get_logger(), "执行完成");
            return true;
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "规划失败");
            return false;
        }
    }

    // 执行笛卡尔路径规划
    bool executeCartesianPath(const std::vector<geometry_msgs::msg::Pose> &waypoints,
                              double eef_step = 0.01, double jump_threshold = 0.0)
    {
        RCLCPP_INFO(this->get_logger(), "规划笛卡尔路径，包含 %zu 个路径点", waypoints.size());

        moveit_msgs::msg::RobotTrajectory trajectory;
        double fraction = move_group_->computeCartesianPath(
            waypoints, eef_step, jump_threshold, trajectory);

        RCLCPP_INFO(this->get_logger(), "笛卡尔路径规划完成度: %.2f%%", fraction * 100.0);

        if (fraction > 0.9)
        { // 如果完成度超过90%
            moveit::planning_interface::MoveGroupInterface::Plan plan;
            plan.trajectory_ = trajectory;

            RCLCPP_INFO(this->get_logger(), "开始执行笛卡尔路径...");
            move_group_->execute(plan);
            RCLCPP_INFO(this->get_logger(), "执行完成");
            return true;
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "笛卡尔路径规划不完整，取消执行");
            return false;
        }
    }

    // 获取当前末端位姿
    geometry_msgs::msg::Pose getCurrentPose()
    {
        return move_group_->getCurrentPose().pose;
    }

    // 获取当前关节位置
    std::vector<double> getCurrentJointValues()
    {
        return move_group_->getCurrentJointValues();
    }

private:
    void visualizePlan(const moveit::planning_interface::MoveGroupInterface::Plan &plan)
    {
        if (visual_tools_)
        {
            visual_tools_->deleteAllMarkers();
            visual_tools_->publishTrajectoryLine(
                plan.trajectory_,
                move_group_->getRobotModel()->getJointModelGroup(move_group_->getName()));
            visual_tools_->trigger();
        }
    }

    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
    std::shared_ptr<moveit_visual_tools::MoveItVisualTools> visual_tools_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<MoveItControlNode>();
    // 初始化MoveIt接口（必须在shared_ptr创建后调用）
    node->initialize();
    // 创建多线程执行器
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);

    RCLCPP_INFO(node->get_logger(), "节点运行中，按 Ctrl+C 退出");
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
