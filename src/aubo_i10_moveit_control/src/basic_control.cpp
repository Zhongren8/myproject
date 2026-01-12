#include <memory>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include "aubo_i10_moveit_control/aimoga_aubo_i10.hpp"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    // 创建节点
    auto node = std::make_shared<rclcpp::Node>("moveit_control_node");
    RCLCPP_INFO(node->get_logger(), "MoveIt2 控制节点启动...");

    try
    {
        // 创建 AUBO i10 控制对象（自动初始化所有设置）
        auto robot = std::make_shared<aimoga::AuboI10>(node);

        // 启动后台spin线程
        std::thread spin_thread([&]()
                                { rclcpp::spin(node); });

        // 步骤1: 关节空间移动
        RCLCPP_INFO(node->get_logger(), "[步骤1/4] 关节空间移动");
        std::vector<double> joint_positions = robot->getMoveGroup()->getCurrentJointValues();
        if (joint_positions.size() >= 6)
        {
            joint_positions[0] += 0.5;
            joint_positions[1] -= 0.3;
            joint_positions[2] += 0.4;
        }
        if (!robot->moveToJointPositions(joint_positions))
        {
            RCLCPP_ERROR(node->get_logger(), "关节空间移动失败");
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // 步骤2: 笛卡尔空间移动
        RCLCPP_INFO(node->get_logger(), "[步骤2/4] 笛卡尔空间移动");
        geometry_msgs::msg::Pose current_pose = robot->getCurrentPose();
        std::vector<geometry_msgs::msg::Pose> waypoints1;
        geometry_msgs::msg::Pose target_pose = current_pose;
        target_pose.position.x += 0.1;
        waypoints1.push_back(target_pose);
        target_pose.position.y += 0.1;
        waypoints1.push_back(target_pose);
        if (!robot->executeCartesianPath(waypoints1))
        {
            RCLCPP_ERROR(node->get_logger(), "笛卡尔空间移动失败");
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // 步骤3: 末端进刀（沿末端坐标系Z轴向前 -10cm）
        RCLCPP_INFO(node->get_logger(), "[步骤3/4] 末端进刀（沿末端坐标系Z轴）");
        current_pose = robot->getCurrentPose();
        std::vector<geometry_msgs::msg::Pose> waypoints2;
        target_pose = robot->moveAlongToolZ(current_pose, -0.10); // 沿末端Z轴负方向移动10cm
        waypoints2.push_back(target_pose);
        if (!robot->executeCartesianPath(waypoints2))
        {
            RCLCPP_ERROR(node->get_logger(), "末端进刀失败");
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // 步骤4: 末端退刀（沿末端坐标系Z轴向后 +10cm）
        RCLCPP_INFO(node->get_logger(), "[步骤4/4] 末端退刀（沿末端坐标系Z轴）");
        current_pose = robot->getCurrentPose();
        std::vector<geometry_msgs::msg::Pose> waypoints3;
        target_pose = robot->moveAlongToolZ(current_pose, 0.10); // 沿末端Z轴正方向移动10cm
        waypoints3.push_back(target_pose);
        if (!robot->executeCartesianPath(waypoints3))
        {
            RCLCPP_ERROR(node->get_logger(), "末端退刀失败");
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));
        RCLCPP_INFO(node->get_logger(), "所有移动步骤完成，程序结束。");

        // 正确关闭：先停止spin，再等待线程结束
        rclcpp::shutdown();
        if (spin_thread.joinable())
        {
            spin_thread.join();
        }
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(node->get_logger(), "❌ 发生异常: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    return 0;
}
