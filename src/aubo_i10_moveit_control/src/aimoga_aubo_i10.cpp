/**
 * @file aimoga_aubo_i10.cpp
 * @brief AUBO i10 机械臂控制封装类实现
 */

#include "aubo_i10_moveit_control/aimoga_aubo_i10.hpp"
#include <thread>
#include <chrono>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

namespace aimoga
{
    // 静态成员变量定义
    std::atomic<bool> AuboI10::instance_exists_(false);
    std::mutex AuboI10::instance_mutex_;

    AuboI10::AuboI10(std::shared_ptr<rclcpp::Node> node, const std::string &planning_group)
        : node_(node), planning_group_(planning_group)
    {
        // 单例检测：确保只有一个实例存在
        {
            std::lock_guard<std::mutex> lock(instance_mutex_);
            if (instance_exists_.load())
            {
                RCLCPP_ERROR(node_->get_logger(),
                             "❌ 错误：已存在一个 AUBO i10 控制对象！");
                RCLCPP_ERROR(node_->get_logger(),
                             "❌ 不能同时有多个程序控制机械臂！");
                // 抛出异常而不是直接exit，以便正确清理资源
                throw std::runtime_error("已存在AUBO i10控制对象，不允许多实例");
            }
            instance_exists_.store(true);
        }

        RCLCPP_INFO(node_->get_logger(), "创建 AUBO i10 控制对象...");

        // 初始化 MoveGroupInterface
        move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_, planning_group_);

        // 初始化 PlanningSceneInterface
        planning_scene_interface_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();

        RCLCPP_INFO(node_->get_logger(), "✓ AUBO i10 控制对象创建完成");

        // 自动初始化：设置规划器为 TRRT
        move_group_->setPlannerId("TRRTkConfigDefault");
        RCLCPP_INFO(node_->get_logger(), "✓ 规划器: TRRTkConfigDefault");

        // 设置默认规划时间
        move_group_->setPlanningTime(10.0);

        // 添加桌面碰撞对象
        addTableCollisionObject();

        // 添加后方墙壁碰撞对象
        addWallCollisionObject();

        RCLCPP_INFO(node_->get_logger(), "✓ 机械臂控制环境初始化完成");

        // 设置默认速度和加速度缩放因子
        move_group_->setMaxVelocityScalingFactor(0.05);
        move_group_->setMaxAccelerationScalingFactor(0.05);
        RCLCPP_INFO(node_->get_logger(), "✓ 速度缩放: 0.05, 加速度缩放: 0.05");

        // 打印机器人信息
        RCLCPP_INFO(node_->get_logger(), "======== 机器人信息 ========");
        RCLCPP_INFO(node_->get_logger(), "规划组: %s", move_group_->getName().c_str());
        RCLCPP_INFO(node_->get_logger(), "参考坐标系: %s", move_group_->getPlanningFrame().c_str());
        RCLCPP_INFO(node_->get_logger(), "末端执行器: %s", move_group_->getEndEffectorLink().c_str());
        RCLCPP_INFO(node_->get_logger(), "规划算法: %s", move_group_->getPlannerId().c_str());
        RCLCPP_INFO(node_->get_logger(), "============================\n");
    }

    AuboI10::~AuboI10()
    {
        // 释放实例标记
        std::lock_guard<std::mutex> lock(instance_mutex_);
        instance_exists_.store(false);
        // 注意：在析构函数中避免使用可能已shutdown的node_
        if (node_ && rclcpp::ok())
        {
            RCLCPP_INFO(node_->get_logger(), "✓ AUBO i10 控制对象已销毁，释放实例锁");
        }
    }

    geometry_msgs::msg::Pose AuboI10::moveAlongToolZ(const geometry_msgs::msg::Pose &current_pose, double distance)
    {
        // 将四元数转换为旋转矩阵
        tf2::Quaternion q(
            current_pose.orientation.x,
            current_pose.orientation.y,
            current_pose.orientation.z,
            current_pose.orientation.w);

        tf2::Matrix3x3 rotation_matrix(q);

        // 获取末端坐标系的Z轴方向（旋转矩阵的第三列）
        tf2::Vector3 tool_z_axis = rotation_matrix.getColumn(2);

        // 沿末端Z轴移动
        geometry_msgs::msg::Pose target_pose = current_pose;
        target_pose.position.x += tool_z_axis.x() * distance;
        target_pose.position.y += tool_z_axis.y() * distance;
        target_pose.position.z += tool_z_axis.z() * distance;

        return target_pose;
    }

    void AuboI10::setScalingFactors(double velocity_scaling, double acceleration_scaling)
    {
        move_group_->setMaxVelocityScalingFactor(velocity_scaling);
        move_group_->setMaxAccelerationScalingFactor(acceleration_scaling);
        RCLCPP_INFO(node_->get_logger(), "✓ 速度缩放: %.2f, 加速度缩放: %.2f",
                    velocity_scaling, acceleration_scaling);
    }

    void AuboI10::setPlanningTime(double seconds)
    {
        move_group_->setPlanningTime(seconds);
    }

    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> AuboI10::getMoveGroup()
    {
        return move_group_;
    }

    std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> AuboI10::getPlanningSceneInterface()
    {
        return planning_scene_interface_;
    }

    geometry_msgs::msg::Pose AuboI10::getCurrentPose()
    {
        return move_group_->getCurrentPose().pose;
    }

    bool AuboI10::moveToJointPositions(const std::vector<double> &joint_positions)
    {
        RCLCPP_INFO(node_->get_logger(), "→ 移动到指定关节位置");

        move_group_->setJointValueTarget(joint_positions);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        bool success = (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

        if (success)
        {
            move_group_->execute(plan);
            RCLCPP_INFO(node_->get_logger(), "✓ 移动完成");
            return true;
        }

        RCLCPP_ERROR(node_->get_logger(), "✗ 规划失败");
        return false;
    }

    bool AuboI10::moveToPose(const geometry_msgs::msg::Pose &target_pose)
    {
        RCLCPP_INFO(node_->get_logger(), "→ 移动到目标位姿");

        move_group_->setPoseTarget(target_pose);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        bool success = (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

        if (success)
        {
            move_group_->execute(plan);
            RCLCPP_INFO(node_->get_logger(), "✓ 移动完成");
            return true;
        }

        RCLCPP_ERROR(node_->get_logger(), "✗ 规划失败");
        return false;
    }

    bool AuboI10::executeCartesianPath(const std::vector<geometry_msgs::msg::Pose> &waypoints,
                                       double eef_step,
                                       double jump_threshold)
    {
        RCLCPP_INFO(node_->get_logger(), "→ 规划笛卡尔路径 (%zu 个路径点)", waypoints.size());

        moveit_msgs::msg::RobotTrajectory trajectory;
        double fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);

        RCLCPP_INFO(node_->get_logger(), "→ 路径规划完成度: %.1f%%", fraction * 100.0);

        if (fraction > 0.99)
        {
            moveit::planning_interface::MoveGroupInterface::Plan plan;
            plan.trajectory_ = trajectory;
            move_group_->execute(plan);
            RCLCPP_INFO(node_->get_logger(), "✓ 路径执行完成");
            return true;
        }

        RCLCPP_WARN(node_->get_logger(), "✗ 路径规划不完整，取消执行");
        return false;
    }

    void AuboI10::addCollisionObject(const moveit_msgs::msg::CollisionObject &collision_object)
    {
        std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
        collision_objects.push_back(collision_object);
        planning_scene_interface_->addCollisionObjects(collision_objects);

        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        RCLCPP_INFO(node_->get_logger(), "✓ 已添加碰撞对象: %s", collision_object.id.c_str());
    }

    void AuboI10::removeCollisionObject(const std::string &object_id)
    {
        std::vector<std::string> object_ids;
        object_ids.push_back(object_id);
        planning_scene_interface_->removeCollisionObjects(object_ids);

        RCLCPP_INFO(node_->get_logger(), "✓ 已移除碰撞对象: %s", object_id.c_str());
    }

    void AuboI10::printRobotInfo()
    {
        RCLCPP_INFO(node_->get_logger(), "======== 机器人信息 ========");
        RCLCPP_INFO(node_->get_logger(), "规划组: %s", move_group_->getName().c_str());
        RCLCPP_INFO(node_->get_logger(), "参考坐标系: %s", move_group_->getPlanningFrame().c_str());
        RCLCPP_INFO(node_->get_logger(), "末端执行器: %s", move_group_->getEndEffectorLink().c_str());
        RCLCPP_INFO(node_->get_logger(), "规划算法: %s", move_group_->getPlannerId().c_str());
        RCLCPP_INFO(node_->get_logger(), "============================\n");
    }

    void AuboI10::addTableCollisionObject()
    {
        moveit_msgs::msg::CollisionObject table;
        table.header.frame_id = move_group_->getPlanningFrame();
        table.id = "table";

        // 定义桌面尺寸和位置（桌子抵着后墙）
        shape_msgs::msg::SolidPrimitive primitive;
        primitive.type = primitive.BOX;
        primitive.dimensions.resize(3);
        primitive.dimensions[primitive.BOX_X] = 0.9;  // 桌面长度 0.9m（从墙到机械臂前方）
        primitive.dimensions[primitive.BOX_Y] = 1.5;  // 桌面宽度 1.5m
        primitive.dimensions[primitive.BOX_Z] = 0.05; // 桌面厚度 5cm

        // 桌面位置（从墙 x=-0.3 延伸到 x=0.6，中心在 x=0.15）
        geometry_msgs::msg::Pose table_pose;
        table_pose.orientation.w = 1.0;
        table_pose.position.x = 0.15; // 桌子中心在机械臂前方15cm
        table_pose.position.y = 0.0;
        table_pose.position.z = -0.025; // 桌面顶部在 z=0，中心在 z=-0.025

        table.primitives.push_back(primitive);
        table.primitive_poses.push_back(table_pose);
        table.operation = table.ADD;

        std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
        collision_objects.push_back(table);
        planning_scene_interface_->addCollisionObjects(collision_objects);

        // 等待碰撞对象添加完成（优化为100ms）
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        RCLCPP_INFO(node_->get_logger(), "✓ 已添加桌面碰撞物体 (0.9m x 1.5m x 0.05m, 抵着后墙)");
    }

    void AuboI10::addWallCollisionObject()
    {
        moveit_msgs::msg::CollisionObject wall;
        wall.header.frame_id = move_group_->getPlanningFrame();
        wall.id = "back_wall";

        // 定义墙壁尺寸和位置
        shape_msgs::msg::SolidPrimitive primitive;
        primitive.type = primitive.BOX;
        primitive.dimensions.resize(3);
        primitive.dimensions[primitive.BOX_X] = 0.05; // 墙厚度 5cm
        primitive.dimensions[primitive.BOX_Y] = 2.0;  // 墙宽度 2m
        primitive.dimensions[primitive.BOX_Z] = 2.0;  // 墙高度 2m

        // 墙壁位置（在机械臂后方 x=-0.3m 处）
        geometry_msgs::msg::Pose wall_pose;
        wall_pose.orientation.w = 1.0;
        wall_pose.position.x = -0.3; // x轴负方向30cm
        wall_pose.position.y = 0.0;
        wall_pose.position.z = 1.0; // 墙中心高度1m

        wall.primitives.push_back(primitive);
        wall.primitive_poses.push_back(wall_pose);
        wall.operation = wall.ADD;

        std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
        collision_objects.push_back(wall);
        planning_scene_interface_->addCollisionObjects(collision_objects);

        // 等待碰撞对象添加完成
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        RCLCPP_INFO(node_->get_logger(), "✓ 已添加后方墙壁碰撞物体 (x=-0.3m, 2m x 2m x 0.05m)");
    }

} // namespace aimoga
