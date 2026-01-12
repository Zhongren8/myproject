/**
 * @file aimoga_aubo_i10.hpp
 * @brief AUBO i10 机械臂控制封装类
 *
 * 提供统一的机械臂控制接口，包括：
 * - 规划器配置
 * - 场景管理（障碍物）
 * - 运动规划和执行
 */

#ifndef AIMOGA_AUBO_I10_HPP
#define AIMOGA_AUBO_I10_HPP

#include <memory>
#include <mutex>
#include <atomic>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/collision_object.hpp>

namespace aimoga
{

    class AuboI10
    {
    public:
        /**
         * @brief 构造函数（自动初始化TRRT规划器和桌面障碍物）
         * @param node ROS2 节点
         * @param planning_group 规划组名称，默认 "manipulator"
         * @note 只允许同时存在一个实例，若已有实例存在则报错退出
         */
        explicit AuboI10(std::shared_ptr<rclcpp::Node> node, const std::string &planning_group = "manipulator");

        /**
         * @brief 析构函数
         */
        ~AuboI10();

        /**
         * @brief 沿末端坐标系 Z 轴移动位姿
         * @param current_pose 当前位姿
         * @param distance 移动距离（米），正值为沿 Z 轴正方向
         * @return 移动后的目标位姿
         */
        geometry_msgs::msg::Pose moveAlongToolZ(const geometry_msgs::msg::Pose &current_pose, double distance);

        /**
         * @brief 设置速度和加速度缩放因子
         * @param velocity_scaling 速度缩放因子 (0.0-1.0)
         * @param acceleration_scaling 加速度缩放因子 (0.0-1.0)
         */
        void setScalingFactors(double velocity_scaling, double acceleration_scaling);

        /**
         * @brief 设置规划时间
         * @param seconds 规划时间（秒）
         */
        void setPlanningTime(double seconds);

        /**
         * @brief 获取 MoveGroupInterface 指针
         * @return MoveGroupInterface 指针
         */
        std::shared_ptr<moveit::planning_interface::MoveGroupInterface> getMoveGroup();

        /**
         * @brief 获取 PlanningSceneInterface 指针
         * @return PlanningSceneInterface 指针
         */
        std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> getPlanningSceneInterface();

        /**
         * @brief 获取当前末端位姿
         * @return 当前末端位姿
         */
        geometry_msgs::msg::Pose getCurrentPose();

        /**
         * @brief 移动到指定关节位置
         * @param joint_positions 关节位置向量
         * @return 是否成功
         */
        bool moveToJointPositions(const std::vector<double> &joint_positions);

        /**
         * @brief 移动到指定末端位姿
         * @param target_pose 目标位姿
         * @return 是否成功
         */
        bool moveToPose(const geometry_msgs::msg::Pose &target_pose);

        /**
         * @brief 执行笛卡尔路径
         * @param waypoints 路径点列表
         * @param eef_step 末端步长（米）
         * @param jump_threshold 跳跃阈值
         * @return 是否成功
         */
        bool executeCartesianPath(const std::vector<geometry_msgs::msg::Pose> &waypoints,
                                  double eef_step = 0.01,
                                  double jump_threshold = 0.0);

        /**
         * @brief 添加碰撞对象
         * @param collision_object 碰撞对象
         */
        void addCollisionObject(const moveit_msgs::msg::CollisionObject &collision_object);

        /**
         * @brief 移除碰撞对象
         * @param object_id 碰撞对象ID
         */
        void removeCollisionObject(const std::string &object_id);

        /**
         * @brief 打印机器人信息
         */
        void printRobotInfo();

    private:
        std::shared_ptr<rclcpp::Node> node_;
        std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
        std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> planning_scene_interface_;
        std::string planning_group_;

        // 单例检测：静态成员变量
        static std::atomic<bool> instance_exists_;
        static std::mutex instance_mutex_;

        /**
         * @brief 添加桌面碰撞对象
         */
        void addTableCollisionObject();

        /**
         * @brief 添加后方墙壁碰撞对象
         */
        void addWallCollisionObject();
    };

} // namespace aimoga

#endif // AIMOGA_AUBO_I10_HPP
