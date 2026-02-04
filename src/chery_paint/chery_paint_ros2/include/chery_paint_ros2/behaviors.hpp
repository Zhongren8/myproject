/**
 * @file behaviors.hpp
 * @brief 行为树行为定义 - 基于 BehaviorTree.CPP
 *
 * 包含四个核心行为：
 * 1. MoveToNamedPose - 移动到命名位姿
 * 2. GetPaintTrajectory - 获取喷漆轨迹（通过服务）
 * 3. ExecutePaintTrajectory - 执行喷漆轨迹
 * 4. DelayAction - 延时动作（XML中注册为WaitSeconds）
 */

#pragma once

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <mecheye_ros_interface/srv/capture_textured_point_cloud.hpp>
#include <mecheye_ros_interface/srv/capture_color_image.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

#include "chery_paint_ros2/moveit_interface.hpp"
#include "chery_paint_msg/srv/get_paint_trajectory.hpp"
#include "chery_paint_msg/srv/send_command.hpp"
#include "chery_paint_msg/srv/publish_point_cloud.hpp"
#include "chery_paint_msg/srv/publish_trajectory.hpp"
#include "chery_paint_msg/srv/save_trajectory.hpp"

#include <string>
#include <vector>
#include <memory>
#include <chrono>
#include <future>

// ============================================================================
// 行为1: 移动到命名位姿
// ============================================================================

/**
 * @brief 移动到命名位姿的行为
 *
 * 从ROS参数服务器读取预定义的关节位姿，执行关节空间运动。
 *
 * 输入端口:
 *   - pose_name: 位姿名称 (如 "home", "pre_paint")
 *
 * 黑板变量:
 *   - moveit_interface: MoveItInterface::Ptr
 *   - node: rclcpp::Node::SharedPtr
 */
class MoveToNamedPose : public BT::StatefulActionNode
{
public:
    MoveToNamedPose(const std::string &name, const BT::NodeConfig &config);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    std::string pose_name_;
    std::vector<double> target_joint_positions_;
    bool execution_started_;
    std::future<bool> execution_future_;
};

// ============================================================================
// 行为2: 获取喷漆轨迹（通过服务）
// ============================================================================

namespace chery_paint
{

/**
 * @brief 获取喷漆轨迹的行为
 *
 * 通过服务调用从轨迹服务节点获取轨迹数据，存入黑板供后续行为使用。
 *
 * 输入端口:
 *   - trajectory_name: 轨迹名称（不含.csv后缀）
 *   - timeout: 服务超时时间（秒），默认5.0
 *
 * 输出端口:
 *   - waypoints: 轨迹点数组
 */
class GetPaintTrajectory : public BT::StatefulActionNode
{
public:
    GetPaintTrajectory(const std::string &name, 
                       const BT::NodeConfig &config,
                       rclcpp::Node::SharedPtr node);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Client<chery_paint_msg::srv::GetPaintTrajectory>::SharedPtr client_;
    std::string trajectory_name_;
    double service_timeout_;
    std::chrono::steady_clock::time_point request_time_;
    std::shared_future<chery_paint_msg::srv::GetPaintTrajectory::Response::SharedPtr> future_result_;
};

// ============================================================================
// 行为: 计算喷漆轨迹（基于点云配准）
// ============================================================================

/**
 * @brief 根据点云数据计算喷漆轨迹的行为
 *
 * 使用 NICP 算法对左右点云进行配准，计算变换矩阵，
 * 然后将基准轨迹转换到当前工件坐标系，输出机械臂执行的轨迹点。
 *
 * 输入端口:
 *   - left_point_cloud: 左侧点云数据
 *   - right_point_cloud: 右侧点云数据
 *   - timeout: 计算超时时间（秒），默认30.0
 *
 * 输出端口:
 *   - waypoints: 计算出的轨迹点数组
 */
class CalculatePaintTrajectory : public BT::StatefulActionNode
{
public:
    CalculatePaintTrajectory(const std::string &name, 
                             const BT::NodeConfig &config,
                             rclcpp::Node::SharedPtr node);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    rclcpp::Node::SharedPtr node_;
    double timeout_;
    std::chrono::steady_clock::time_point start_time_;
    
    // 服务客户端（发送给持续发布节点）
    rclcpp::Client<chery_paint_msg::srv::PublishPointCloud>::SharedPtr cloud_client_;
    rclcpp::Client<chery_paint_msg::srv::PublishTrajectory>::SharedPtr trajectory_client_;
    
    // 异步计算
    std::future<bool> compute_future_;
    std::vector<geometry_msgs::msg::Pose> computed_waypoints_;
    bool computation_started_;
    
    // 核心计算函数
    bool computeTrajectoryFromPointClouds(
        const sensor_msgs::msg::PointCloud2::SharedPtr& left_cloud,
        const sensor_msgs::msg::PointCloud2::SharedPtr& right_cloud,
        std::vector<geometry_msgs::msg::Pose>& waypoints,
        sensor_msgs::msg::PointCloud2::SharedPtr& downsampled_cloud_out);
    
    // 验证函数
    bool validateAgainstIdealTrajectory(const std::vector<geometry_msgs::msg::Pose>& waypoints);
};

}  // namespace chery_paint

// ============================================================================
// 行为3: 轨迹记录控制
// ============================================================================

namespace chery_paint
{

/**
 * @brief 控制轨迹记录的行为
 *
 * 通过服务调用控制轨迹记录节点的记录行为（开始/停止/重置）。
 *
 * 输入端口:
 *   - command: 控制命令（start/stop/reset）
 *   - timeout: 服务超时时间（秒），默认5.0
 */
class ToggleTrajectoryRecording : public BT::StatefulActionNode
{
public:
    ToggleTrajectoryRecording(const std::string &name, 
                              const BT::NodeConfig &config,
                              rclcpp::Node::SharedPtr node);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Client<chery_paint_msg::srv::SendCommand>::SharedPtr client_;
    std::string command_;
    double service_timeout_;
    std::chrono::steady_clock::time_point request_time_;
    std::shared_future<chery_paint_msg::srv::SendCommand::Response::SharedPtr> future_result_;
};

/**
 * @brief 控制可视化发布的行为
 *
 * 通过服务调用控制点云和轨迹发布节点的发布行为（开始/停止/重置）。
 *
 * 输入端口:
 *   - command: 控制命令（start/stop/reset/start_with_reset/stop_with_reset）
 *   - timeout: 服务超时时间（秒），默认5.0
 */
class ToggleVisualizationPublishing : public BT::StatefulActionNode
{
public:
    ToggleVisualizationPublishing(const std::string &name, 
                                  const BT::NodeConfig &config,
                                  rclcpp::Node::SharedPtr node);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Client<chery_paint_msg::srv::SendCommand>::SharedPtr client_;
    std::string command_;
    double service_timeout_;
    std::chrono::steady_clock::time_point request_time_;
    std::shared_future<chery_paint_msg::srv::SendCommand::Response::SharedPtr> future_result_;
};

}  // namespace chery_paint

// ============================================================================
// 行为4: 执行喷漆轨迹
// ============================================================================

/**
 * @brief 执行喷漆轨迹的行为
 *
 * 从黑板获取轨迹点（通过 GetPaintTrajectory 行为获取），
 * 规划笛卡尔路径并执行，支持速度调制（转弯减速）和退出点添加。
 *
 * 输入端口:
 *   - waypoints: 轨迹点数组（从黑板获取）
 *   - cartesian_speed: 笛卡尔速度 (m/s)，默认0.05
 *
 * 黑板变量:
 *   - moveit_interface: MoveItInterface::Ptr
 *   - node: rclcpp::Node::SharedPtr
 */
class ExecutePaintTrajectory : public BT::StatefulActionNode
{
public:
    ExecutePaintTrajectory(const std::string &name, const BT::NodeConfig &config);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    std::vector<geometry_msgs::msg::Pose> waypoints_;
    bool execution_started_;
    std::future<bool> execution_future_;
    std::string original_end_effector_;  // @@@保存原始末端执行器，用于恢复
};

// ============================================================================
// 行为5: 延时动作
// ============================================================================

/**
 * @brief 延时动作（注册为WaitSeconds避免与内置Delay冲突）
 *
 * 输入端口:
 *   - delay_seconds: 延时秒数
 */
class DelayAction : public BT::StatefulActionNode
{
public:
    DelayAction(const std::string &name, const BT::NodeConfig &config);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    double delay_seconds_;
    std::chrono::steady_clock::time_point start_time_;
};

// ============================================================================
// 行为5: 获取点云
// ============================================================================

/**
 * @brief 获取点云的行为
 *
 * 触发相机拍照并获取最新的点云数据。
 * 订阅 /mechmind/point_cloud 话题，调用 /capture_textured_point_cloud 服务，
 * 等待新的点云数据到达。
 *
 * 输出端口:
 *   - point_cloud: sensor_msgs::msg::PointCloud2::SharedPtr (点云数据)
 *
 * 黑板变量:
 *   - node: rclcpp::Node::SharedPtr
 */
class CapturePointCloud : public BT::StatefulActionNode
{
public:
    CapturePointCloud(const std::string &name, const BT::NodeConfig &config);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr point_cloud_sub_;
    rclcpp::Client<mecheye_ros_interface::srv::CaptureTexturedPointCloud>::SharedPtr capture_client_;
    rclcpp::Client<chery_paint_msg::srv::PublishPointCloud>::SharedPtr cloud_publish_client_;
    
    // TF2 坐标变换
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    
    sensor_msgs::msg::PointCloud2::SharedPtr latest_point_cloud_;
    std::chrono::steady_clock::time_point service_request_time_;
    bool point_cloud_received_;
    bool service_called_;
    bool tf_acquisition_failed_;  // TF获取失败标志
    std::shared_future<mecheye_ros_interface::srv::CaptureTexturedPointCloud::Response::SharedPtr> future_result_;
    
    void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
};

// ============================================================================
// 行为: 获取彩色图像
// ============================================================================

/**
 * @brief 获取彩色图像的行为
 *
 * 触发相机拍照并获取最新的彩色图像数据。
 * 1. 订阅 /mechmind/color_image 话题
 * 2. 调用 /capture_color_image 服务触发相机拍照
 * 3. 等待新的图像数据到达
 *
 * 输出端口:
 *   - color_image: sensor_msgs::msg::Image::SharedPtr (彩色图像数据)
 *
 * 黑板变量:
 *   - node: rclcpp::Node::SharedPtr
 */
class CaptureColorImage : public BT::StatefulActionNode
{
public:
    CaptureColorImage(const std::string &name, const BT::NodeConfig &config);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Client<mecheye_ros_interface::srv::CaptureColorImage>::SharedPtr capture_client_;
    
    sensor_msgs::msg::Image::SharedPtr latest_image_;
    std::chrono::steady_clock::time_point service_request_time_;
    bool image_received_;
    bool service_called_;
    std::shared_future<mecheye_ros_interface::srv::CaptureColorImage::Response::SharedPtr> future_result_;
    
    void colorImageCallback(const sensor_msgs::msg::Image::SharedPtr msg);
};

// ============================================================================
// 行为7: 从文件读取轨迹
// ============================================================================

/**
 * @brief 从YAML文件读取喷漆轨迹
 * 
 * 读取保存的轨迹文件（由CalculatePaintTrajectory保存），
 * 避免重复拍照和计算，加快测试迭代。
 * 
 * 输入端口:
 *   - file_path: 轨迹文件路径，默认 "/home/xuhongwei/AUBO_i10/temp/last_trajectory.yaml"
 * 
 * 输出端口:
 *   - waypoints: 读取的轨迹点数组
 */
class ReadPaintTrajectoryFromFile : public BT::SyncActionNode
{
public:
    ReadPaintTrajectoryFromFile(const std::string &name, 
                                 const BT::NodeConfig &config,
                                 rclcpp::Node::SharedPtr node);

    static BT::PortsList providedPorts();

    BT::NodeStatus tick() override;

private:
    rclcpp::Node::SharedPtr node_;
    
    bool readTrajectoryFromYAML(
        const std::string& file_path,
        std::vector<geometry_msgs::msg::Pose>& waypoints);
};

// ============================================================================
// 行为8: 保存点云到本地文件
// ============================================================================

/**
 * @brief 保存点云到本地文件的行为
 *
 * 从黑板读取两个点云数据（左、右），创建以日期时间命名的文件夹，
 * 保存为 PCD 文件格式（left.pcd, right.pcd）。
 *
 * 输入端口:
 *   - left_point_cloud: sensor_msgs::msg::PointCloud2::SharedPtr (左侧点云)
 *   - right_point_cloud: sensor_msgs::msg::PointCloud2::SharedPtr (右侧点云)
 *   - save_directory: std::string (保存根目录，默认: /home/xuhongwei/AUBO_i10/point_cloud_data)
 *
 * 黑板变量:
 *   - node: rclcpp::Node::SharedPtr
 */
class SavePointCloud : public BT::SyncActionNode
{
public:
    SavePointCloud(const std::string &name, const BT::NodeConfig &config);

    static BT::PortsList providedPorts();

    BT::NodeStatus tick() override;

private:
    std::string generateTimestampFolder(const std::string &base_dir);
    bool createDirectory(const std::string &path);
    bool savePointCloudToPCD(
        const sensor_msgs::msg::PointCloud2::SharedPtr &cloud_msg,
        const std::string &filename);
    bool saveColorImageToPNG(
        const sensor_msgs::msg::Image::SharedPtr &image_msg,
        const std::string &filename);
    bool visualizeAndConfirm(
        const sensor_msgs::msg::PointCloud2::SharedPtr &left_cloud_msg,
        const sensor_msgs::msg::PointCloud2::SharedPtr &right_cloud_msg,
        const rclcpp::Node::SharedPtr &node);
};

// ============================================================================
// 注册行为到工厂
// ============================================================================

/**
 * @brief 注册所有行为到BehaviorTree工厂（不包括需要ROS节点的行为）
 * @param factory BehaviorTree工厂引用
 */
void registerBehaviors(BT::BehaviorTreeFactory &factory);

/**
 * @brief 注册所有行为到BehaviorTree工厂（包括需要ROS节点的行为）
 * @param factory BehaviorTree工厂引用
 * @param node ROS节点指针
 */
void registerBehaviorsWithNode(BT::BehaviorTreeFactory &factory, rclcpp::Node::SharedPtr node);

