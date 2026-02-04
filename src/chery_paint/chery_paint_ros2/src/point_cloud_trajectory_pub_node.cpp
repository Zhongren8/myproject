/**
 * @file point_cloud_trajectory_pub_node.cpp
 * @brief 点云和轨迹持续发布节点
 * 
 * 提供服务来接收和控制点云、轨迹数据的发布：
 * - /publish_point_cloud: 接收降采样点云并持续发布到 /down_sampled_point_cloud
 * - /publish_trajectory: 接收轨迹并持续发布到 /calculated_paint_trajectory (Path) 和 /calculated_paint_trajectory_poses (PoseArray坐标轴)
 * - /publish_trajectory_pull_up: 接收抬高轨迹并持续发布
 * - ~/send_command: 控制发布行为 (start/stop/reset/start_with_reset/stop_with_reset)
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <chery_paint_msg/srv/publish_point_cloud.hpp>
#include <chery_paint_msg/srv/publish_trajectory.hpp>
#include <chery_paint_msg/srv/send_command.hpp>
#include <memory>
#include <mutex>

class PointCloudTrajectoryPublisher : public rclcpp::Node
{
public:
    PointCloudTrajectoryPublisher()
        : Node("point_cloud_trajectory_publisher"), publishing_enabled_(true)
    {
        // 创建发布器
        cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "down_sampled_point_cloud", 10);
        path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
            "calculated_paint_trajectory", 10);
        poses_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
            "calculated_paint_trajectory_poses", 10);
        
        // 抬高后的轨迹发布器
        path_pull_up_pub_ = this->create_publisher<nav_msgs::msg::Path>(
            "calculated_paint_trajectory_pull_up", 10);
        poses_pull_up_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
            "calculated_paint_trajectory_pull_up_poses", 10);
        
        // 创建服务
        cloud_service_ = this->create_service<chery_paint_msg::srv::PublishPointCloud>(
            "publish_point_cloud",
            std::bind(&PointCloudTrajectoryPublisher::handlePublishPointCloud, this,
                      std::placeholders::_1, std::placeholders::_2));
        
        trajectory_service_ = this->create_service<chery_paint_msg::srv::PublishTrajectory>(
            "publish_trajectory",
            std::bind(&PointCloudTrajectoryPublisher::handlePublishTrajectory, this,
                      std::placeholders::_1, std::placeholders::_2));
        
        trajectory_pull_up_service_ = this->create_service<chery_paint_msg::srv::PublishTrajectory>(
            "publish_trajectory_pull_up",
            std::bind(&PointCloudTrajectoryPublisher::handlePublishTrajectoryPullUp, this,
                      std::placeholders::_1, std::placeholders::_2));
        
        // 控制命令服务
        command_service_ = this->create_service<chery_paint_msg::srv::SendCommand>(
            "~/send_command",
            std::bind(&PointCloudTrajectoryPublisher::handleCommand, this,
                      std::placeholders::_1, std::placeholders::_2));
        
        // 创建定时器，10Hz发布
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&PointCloudTrajectoryPublisher::publishData, this));
        
        RCLCPP_INFO(this->get_logger(), "点云和轨迹发布节点已启动");
        RCLCPP_INFO(this->get_logger(), "  - 服务: /publish_point_cloud");
        RCLCPP_INFO(this->get_logger(), "  - 服务: /publish_trajectory");
        RCLCPP_INFO(this->get_logger(), "  - 服务: /publish_trajectory_pull_up");
        RCLCPP_INFO(this->get_logger(), "  - 服务: ~/send_command (start/stop/reset/start_with_reset/stop_with_reset)");
        RCLCPP_INFO(this->get_logger(), "  - 发布: /down_sampled_point_cloud (10Hz)");
        RCLCPP_INFO(this->get_logger(), "  - 发布: /calculated_paint_trajectory (Path, 10Hz)");
        RCLCPP_INFO(this->get_logger(), "  - 发布: /calculated_paint_trajectory_poses (PoseArray, 10Hz)");
        RCLCPP_INFO(this->get_logger(), "  - 发布: /calculated_paint_trajectory_pull_up (Path, 10Hz)");
        RCLCPP_INFO(this->get_logger(), "  - 发布: /calculated_paint_trajectory_pull_up_poses (PoseArray, 10Hz)");
    }

private:
    void handlePublishPointCloud(
        const std::shared_ptr<chery_paint_msg::srv::PublishPointCloud::Request> request,
        std::shared_ptr<chery_paint_msg::srv::PublishPointCloud::Response> response)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        cached_cloud_ = std::make_shared<sensor_msgs::msg::PointCloud2>(request->cloud);
        response->success = true;
        response->message = "点云已接收并开始持续发布";
        RCLCPP_INFO(this->get_logger(), "✓ 接收到新的点云数据 (%u 点)", 
                   request->cloud.width * request->cloud.height);
    }
    
    void handlePublishTrajectory(
        const std::shared_ptr<chery_paint_msg::srv::PublishTrajectory::Request> request,
        std::shared_ptr<chery_paint_msg::srv::PublishTrajectory::Response> response)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        
        if (!request->trajectory.poses.empty()) {
            // 1. 缓存完整 Path - 直接用于显示轨迹线
            cached_path_ = std::make_shared<nav_msgs::msg::Path>(request->trajectory);
            
            // 2. 创建姿态 PoseArray - 降采样：每20个点保留一个姿态
            auto pose_array = std::make_shared<geometry_msgs::msg::PoseArray>();
            pose_array->header = request->trajectory.header;
            
            for (size_t i = 0; i < request->trajectory.poses.size(); ++i) {
                if (i % 20 == 0) {
                    pose_array->poses.push_back(request->trajectory.poses[i].pose);
                }
            }
            
            cached_poses_ = pose_array;
        }
        
        response->success = true;
        response->message = "轨迹已接收（姿态降采样）";
        RCLCPP_INFO(this->get_logger(), "✓ 接收到完整轨迹数据 (%zu 点) -> 降采样为 %zu 个姿态坐标轴", 
                   request->trajectory.poses.size(), cached_poses_ ? cached_poses_->poses.size() : 0);
    }
    
    void handlePublishTrajectoryPullUp(
        const std::shared_ptr<chery_paint_msg::srv::PublishTrajectory::Request> request,
        std::shared_ptr<chery_paint_msg::srv::PublishTrajectory::Response> response)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        
        if (!request->trajectory.poses.empty()) {
            // 1. 缓存完整 Path - 直接用于显示轨迹线
            cached_path_pull_up_ = std::make_shared<nav_msgs::msg::Path>(request->trajectory);
            
            // 2. 创建姿态 PoseArray - 降采样：每20个点保留一个姿态
            auto pose_array = std::make_shared<geometry_msgs::msg::PoseArray>();
            pose_array->header = request->trajectory.header;
            
            for (size_t i = 0; i < request->trajectory.poses.size(); ++i) {
                if (i % 20 == 0) {
                    pose_array->poses.push_back(request->trajectory.poses[i].pose);
                }
            }
            
            cached_poses_pull_up_ = pose_array;
        }
        
        response->success = true;
        response->message = "抬高轨迹已接收（姿态降采样）";
        RCLCPP_INFO(this->get_logger(), "✓ 接收到抬高轨迹数据 (%zu 点) -> 降采样为 %zu 个姿态坐标轴", 
                   request->trajectory.poses.size(), cached_poses_pull_up_ ? cached_poses_pull_up_->poses.size() : 0);
    }
    
    void handleCommand(
        const std::shared_ptr<chery_paint_msg::srv::SendCommand::Request> request,
        std::shared_ptr<chery_paint_msg::srv::SendCommand::Response> response)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        
        std::string command = request->command;
        
        if (command == "start") {
            publishing_enabled_ = true;
            response->success = true;
            response->message = "已开始发布";
            RCLCPP_INFO(this->get_logger(), "✓ 开始发布点云和轨迹数据");
        }
        else if (command == "stop") {
            publishing_enabled_ = false;
            response->success = true;
            response->message = "已停止发布";
            RCLCPP_INFO(this->get_logger(), "✓ 停止发布点云和轨迹数据");
        }
        else if (command == "reset") {
            clearAndPublishEmpty();
            response->success = true;
            response->message = "已清零数据并发布空消息";
            RCLCPP_INFO(this->get_logger(), "✓ 已清零所有缓存数据并发布空消息（用于RViz刷新）");
        }
        else if (command == "start_with_reset") {
            clearAndPublishEmpty();
            publishing_enabled_ = true;
            response->success = true;
            response->message = "已清零数据并开始发布";
            RCLCPP_INFO(this->get_logger(), "✓ 已清零数据并开始发布");
        }
        else if (command == "stop_with_reset") {
            publishing_enabled_ = false;
            clearAndPublishEmpty();
            response->success = true;
            response->message = "已停止发布并清零数据";
            RCLCPP_INFO(this->get_logger(), "✓ 已停止发布并清零数据");
        }
        else {
            response->success = false;
            response->message = "未知命令: " + command + " (支持: start/stop/reset/start_with_reset/stop_with_reset)";
            RCLCPP_WARN(this->get_logger(), "✗ 未知命令: %s", command.c_str());
        }
    }
    
    void clearAndPublishEmpty()
    {
        // 清空所有缓存数据
        cached_cloud_.reset();
        cached_path_.reset();
        cached_poses_.reset();
        cached_path_pull_up_.reset();
        cached_poses_pull_up_.reset();
        
        // 发布空消息以刷新RViz显示
        auto empty_cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
        empty_cloud->header.stamp = this->now();
        empty_cloud->header.frame_id = "base_link";
        cloud_pub_->publish(*empty_cloud);
        
        auto empty_path = std::make_shared<nav_msgs::msg::Path>();
        empty_path->header.stamp = this->now();
        empty_path->header.frame_id = "base_link";
        path_pub_->publish(*empty_path);
        path_pull_up_pub_->publish(*empty_path);
        
        auto empty_poses = std::make_shared<geometry_msgs::msg::PoseArray>();
        empty_poses->header.stamp = this->now();
        empty_poses->header.frame_id = "base_link";
        poses_pub_->publish(*empty_poses);
        poses_pull_up_pub_->publish(*empty_poses);
    }
    
    void publishData()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        
        // 只有在启用发布时才发布数据
        if (!publishing_enabled_) {
            return;
        }
        
        // 发布点云
        if (cached_cloud_)
        {
            cached_cloud_->header.stamp = this->now();
            cloud_pub_->publish(*cached_cloud_);
        }
        
        // 发布完整轨迹 Path
        if (cached_path_)
        {
            cached_path_->header.stamp = this->now();
            path_pub_->publish(*cached_path_);
        }
        
        // 发布降采样后的姿态（PoseArray会自动显示为坐标轴）
        if (cached_poses_)
        {
            cached_poses_->header.stamp = this->now();
            poses_pub_->publish(*cached_poses_);
        }
        
        // 发布抬高后的轨迹 Path
        if (cached_path_pull_up_)
        {
            cached_path_pull_up_->header.stamp = this->now();
            path_pull_up_pub_->publish(*cached_path_pull_up_);
        }
        
        // 发布抬高后的降采样姿态
        if (cached_poses_pull_up_)
        {
            cached_poses_pull_up_->header.stamp = this->now();
            poses_pull_up_pub_->publish(*cached_poses_pull_up_);
        }
    }
    
    // 发布器
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr poses_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pull_up_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr poses_pull_up_pub_;
    
    // 服务
    rclcpp::Service<chery_paint_msg::srv::PublishPointCloud>::SharedPtr cloud_service_;
    rclcpp::Service<chery_paint_msg::srv::PublishTrajectory>::SharedPtr trajectory_service_;
    rclcpp::Service<chery_paint_msg::srv::PublishTrajectory>::SharedPtr trajectory_pull_up_service_;
    rclcpp::Service<chery_paint_msg::srv::SendCommand>::SharedPtr command_service_;
    
    // 定时器
    rclcpp::TimerBase::SharedPtr timer_;
    
    // 缓存数据
    sensor_msgs::msg::PointCloud2::SharedPtr cached_cloud_;
    nav_msgs::msg::Path::SharedPtr cached_path_;
    geometry_msgs::msg::PoseArray::SharedPtr cached_poses_;
    nav_msgs::msg::Path::SharedPtr cached_path_pull_up_;
    geometry_msgs::msg::PoseArray::SharedPtr cached_poses_pull_up_;
    
    // 发布控制标志
    bool publishing_enabled_;
    
    // 互斥锁
    std::mutex mutex_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PointCloudTrajectoryPublisher>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
