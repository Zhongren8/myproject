/**
 * @file capture_point_cloud.cpp
 * @brief 获取点云的行为实现
 * 
 * 触发相机拍照并获取最新的点云数据。
 * 1. 订阅 /mechmind/point_cloud 话题
 * 2. 调用 /capture_textured_point_cloud 服务触发相机拍照
 * 3. 等待新的点云数据到达
 * 4. 将点云数据输出到黑板
 */

#include "chery_paint_ros2/behaviors.hpp"

CapturePointCloud::CapturePointCloud(const std::string &name, const BT::NodeConfig &config)
    : BT::StatefulActionNode(name, config), 
      capture_requested_(false),
      point_cloud_received_(false)
{
}

BT::PortsList CapturePointCloud::providedPorts()
{
    return {
        BT::OutputPort<sensor_msgs::msg::PointCloud2::SharedPtr>("point_cloud", "获取到的点云数据"),
    };
}

void CapturePointCloud::pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    // 只接收拍照请求之后的点云数据
    if (capture_requested_)
    {
        auto msg_time = rclcpp::Time(msg->header.stamp);
        auto request_ros_time = rclcpp::Time(request_time_.time_since_epoch().count());
        
        // 确保点云时间戳晚于请求时间
        if (msg_time.seconds() >= request_ros_time.seconds())
        {
            latest_point_cloud_ = msg;
            point_cloud_received_ = true;
            
            RCLCPP_INFO(node_->get_logger(), 
                       "[%s] 接收到新点云数据: %d 个点 (%.2f KB)", 
                       this->name().c_str(),
                       msg->width * msg->height,
                       msg->data.size() / 1024.0);
        }
    }
}

BT::NodeStatus CapturePointCloud::onStart()
{
    // 从黑板获取ROS节点
    auto node_input = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    if (!node_input)
    {
        throw BT::RuntimeError("CapturePointCloud: 黑板中缺少 node");
    }
    node_ = node_input;

    // 重置状态
    capture_requested_ = false;
    point_cloud_received_ = false;
    latest_point_cloud_.reset();

    RCLCPP_INFO(node_->get_logger(), "[%s] 开始获取点云...", this->name().c_str());

    // 创建点云订阅者
    point_cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/mechmind/point_cloud", 
        10,
        std::bind(&CapturePointCloud::pointCloudCallback, this, std::placeholders::_1));

    // 创建相机拍照服务客户端
    capture_client_ = node_->create_client<mecheye_ros_interface::srv::CaptureTexturedPointCloud>(
        "/capture_textured_point_cloud");

    // 等待服务可用（最多3秒）
    if (!capture_client_->wait_for_service(std::chrono::seconds(3)))
    {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[%s] 相机拍照服务不可用: /capture_textured_point_cloud", 
                    this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    // 发送拍照请求
    auto request = std::make_shared<mecheye_ros_interface::srv::CaptureTexturedPointCloud::Request>();
    
    RCLCPP_INFO(node_->get_logger(), "[%s] 请求相机拍照...", this->name().c_str());
    
    auto result_future = capture_client_->async_send_request(request);
    
    // 记录请求时间
    request_time_ = std::chrono::steady_clock::now();
    capture_requested_ = true;

    // 等待服务响应（最多10秒）
    auto spin_status = rclcpp::spin_until_future_complete(
        node_, 
        result_future, 
        std::chrono::seconds(10));

    if (spin_status != rclcpp::FutureReturnCode::SUCCESS)
    {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[%s] 相机拍照请求超时", 
                    this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    auto response = result_future.get();
    if (response->error_code != 0)
    {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[%s] 相机拍照失败 [code=%d]: %s", 
                    this->name().c_str(),
                    response->error_code, 
                    response->error_description.c_str());
        return BT::NodeStatus::FAILURE;
    }

    RCLCPP_INFO(node_->get_logger(), 
               "[%s] 相机拍照成功，等待点云数据...", 
               this->name().c_str());

    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus CapturePointCloud::onRunning()
{
    // 检查是否已接收到点云
    if (point_cloud_received_ && latest_point_cloud_)
    {
        // 输出点云到黑板
        setOutput("point_cloud", latest_point_cloud_);
        
        RCLCPP_INFO(node_->get_logger(), 
                   "[%s] ✓ 点云获取成功", 
                   this->name().c_str());
        
        return BT::NodeStatus::SUCCESS;
    }

    // 检查超时（5秒）
    auto elapsed = std::chrono::steady_clock::now() - request_time_;
    if (elapsed > std::chrono::seconds(5))
    {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[%s] 等待点云数据超时（5秒）", 
                    this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    // 继续等待
    return BT::NodeStatus::RUNNING;
}

void CapturePointCloud::onHalted()
{
    RCLCPP_WARN(node_->get_logger(), "[%s] 动作被中断", this->name().c_str());
    
    // 清理订阅和客户端
    point_cloud_sub_.reset();
    capture_client_.reset();
}
