/**
 * @file capture_color_image.cpp
 * @brief 获取彩色图像的行为实现
 * 
 * 触发相机拍照并获取最新的彩色图像数据。
 * 1. 订阅 /mechmind/color_image 话题
 * 2. 调用 /capture_color_image 服务触发相机拍照
 * 3. 等待新的图像数据到达
 * 4. 将图像数据输出到黑板
 */

#include "chery_paint_ros2/behaviors.hpp"

CaptureColorImage::CaptureColorImage(const std::string &name, const BT::NodeConfig &config)
    : BT::StatefulActionNode(name, config), 
      image_received_(false)
{
}

BT::PortsList CaptureColorImage::providedPorts()
{
    return {
        BT::OutputPort<sensor_msgs::msg::Image::SharedPtr>("color_image", "获取到的彩色图像数据"),
    };
}

void CaptureColorImage::colorImageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
{
    // 订阅者是临时创建的，收到的第一个消息必然是最新的，直接接受
    if (!image_received_)
    {
        RCLCPP_INFO(node_->get_logger(), 
                   "[%s] 接收到新彩色图像: %dx%d, 编码: %s (%.2f KB)", 
                   this->name().c_str(),
                   msg->width,
                   msg->height,
                   msg->encoding.c_str(),
                   msg->data.size() / 1024.0);
        
        // 保存图像
        latest_image_ = msg;
        image_received_ = true;
    }
}

BT::NodeStatus CaptureColorImage::onStart()
{
    // 从黑板获取ROS节点
    auto node_input = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    if (!node_input)
    {
        throw BT::RuntimeError("CaptureColorImage: 黑板中缺少 node");
    }
    node_ = node_input;

    // 重置状态
    image_received_ = false;
    service_called_ = false;
    latest_image_.reset();

    RCLCPP_INFO(node_->get_logger(), "[%s] 开始获取彩色图像...", this->name().c_str());

    // 创建图像订阅者
    image_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
        "/mechmind/color_image", 
        10,
        std::bind(&CaptureColorImage::colorImageCallback, this, std::placeholders::_1));

    // 创建相机拍照服务客户端
    capture_client_ = node_->create_client<mecheye_ros_interface::srv::CaptureColorImage>(
        "/capture_color_image");

    // 等待服务可用（最多3秒）
    if (!capture_client_->wait_for_service(std::chrono::seconds(3)))
    {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[%s] 相机拍照服务不可用: /capture_color_image", 
                    this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    // 发送拍照请求
    auto request = std::make_shared<mecheye_ros_interface::srv::CaptureColorImage::Request>();
    
    RCLCPP_INFO(node_->get_logger(), "[%s] 请求相机拍照...", this->name().c_str());
    
    future_result_ = capture_client_->async_send_request(request).future.share();
    service_request_time_ = std::chrono::steady_clock::now();
    service_called_ = true;

    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus CaptureColorImage::onRunning()
{
    // 首先检查服务调用是否完成
    if (service_called_ && !image_received_)
    {
        // 检查服务调用超时（10秒）
        auto elapsed = std::chrono::steady_clock::now() - service_request_time_;
        if (elapsed > std::chrono::seconds(10))
        {
            RCLCPP_ERROR(node_->get_logger(), 
                        "[%s] 相机拍照请求超时（10秒）", 
                        this->name().c_str());
            return BT::NodeStatus::FAILURE;
        }

        // 检查 future 是否完成
        if (future_result_.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
        {
            auto response = future_result_.get();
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
                       "[%s] 相机拍照成功，等待图像数据...", 
                       this->name().c_str());
        }
        
        // 继续等待服务响应
        return BT::NodeStatus::RUNNING;
    }

    // 检查是否已接收到图像
    if (image_received_ && latest_image_)
    {
        // 输出图像到黑板
        setOutput("color_image", latest_image_);
        
        RCLCPP_INFO(node_->get_logger(), 
                   "[%s] ✓ 彩色图像获取成功", 
                   this->name().c_str());
        
        return BT::NodeStatus::SUCCESS;
    }

    // 检查超时（10秒）
    auto elapsed = std::chrono::steady_clock::now() - service_request_time_;
    if (elapsed > std::chrono::seconds(10))
    {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[%s] 等待图像数据超时（10秒）", 
                    this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }

    return BT::NodeStatus::RUNNING;
}

void CaptureColorImage::onHalted()
{
    RCLCPP_WARN(node_->get_logger(), "[%s] 被中止", this->name().c_str());
    
    // 清理资源
    image_sub_.reset();
    capture_client_.reset();
}
