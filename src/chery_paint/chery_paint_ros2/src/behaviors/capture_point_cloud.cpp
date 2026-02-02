/**
 * @file capture_point_cloud.cpp
 * @brief 获取点云的行为实现
 * 
 * 触发相机拍照并获取最新的点云数据。
 * 1. 订阅 /mechmind/point_cloud 话题
 * 2. 调用 /capture_textured_point_cloud 服务触发相机拍照
 * 3. 等待新的点云数据到达
 * 4. 使用 tf 将点云从 mechmind_camera 坐标系转换到 base_link
 * 5. 将转换后的点云数据输出到黑板
 */

#include "chery_paint_ros2/behaviors.hpp"
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

CapturePointCloud::CapturePointCloud(const std::string &name, const BT::NodeConfig &config)
    : BT::StatefulActionNode(name, config), 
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
    // 订阅者是临时创建的，收到的第一个消息必然是最新的，直接接受
    if (!point_cloud_received_)
    {
        // 使用固定的坐标系名称
        std::string source_frame = "mechmind_camera";
        
        RCLCPP_INFO(node_->get_logger(), 
                   "[%s] 接收到新点云数据: %d 个点 (%.2f KB), 转换坐标系: %s -> base_link", 
                   this->name().c_str(),
                   msg->width * msg->height,
                   msg->data.size() / 1024.0,
                   source_frame.c_str());
        
        // 尝试将点云转换到 base_link 坐标系
        sensor_msgs::msg::PointCloud2 transformed_cloud;
        try
        {
            // 等待坐标变换可用（最多3秒）
            if (tf_buffer_->canTransform("base_link", source_frame, 
                                        msg->header.stamp, rclcpp::Duration::from_seconds(3.0)))
            {
                // 先修正点云自身坐标系的180度偏差（绕Z轴旋转180度）
                // 这个修正针对的是相机输出的点云坐标系与彩色图像坐标系不一致的问题
                geometry_msgs::msg::TransformStamped correction_transform;
                correction_transform.header = msg->header;
                correction_transform.transform.translation.x = 0.0;
                correction_transform.transform.translation.y = 0.0;
                correction_transform.transform.translation.z = 0.0;
                // 绕Z轴旋转180度：四元数 (0, 0, 1, 0)
                correction_transform.transform.rotation.x = 0.0;
                correction_transform.transform.rotation.y = 0.0;
                correction_transform.transform.rotation.z = 1.0;
                correction_transform.transform.rotation.w = 0.0;
                
                sensor_msgs::msg::PointCloud2 corrected_msg;
                tf2::doTransform(*msg, corrected_msg, correction_transform);
                
                // 再执行从相机坐标系到base_link的坐标变换
                tf2::doTransform(corrected_msg, transformed_cloud, 
                               tf_buffer_->lookupTransform("base_link", source_frame, 
                                                          msg->header.stamp));
                
                RCLCPP_INFO(node_->get_logger(), 
                           "[%s] ✓ 点云已修正坐标系并转换到 base_link", 
                           this->name().c_str());
                
                // 保存转换后的点云
                latest_point_cloud_ = std::make_shared<sensor_msgs::msg::PointCloud2>(transformed_cloud);
                point_cloud_received_ = true;
            }
            else
            {
                RCLCPP_ERROR(node_->get_logger(), 
                           "[%s] 无法找到 %s 到 base_link 的坐标变换（等待3秒超时），点云采集失败", 
                           this->name().c_str(),
                           source_frame.c_str());
                // 不设置 point_cloud_received_，将导致行为超时失败
            }
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_ERROR(node_->get_logger(), 
                       "[%s] TF变换失败: %s，点云采集失败", 
                       this->name().c_str(),
                       ex.what());
            // 不设置 point_cloud_received_，将导致行为超时失败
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

    // 创建 TF buffer 和 listener
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // 重置状态
    point_cloud_received_ = false;
    service_called_ = false;
    latest_point_cloud_.reset();

    RCLCPP_INFO(node_->get_logger(), "[%s] 开始获取点云...", this->name().c_str());

    // 创建点云订阅者
    point_cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/mechmind/textured_point_cloud", 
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
    
    future_result_ = capture_client_->async_send_request(request).future.share();
    service_request_time_ = std::chrono::steady_clock::now();
    service_called_ = true;

    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus CapturePointCloud::onRunning()
{
    // 首先检查服务调用是否完成
    if (service_called_ && !point_cloud_received_)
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
                       "[%s] 相机拍照成功，等待点云数据...", 
                       this->name().c_str());
        }
        
        // 继续等待服务响应
        return BT::NodeStatus::RUNNING;
    }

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

    // 检查超时（10秒，给足时间等待服务响应和点云数据）
    auto elapsed = std::chrono::steady_clock::now() - service_request_time_;
    if (elapsed > std::chrono::seconds(10))
    {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[%s] 等待点云数据超时（10秒）", 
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
