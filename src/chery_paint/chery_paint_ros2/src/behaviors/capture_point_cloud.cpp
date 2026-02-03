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
      point_cloud_received_(false),
      tf_acquisition_failed_(false)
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
            // 循环尝试获取新鲜的TF变换（最多2秒）
            auto start_time = std::chrono::steady_clock::now();
            const double timeout_seconds = 2.0;
            const double freshness_threshold = 0.5;  // TF时间戳新鲜度阈值（秒）
            bool tf_found = false;
            geometry_msgs::msg::TransformStamped transform;
            
            while (!tf_found)
            {
                auto elapsed = std::chrono::steady_clock::now() - start_time;
                double elapsed_seconds = std::chrono::duration<double>(elapsed).count();
                
                if (elapsed_seconds > timeout_seconds)
                {
                    RCLCPP_ERROR(node_->get_logger(), 
                               "[%s] 在%d秒内未能获取到新鲜的TF变换（时间戳要求≤%.1f秒）", 
                               this->name().c_str(),
                               (int)timeout_seconds,
                               freshness_threshold);
                    tf_acquisition_failed_ = true;  // 标记TF获取失败
                    return;
                }
                
                // 尝试获取TF变换
                if (tf_buffer_->canTransform("base_link", source_frame, 
                                            msg->header.stamp, rclcpp::Duration::from_seconds(0.5)))
                {
                    transform = tf_buffer_->lookupTransform("base_link", source_frame, 
                                                           msg->header.stamp);
                    
                    // 检查TF时间戳的新鲜度
                    auto current_time = node_->now();
                    auto tf_time = rclcpp::Time(transform.header.stamp);
                    auto tf_time_diff = (current_time - tf_time).seconds();
                    
                    if (tf_time_diff <= freshness_threshold)
                    {
                        // TF时间戳符合要求，跳出循环
                        tf_found = true;
                        RCLCPP_INFO(node_->get_logger(), 
                                   "[%s] ✓ 获取到新鲜的TF变换（时间戳：%.3f秒前）", 
                                   this->name().c_str(),
                                   tf_time_diff);
                    }
                    else
                    {
                        RCLCPP_DEBUG(node_->get_logger(), 
                                    "[%s] TF时间戳过旧（%.3f秒前），继续等待更新...", 
                                    this->name().c_str(),
                                    tf_time_diff);
                        // 短暂延时后继续下一次尝试
                        std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    }
                }
                else
                {
                    // TF暂时不可用，短暂延时后继续尝试
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
            }
            
            // 使用获取到的新鲜TF进行坐标变换
            tf2::doTransform(*msg, transformed_cloud, transform);
            
            RCLCPP_INFO(node_->get_logger(), 
                       "[%s] ✓ 点云已转换到 base_link 坐标系", 
                       this->name().c_str());
            
            // 保存转换后的点云
            latest_point_cloud_ = std::make_shared<sensor_msgs::msg::PointCloud2>(transformed_cloud);
            point_cloud_received_ = true;
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_ERROR(node_->get_logger(), 
                       "[%s] TF变换失败: %s，点云采集失败", 
                       this->name().c_str(),
                       ex.what());
            tf_acquisition_failed_ = true;  // 标记TF获取失败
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

    // 创建降采样点云发布器（用于RViz可视化）
    if (!downsampled_cloud_pub_)
    {
        downsampled_cloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
            "down_sampled_point_cloud", 10);
    }

    // 重置状态
    point_cloud_received_ = false;
    service_called_ = false;
    tf_acquisition_failed_ = false;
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
    // 首先检查TF获取是否失败
    if (tf_acquisition_failed_)
    {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[%s] TF获取失败，点云采集失败", 
                    this->name().c_str());
        return BT::NodeStatus::FAILURE;
    }
    
    // 检查服务调用是否完成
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
        // 输出原始点云到黑板（用于后续处理）
        setOutput("point_cloud", latest_point_cloud_);
        
        // 降采样点云用于RViz可视化
        auto downsampled_cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
        downsampled_cloud->header = latest_point_cloud_->header;
        downsampled_cloud->height = 1;  // 无序点云
        downsampled_cloud->is_dense = latest_point_cloud_->is_dense;
        downsampled_cloud->is_bigendian = latest_point_cloud_->is_bigendian;
        downsampled_cloud->fields = latest_point_cloud_->fields;
        downsampled_cloud->point_step = latest_point_cloud_->point_step;
        
        // 每100个点保留1个点
        const size_t downsample_rate = 100;
        size_t original_point_count = latest_point_cloud_->width * latest_point_cloud_->height;
        size_t downsampled_point_count = (original_point_count + downsample_rate - 1) / downsample_rate;
        
        downsampled_cloud->width = downsampled_point_count;
        downsampled_cloud->row_step = downsampled_cloud->point_step * downsampled_cloud->width;
        downsampled_cloud->data.reserve(downsampled_cloud->row_step);
        
        // 降采样
        for (size_t i = 0; i < original_point_count; i += downsample_rate)
        {
            size_t byte_offset = i * latest_point_cloud_->point_step;
            downsampled_cloud->data.insert(
                downsampled_cloud->data.end(),
                latest_point_cloud_->data.begin() + byte_offset,
                latest_point_cloud_->data.begin() + byte_offset + latest_point_cloud_->point_step
            );
        }
        
        // 发布降采样点云
        downsampled_cloud_pub_->publish(*downsampled_cloud);
        
        RCLCPP_INFO(node_->get_logger(), 
                   "[%s] ✓ 点云获取成功 (原始: %zu 点, 降采样: %zu 点, 已发布到 down_sampled_point_cloud)", 
                   this->name().c_str(),
                   original_point_count,
                   downsampled_point_count);
        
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
