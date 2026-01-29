// Copyright 2026 Chery Paint Project
// 
// 相机自动拍照节点
// 阻塞式循环调用Mech-Eye相机的拍照服务
// 等待每次服务完成并检查错误信息

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <mecheye_ros_interface/srv/capture_textured_point_cloud.hpp>
#include <mecheye_ros_interface/srv/capture_color_image.hpp>
#include <mecheye_ros_interface/srv/capture_depth_map.hpp>
#include <chrono>
#include <thread>

class CameraCaptureNode : public rclcpp::Node
{
public:
    CameraCaptureNode() : Node("camera_capture_node")
    {
        // 声明参数（从system_config.yaml读取）
        this->declare_parameter("max_rate", 10.0);  // 最高频率10Hz
        this->declare_parameter("enable_color_image", true);
        this->declare_parameter("enable_depth_map", true);
        this->declare_parameter("enable_textured_point_cloud", true);
        
        // 获取参数
        max_rate_ = this->get_parameter("max_rate").as_double();
        enable_color_ = this->get_parameter("enable_color_image").as_bool();
        enable_depth_ = this->get_parameter("enable_depth_map").as_bool();
        enable_point_cloud_ = this->get_parameter("enable_textured_point_cloud").as_bool();
        
        // 计算最小间隔时间（毫秒）
        min_interval_ms_ = static_cast<int>(1000.0 / max_rate_);
        
        RCLCPP_INFO(this->get_logger(), "Camera Capture Node initialized");
        RCLCPP_INFO(this->get_logger(), "Max capture rate: %.1f Hz (min interval: %d ms)", max_rate_, min_interval_ms_);
        RCLCPP_INFO(this->get_logger(), "Enable color: %s", enable_color_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "Enable depth: %s", enable_depth_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "Enable point_cloud: %s", enable_point_cloud_ ? "true" : "false");
        
        // 创建服务客户端
        if (enable_point_cloud_) {
            client_textured_pcl_ = this->create_client<mecheye_ros_interface::srv::CaptureTexturedPointCloud>(
                "/capture_textured_point_cloud");
        }
        
        if (enable_color_) {
            client_color_ = this->create_client<mecheye_ros_interface::srv::CaptureColorImage>(
                "/capture_color_image");
        }
        
        if (enable_depth_) {
            client_depth_ = this->create_client<mecheye_ros_interface::srv::CaptureDepthMap>(
                "/capture_depth_map");
        }
        
        // 等待服务可用
        RCLCPP_INFO(this->get_logger(), "Waiting for camera services...");
        waitForServices();
        
        RCLCPP_INFO(this->get_logger(), "Starting blocking capture loop...");
    }
    
    void run()
    {
        using namespace std::chrono;
        
        while (rclcpp::ok()) {
            auto start_time = steady_clock::now();
            
            // 阻塞式调用拍照服务
            bool success = captureBlocking();
            
            capture_count_++;
            if (capture_count_ % 10 == 0) {
                RCLCPP_INFO(this->get_logger(), "Captured %ld frames", capture_count_);
            }
            
            // 计算已用时间
            auto elapsed = duration_cast<milliseconds>(steady_clock::now() - start_time).count();
            
            // 限制最高频率：如果调用时间短于最小间隔，则sleep补足
            if (elapsed < min_interval_ms_) {
                int sleep_ms = min_interval_ms_ - elapsed;
                std::this_thread::sleep_for(milliseconds(sleep_ms));
            }
            
            // 允许ROS2处理回调
            rclcpp::spin_some(this->shared_from_this());
        }
    }

private:
    void waitForServices()
    {
        using namespace std::chrono_literals;
        
        if (enable_point_cloud_) {
            while (!client_textured_pcl_->wait_for_service(1s)) {
                if (!rclcpp::ok()) {
                    RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for service");
                    return;
                }
                RCLCPP_INFO(this->get_logger(), "Waiting for /capture_textured_point_cloud service...");
            }
        }
        
        if (enable_color_) {
            while (!client_color_->wait_for_service(1s)) {
                if (!rclcpp::ok()) {
                    RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for service");
                    return;
                }
                RCLCPP_INFO(this->get_logger(), "Waiting for /capture_color_image service...");
            }
        }
        
        if (enable_depth_) {
            while (!client_depth_->wait_for_service(1s)) {
                if (!rclcpp::ok()) {
                    RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for service");
                    return;
                }
                RCLCPP_INFO(this->get_logger(), "Waiting for /capture_depth_map service...");
            }
        }
        
        RCLCPP_INFO(this->get_logger(), "All camera services are ready");
    }
    
    bool captureBlocking()
    {
        using namespace std::chrono_literals;
        bool all_success = true;
        int success_count = 0;
        int total_count = 0;
        
        // 在一个周期内依次调用所有启用的服务
        
        // 1. 纹理点云服务（包含彩色+点云）
        if (enable_point_cloud_ && client_textured_pcl_->service_is_ready()) {
            total_count++;
            auto request = std::make_shared<mecheye_ros_interface::srv::CaptureTexturedPointCloud::Request>();
            auto result = client_textured_pcl_->async_send_request(request);
            
            if (rclcpp::spin_until_future_complete(this->shared_from_this(), result, 10s) ==
                rclcpp::FutureReturnCode::SUCCESS)
            {
                auto response = result.get();
                if (response->error_code == 0) {
                    RCLCPP_DEBUG(this->get_logger(), "✓ Textured point cloud captured");
                    success_count++;
                } else {
                    RCLCPP_WARN(this->get_logger(), "✗ Textured point cloud failed: [%d] %s", 
                                response->error_code, response->error_description.c_str());
                    all_success = false;
                }
            } else {
                RCLCPP_ERROR(this->get_logger(), "Textured point cloud timeout");
                all_success = false;
            }
        }
        
        // 2. 彩色图像服务
        if (enable_color_ && client_color_->service_is_ready()) {
            total_count++;
            auto request = std::make_shared<mecheye_ros_interface::srv::CaptureColorImage::Request>();
            auto result = client_color_->async_send_request(request);
            
            if (rclcpp::spin_until_future_complete(this->shared_from_this(), result, 10s) ==
                rclcpp::FutureReturnCode::SUCCESS)
            {
                auto response = result.get();
                if (response->error_code == 0) {
                    RCLCPP_DEBUG(this->get_logger(), "✓ Color image captured");
                    success_count++;
                } else {
                    RCLCPP_WARN(this->get_logger(), "✗ Color image failed: [%d] %s", 
                                response->error_code, response->error_description.c_str());
                    all_success = false;
                }
            } else {
                RCLCPP_ERROR(this->get_logger(), "Color image timeout");
                all_success = false;
            }
        }
        
        // 3. 深度图服务
        if (enable_depth_ && client_depth_->service_is_ready()) {
            total_count++;
            auto request = std::make_shared<mecheye_ros_interface::srv::CaptureDepthMap::Request>();
            auto result = client_depth_->async_send_request(request);
            
            if (rclcpp::spin_until_future_complete(this->shared_from_this(), result, 10s) ==
                rclcpp::FutureReturnCode::SUCCESS)
            {
                auto response = result.get();
                if (response->error_code == 0) {
                    RCLCPP_DEBUG(this->get_logger(), "✓ Depth map captured");
                    success_count++;
                } else {
                    RCLCPP_WARN(this->get_logger(), "✗ Depth map failed: [%d] %s", 
                                response->error_code, response->error_description.c_str());
                    all_success = false;
                }
            } else {
                RCLCPP_ERROR(this->get_logger(), "Depth map timeout");
                all_success = false;
            }
        }
        
        // 输出统计信息
        if (total_count > 0) {
            RCLCPP_DEBUG(this->get_logger(), "Capture cycle: %d/%d services succeeded", 
                        success_count, total_count);
        }
        
        return all_success;
    }
    
    // 参数
    double max_rate_;
    int min_interval_ms_;
    bool enable_color_;
    bool enable_depth_;
    bool enable_point_cloud_;
    
    // 服务客户端
    rclcpp::Client<mecheye_ros_interface::srv::CaptureTexturedPointCloud>::SharedPtr client_textured_pcl_;
    rclcpp::Client<mecheye_ros_interface::srv::CaptureColorImage>::SharedPtr client_color_;
    rclcpp::Client<mecheye_ros_interface::srv::CaptureDepthMap>::SharedPtr client_depth_;
    
    // 统计
    size_t capture_count_ = 0;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    
    try {
        auto node = std::make_shared<CameraCaptureNode>();
        node->run();  // 运行阻塞循环
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("camera_capture_node"), 
                     "Exception: %s", e.what());
        return 1;
    }
    
    rclcpp::shutdown();
    return 0;
}
