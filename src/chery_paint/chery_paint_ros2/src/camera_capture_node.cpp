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
#include <mecheye_ros_interface/srv/set_current_user_set.hpp>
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
        this->declare_parameter("camera_user_set", "default");  // 相机参数组
        
        // 获取参数
        max_rate_ = this->get_parameter("max_rate").as_double();
        enable_color_ = this->get_parameter("enable_color_image").as_bool();
        enable_depth_ = this->get_parameter("enable_depth_map").as_bool();
        enable_point_cloud_ = this->get_parameter("enable_textured_point_cloud").as_bool();
        camera_user_set_ = this->get_parameter("camera_user_set").as_string();
        
        // 计算最小间隔时间（毫秒）
        min_interval_ms_ = static_cast<int>(1000.0 / max_rate_);
        
        RCLCPP_INFO(this->get_logger(), "Camera Capture Node initialized");
        RCLCPP_INFO(this->get_logger(), "Max capture rate: %.1f Hz (min interval: %d ms)", max_rate_, min_interval_ms_);
        RCLCPP_INFO(this->get_logger(), "Camera user set: %s", camera_user_set_.c_str());
        RCLCPP_INFO(this->get_logger(), "Enable color: %s", enable_color_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "Enable depth: %s", enable_depth_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "Enable point_cloud: %s", enable_point_cloud_ ? "true" : "false");
        
        // 创建设置用户参数组服务客户端
        client_set_user_set_ = this->create_client<mecheye_ros_interface::srv::SetCurrentUserSet>(
            "/set_current_user_set");
        
        // 等待并设置相机参数组（阻塞式，必须成功）
        if (!setCameraUserSetBlocking()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to set camera user set, node will exit");
            throw std::runtime_error("Camera initialization failed");
        }
        
        // 创建拍照服务客户端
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
        
        RCLCPP_INFO(this->get_logger(), "========================================");
        RCLCPP_INFO(this->get_logger(), "Camera capture loop started");
        RCLCPP_INFO(this->get_logger(), "========================================");
        
        while (rclcpp::ok()) {
            auto start_time = steady_clock::now();
            
            // 阻塞式调用拍照服务
            captureBlocking();
            
            capture_count_++;
            
            // 计算已用时间
            auto elapsed = duration_cast<milliseconds>(steady_clock::now() - start_time).count();
            
            // 输出周期统计信息
            RCLCPP_INFO(this->get_logger(), "[Frame %ld] Capture cycle completed in %ld ms", 
                       capture_count_, elapsed);
            
            // 限制最高频率：如果调用时间短于最小间隔，则sleep补足
            if (elapsed < min_interval_ms_) {
                int sleep_ms = min_interval_ms_ - elapsed;
                RCLCPP_DEBUG(this->get_logger(), "Sleeping %d ms to maintain rate limit", sleep_ms);
                std::this_thread::sleep_for(milliseconds(sleep_ms));
            }
            
            // 允许ROS2处理回调
            rclcpp::spin_some(this->get_node_base_interface());
        }
    }

private:
    bool setCameraUserSetBlocking()
    {
        using namespace std::chrono_literals;
        
        RCLCPP_INFO(this->get_logger(), "========================================");
        RCLCPP_INFO(this->get_logger(), "Setting camera user set to: %s", camera_user_set_.c_str());
        RCLCPP_INFO(this->get_logger(), "========================================");
        
        // 等待服务可用（无限等待，定期输出状态）
        RCLCPP_INFO(this->get_logger(), "Waiting for /set_current_user_set service...");
        int wait_count = 0;
        while (!client_set_user_set_->wait_for_service(1s)) {
            if (!rclcpp::ok()) {
                RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for service");
                return false;
            }
            wait_count++;
            RCLCPP_INFO(this->get_logger(), "Still waiting for /set_current_user_set service... (%d seconds)", wait_count);
        }
        RCLCPP_INFO(this->get_logger(), "Service /set_current_user_set is ready");
        
        // 创建请求
        auto request = std::make_shared<mecheye_ros_interface::srv::SetCurrentUserSet::Request>();
        request->value = camera_user_set_;
        
        // 发送请求（阻塞式，超时10秒）
        RCLCPP_INFO(this->get_logger(), "  → Calling /set_current_user_set with value='%s'...", 
                   camera_user_set_.c_str());
        
        auto start = std::chrono::steady_clock::now();
        auto result = client_set_user_set_->async_send_request(request);
        
        if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), result, 10s) ==
            rclcpp::FutureReturnCode::SUCCESS)
        {
            auto response = result.get();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - start).count();
            
            if (response->error_code == 0) {
                RCLCPP_INFO(this->get_logger(), "  ✓ Set user set: SUCCESS (took %ld ms)", elapsed);
                RCLCPP_INFO(this->get_logger(), "========================================");
                return true;
            } else {
                RCLCPP_ERROR(this->get_logger(), "  ✗ Set user set: FAILED [code=%d] %s (took %ld ms)", 
                            response->error_code, response->error_description.c_str(), elapsed);
                RCLCPP_ERROR(this->get_logger(), "========================================");
                return false;
            }
        } else {
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - start).count();
            RCLCPP_ERROR(this->get_logger(), "  ✗ Set user set: TIMEOUT after %ld ms", elapsed);
            RCLCPP_ERROR(this->get_logger(), "========================================");
            return false;
        }
    }
    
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
        using namespace std::chrono;
        using namespace std::chrono_literals;
        
        bool all_success = true;
        int success_count = 0;
        int total_count = 0;
        
        // 在一个周期内依次调用所有启用的服务
        
        // 1. 纹理点云服务（包含彩色+点云）
        if (enable_point_cloud_ && client_textured_pcl_->service_is_ready()) {
            total_count++;
            auto start = steady_clock::now();
            
            auto request = std::make_shared<mecheye_ros_interface::srv::CaptureTexturedPointCloud::Request>();
            auto result = client_textured_pcl_->async_send_request(request);
            
            RCLCPP_INFO(this->get_logger(), "  → Calling /capture_textured_point_cloud...");
            
            if (rclcpp::spin_until_future_complete(this->shared_from_this(), result, 10s) ==
                rclcpp::FutureReturnCode::SUCCESS)
            {
                auto response = result.get();
                auto elapsed = duration_cast<milliseconds>(steady_clock::now() - start).count();
                
                if (response->error_code == 0) {
                    RCLCPP_INFO(this->get_logger(), "  ✓ Textured point cloud: SUCCESS (took %ld ms)", elapsed);
                    success_count++;
                } else {
                    RCLCPP_ERROR(this->get_logger(), "  ✗ Textured point cloud: FAILED [code=%d] %s (took %ld ms)", 
                                response->error_code, response->error_description.c_str(), elapsed);
                    all_success = false;
                }
            } else {
                auto elapsed = duration_cast<milliseconds>(steady_clock::now() - start).count();
                RCLCPP_ERROR(this->get_logger(), "  ✗ Textured point cloud: TIMEOUT after %ld ms", elapsed);
                all_success = false;
            }
        }
        
        // 2. 彩色图像服务
        if (enable_color_ && client_color_->service_is_ready()) {
            total_count++;
            auto start = steady_clock::now();
            
            auto request = std::make_shared<mecheye_ros_interface::srv::CaptureColorImage::Request>();
            auto result = client_color_->async_send_request(request);
            
            RCLCPP_INFO(this->get_logger(), "  → Calling /capture_color_image...");
            
            if (rclcpp::spin_until_future_complete(this->shared_from_this(), result, 10s) ==
                rclcpp::FutureReturnCode::SUCCESS)
            {
                auto response = result.get();
                auto elapsed = duration_cast<milliseconds>(steady_clock::now() - start).count();
                
                if (response->error_code == 0) {
                    RCLCPP_INFO(this->get_logger(), "  ✓ Color image: SUCCESS (took %ld ms)", elapsed);
                    success_count++;
                } else {
                    RCLCPP_ERROR(this->get_logger(), "  ✗ Color image: FAILED [code=%d] %s (took %ld ms)", 
                                response->error_code, response->error_description.c_str(), elapsed);
                    all_success = false;
                }
            } else {
                auto elapsed = duration_cast<milliseconds>(steady_clock::now() - start).count();
                RCLCPP_ERROR(this->get_logger(), "  ✗ Color image: TIMEOUT after %ld ms", elapsed);
                all_success = false;
            }
        }
        
        // 3. 深度图服务
        if (enable_depth_ && client_depth_->service_is_ready()) {
            total_count++;
            auto start = steady_clock::now();
            
            auto request = std::make_shared<mecheye_ros_interface::srv::CaptureDepthMap::Request>();
            auto result = client_depth_->async_send_request(request);
            
            RCLCPP_INFO(this->get_logger(), "  → Calling /capture_depth_map...");
            
            if (rclcpp::spin_until_future_complete(this->shared_from_this(), result, 10s) ==
                rclcpp::FutureReturnCode::SUCCESS)
            {
                auto response = result.get();
                auto elapsed = duration_cast<milliseconds>(steady_clock::now() - start).count();
                
                if (response->error_code == 0) {
                    RCLCPP_INFO(this->get_logger(), "  ✓ Depth map: SUCCESS (took %ld ms)", elapsed);
                    success_count++;
                } else {
                    RCLCPP_ERROR(this->get_logger(), "  ✗ Depth map: FAILED [code=%d] %s (took %ld ms)", 
                                response->error_code, response->error_description.c_str(), elapsed);
                    all_success = false;
                }
            } else {
                auto elapsed = duration_cast<milliseconds>(steady_clock::now() - start).count();
                RCLCPP_ERROR(this->get_logger(), "  ✗ Depth map: TIMEOUT after %ld ms", elapsed);
                all_success = false;
            }
        }
        
        // 输出统计信息
        if (total_count > 0) {
            if (all_success) {
                RCLCPP_INFO(this->get_logger(), "  ══ Cycle result: %d/%d services succeeded ══", 
                            success_count, total_count);
            } else {
                RCLCPP_WARN(this->get_logger(), "  ══ Cycle result: %d/%d services succeeded (some failed) ══", 
                            success_count, total_count);
            }
        }
        
        return all_success;
    }
    
    // 参数
    double max_rate_;
    int min_interval_ms_;
    bool enable_color_;
    bool enable_depth_;
    bool enable_point_cloud_;
    std::string camera_user_set_;
    
    // 服务客户端
    rclcpp::Client<mecheye_ros_interface::srv::SetCurrentUserSet>::SharedPtr client_set_user_set_;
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
