// Copyright 2026 Chery Paint Project
// 
// 图像采集工具 - 交互式保存相机图像
// 按Enter键保存当前彩色图像，按q退出

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <chrono>
#include <iostream>
#include <memory>
#include <thread>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>

class ImageCollector : public rclcpp::Node
{
public:
    ImageCollector() : Node("image_collector")
    {
        // 声明参数
        this->declare_parameter("save_path", "/home/xuhongwei/AUBO_i10/images");
        this->declare_parameter("topic_name", "/mechmind/color_image");
        
        // 获取参数
        save_path_ = this->get_parameter("save_path").as_string();
        topic_name_ = this->get_parameter("topic_name").as_string();
        
        // 创建保存目录
        std::string mkdir_cmd = "mkdir -p " + save_path_;
        int ret = system(mkdir_cmd.c_str());
        (void)ret;  // 避免未使用警告
        
        RCLCPP_INFO(this->get_logger(), "=== 图像采集工具 ===");
        RCLCPP_INFO(this->get_logger(), "订阅话题: %s", topic_name_.c_str());
        RCLCPP_INFO(this->get_logger(), "保存路径: %s", save_path_.c_str());
        RCLCPP_INFO(this->get_logger(), "");
        RCLCPP_INFO(this->get_logger(), "操作说明:");
        RCLCPP_INFO(this->get_logger(), "  按 Enter - 保存当前图像");
        RCLCPP_INFO(this->get_logger(), "  按 q     - 退出程序");
        RCLCPP_INFO(this->get_logger(), "=====================");
        
        // 订阅彩色图像话题
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            topic_name_,
            10,
            std::bind(&ImageCollector::imageCallback, this, std::placeholders::_1));
        
        // 等待第一帧图像
        RCLCPP_INFO(this->get_logger(), "等待图像数据...");
    }
    
    void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        latest_image_ = msg;
        
        if (!received_first_image_) {
            received_first_image_ = true;
            RCLCPP_INFO(this->get_logger(), "已接收第一帧图像 (分辨率: %dx%d)", msg->width, msg->height);
            RCLCPP_INFO(this->get_logger(), "准备就绪，请按 Enter 保存图像...");
        }
    }
    
    bool saveCurrentImage()
    {
        if (!latest_image_) {
            RCLCPP_WARN(this->get_logger(), "暂无图像数据！");
            return false;
        }
        
        try {
            // 转换ROS图像到OpenCV
            cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(latest_image_, sensor_msgs::image_encodings::BGR8);
            
            // 生成文件名（时间戳）
            auto now = std::chrono::system_clock::now();
            auto now_time_t = std::chrono::system_clock::to_time_t(now);
            auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                now.time_since_epoch()) % 1000;
            
            std::tm tm_buf;
            localtime_r(&now_time_t, &tm_buf);
            
            char timestamp[32];
            snprintf(timestamp, sizeof(timestamp), "%04d%02d%02d_%02d%02d%02d_%03ld",
                    tm_buf.tm_year + 1900,
                    tm_buf.tm_mon + 1,
                    tm_buf.tm_mday,
                    tm_buf.tm_hour,
                    tm_buf.tm_min,
                    tm_buf.tm_sec,
                    now_ms.count());
            
            std::string filename = save_path_ + "/image_" + std::string(timestamp) + ".png";
            
            // 保存图像
            cv::imwrite(filename, cv_ptr->image);
            
            saved_count_++;
            RCLCPP_INFO(this->get_logger(), "[%d] 已保存: %s (分辨率: %dx%d)", 
                       saved_count_, filename.c_str(), cv_ptr->image.cols, cv_ptr->image.rows);
            
            return true;
        }
        catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "图像转换失败: %s", e.what());
            return false;
        }
        catch (cv::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "图像保存失败: %s", e.what());
            return false;
        }
    }
    
    bool hasReceivedImage() const
    {
        return received_first_image_;
    }
    
    int getSavedCount() const
    {
        return saved_count_;
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    sensor_msgs::msg::Image::SharedPtr latest_image_;
    std::string save_path_;
    std::string topic_name_;
    bool received_first_image_ = false;
    int saved_count_ = 0;
};


// 设置终端为非阻塞模式
void setNonBlockingInput(bool enable)
{
    static struct termios old_settings;
    
    if (enable) {
        struct termios new_settings;
        tcgetattr(STDIN_FILENO, &old_settings);
        new_settings = old_settings;
        new_settings.c_lflag &= ~(ICANON | ECHO);
        tcsetattr(STDIN_FILENO, TCSANOW, &new_settings);
        
        // 设置非阻塞
        int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
        fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
    } else {
        // 恢复原设置
        tcsetattr(STDIN_FILENO, TCSANOW, &old_settings);
        int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
        fcntl(STDIN_FILENO, F_SETFL, flags & ~O_NONBLOCK);
    }
}


int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<ImageCollector>();
    
    // 设置非阻塞输入
    setNonBlockingInput(true);
    
    bool running = true;
    
    // 主循环
    while (rclcpp::ok() && running) {
        // 处理ROS回调
        rclcpp::spin_some(node);
        
        // 检查键盘输入
        char c;
        if (read(STDIN_FILENO, &c, 1) > 0) {
            if (c == '\n' || c == '\r') {
                // Enter键 - 保存图像
                node->saveCurrentImage();
            }
            else if (c == 'q' || c == 'Q') {
                // q键 - 退出
                running = false;
                RCLCPP_INFO(node->get_logger(), "");
                RCLCPP_INFO(node->get_logger(), "退出程序...");
                RCLCPP_INFO(node->get_logger(), "共保存 %d 张图像", node->getSavedCount());
            }
        }
        
        // 短暂休眠避免CPU占用过高
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    // 恢复终端设置
    setNonBlockingInput(false);
    
    rclcpp::shutdown();
    return 0;
}
