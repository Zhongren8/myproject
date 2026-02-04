/**
 * @file trajectory_saver_node.cpp
 * @brief 轨迹保存节点
 *
 * 功能：
 * - 提供服务接收并保存轨迹到CSV文件
 * - 自动创建时间戳目录（月日时分）
 * - 文件命名格式：<名称>_<时分秒>.csv
 * - 异步保存：接收请求后立即返回，避免阻塞调用方
 */

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include "chery_paint_msg/srv/save_trajectory.hpp"
#include <fstream>
#include <iomanip>
#include <sstream>
#include <ctime>
#include <sys/stat.h>
#include <sys/types.h>
#include <memory>
#include <thread>

class TrajectorySaverNode : public rclcpp::Node
{
public:
    TrajectorySaverNode() : Node("trajectory_saver_node")
    {
        // 声明参数
        this->declare_parameter<std::string>("base_save_dir", 
            "/home/xuhongwei/AUBO_i10/trajectory");
        
        // 读取参数
        base_save_dir_ = this->get_parameter("base_save_dir").as_string();
        
        // 创建保存服务
        save_service_ = this->create_service<chery_paint_msg::srv::SaveTrajectory>(
            "save_trajectory",
            std::bind(&TrajectorySaverNode::handleSaveTrajectory, this,
                      std::placeholders::_1, std::placeholders::_2));
        
        RCLCPP_INFO(this->get_logger(), "轨迹保存节点已启动");
        RCLCPP_INFO(this->get_logger(), "  保存目录: %s", base_save_dir_.c_str());
    }

private:
    /**
     * @brief 轨迹保存服务回调函数（立即返回，异步保存）
     */
    void handleSaveTrajectory(
        const std::shared_ptr<chery_paint_msg::srv::SaveTrajectory::Request> request,
        std::shared_ptr<chery_paint_msg::srv::SaveTrajectory::Response> response)
    {
        // 检查轨迹数据
        if (request->trajectory.poses.empty()) {
            response->success = false;
            response->message = "轨迹数据为空";
            RCLCPP_WARN(this->get_logger(), "轨迹数据为空");
            return;
        }
        
        // 检查名称
        if (request->name.empty()) {
            response->success = false;
            response->message = "轨迹名称为空";
            RCLCPP_WARN(this->get_logger(), "轨迹名称为空");
            return;
        }
        
        // 立即返回成功响应，避免阻塞调用方
        response->success = true;
        response->message = "轨迹保存请求已接收";
        
        // 异步保存轨迹（复制数据到新线程）
        auto trajectory_copy = request->trajectory;
        auto name_copy = request->name;
        
        std::thread([this, trajectory_copy, name_copy]() {
            std::string filename = saveTrajectory(trajectory_copy, name_copy);
            if (!filename.empty()) {
                RCLCPP_INFO(this->get_logger(), "轨迹保存成功: %s", filename.c_str());
            } else {
                RCLCPP_ERROR(this->get_logger(), "轨迹保存失败: %s", name_copy.c_str());
            }
        }).detach();
    }
    
    /**
     * @brief 保存轨迹到CSV文件
     */
    std::string saveTrajectory(const nav_msgs::msg::Path &trajectory, const std::string &name)
    {
        // 创建基础目录
        mkdir(base_save_dir_.c_str(), 0755);
        
        // 生成文件名（名称_时分秒.csv）
        auto now = std::chrono::system_clock::now();
        auto in_time_t = std::chrono::system_clock::to_time_t(now);
        std::tm local_tm;
        localtime_r(&in_time_t, &local_tm);
        
        std::ostringstream filename_stream;
        filename_stream << base_save_dir_ << "/" 
                        << std::setfill('0') 
                       << std::setw(2) << local_tm.tm_hour
                       << std::setw(2) << local_tm.tm_min
                       << std::setw(2) << local_tm.tm_sec
                       << "_"
                       << name 
                       << ".csv";
        std::string filename = filename_stream.str();
        
        // 写入CSV文件
        std::ofstream file(filename);
        if (!file.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "无法创建文件: %s", filename.c_str());
            return "";
        }
        // 写入数据
        for (const auto &pose_stamped : trajectory.poses) {
            // 时间戳
            rclcpp::Time pose_time(pose_stamped.header.stamp);
            double timestamp_sec = pose_time.seconds();
            
            // 位置
            double x = pose_stamped.pose.position.x;
            double y = pose_stamped.pose.position.y;
            double z = pose_stamped.pose.position.z;
            
            // 转换为RPY
            double roll, pitch, yaw;
            quaternionToRPY(pose_stamped.pose.orientation, roll, pitch, yaw);
            
            // 写入数据行
            file << std::fixed << std::setprecision(6)
                 << timestamp_sec << ","
                 << x << "," << y << "," << z << ","
                 << roll << "," << pitch << "," << yaw << "\n";
        }
        
        file.close();
        return filename;
    }
    
    /**
     * @brief 四元数转换为欧拉角
     */
    void quaternionToRPY(const geometry_msgs::msg::Quaternion &q, 
                         double &roll, double &pitch, double &yaw)
    {
        tf2::Quaternion tf_q(q.x, q.y, q.z, q.w);
        tf2::Matrix3x3 m(tf_q);
        m.getRPY(roll, pitch, yaw);
    }

private:
    // ROS2 接口
    rclcpp::Service<chery_paint_msg::srv::SaveTrajectory>::SharedPtr save_service_;
    
    // 参数
    std::string base_save_dir_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TrajectorySaverNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
