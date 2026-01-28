/**
 * @file trajectory_server_node.cpp
 * @brief 轨迹服务节点 - 提供喷漆轨迹获取服务
 * 
 * 该节点从 trajectory 目录读取 CSV 轨迹文件，
 * 通过 GetPaintTrajectory 服务向行为树提供轨迹数据。
 */

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "chery_paint_msg/srv/get_paint_trajectory.hpp"

#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <filesystem>

class TrajectoryServerNode : public rclcpp::Node
{
public:
    TrajectoryServerNode() : Node("trajectory_server_node")
    {
        // 声明参数：轨迹目录路径（与 paint_bt_node 使用相同的参数名）
        this->declare_parameter<std::string>("trajectory_file_path", 
            "/home/xuhongwei/AUBO_i10/trajectory");
        
        trajectory_dir_ = this->get_parameter("trajectory_file_path").as_string();
        
        RCLCPP_INFO(this->get_logger(), "轨迹目录: %s", trajectory_dir_.c_str());
        
        // 列出可用轨迹
        listAvailableTrajectories();
        
        // 创建服务
        service_ = this->create_service<chery_paint_msg::srv::GetPaintTrajectory>(
            "get_paint_trajectory",
            std::bind(&TrajectoryServerNode::handleGetTrajectory, this,
                      std::placeholders::_1, std::placeholders::_2));
        
        RCLCPP_INFO(this->get_logger(), "轨迹服务节点已启动，服务名: /get_paint_trajectory");
    }

private:
    /**
     * @brief 列出可用的轨迹文件
     */
    void listAvailableTrajectories()
    {
        RCLCPP_INFO(this->get_logger(), "=== 可用轨迹文件 ===");
        
        try {
            for (const auto& entry : std::filesystem::directory_iterator(trajectory_dir_)) {
                if (entry.is_regular_file() && entry.path().extension() == ".csv") {
                    std::string filename = entry.path().stem().string();
                    RCLCPP_INFO(this->get_logger(), "  - %s", filename.c_str());
                }
            }
        } catch (const std::exception& e) {
            RCLCPP_WARN(this->get_logger(), "无法读取轨迹目录: %s", e.what());
        }
    }
    
    /**
     * @brief 处理获取轨迹服务请求
     */
    void handleGetTrajectory(
        const std::shared_ptr<chery_paint_msg::srv::GetPaintTrajectory::Request> request,
        std::shared_ptr<chery_paint_msg::srv::GetPaintTrajectory::Response> response)
    {
        std::string trajectory_name = request->trajectory_name;
        RCLCPP_INFO(this->get_logger(), "收到轨迹请求: %s", trajectory_name.c_str());
        
        // 构建文件路径
        std::string file_path = trajectory_dir_ + "/" + trajectory_name + ".csv";
        
        // 检查文件是否存在
        if (!std::filesystem::exists(file_path)) {
            response->success = false;
            response->message = "轨迹文件不存在: " + file_path;
            RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
            return;
        }
        
        // 加载轨迹
        std::vector<geometry_msgs::msg::Pose> waypoints = loadTrajectoryFromCSV(file_path);
        
        if (waypoints.empty()) {
            response->success = false;
            response->message = "轨迹加载失败或为空: " + trajectory_name;
            RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
            return;
        }
        
        // 返回轨迹
        response->success = true;
        response->message = "成功加载轨迹 '" + trajectory_name + "', 共 " + 
                           std::to_string(waypoints.size()) + " 个点";
        response->waypoints = waypoints;
        
        RCLCPP_INFO(this->get_logger(), "✓ %s", response->message.c_str());
    }
    
    /**
     * @brief 从CSV文件加载轨迹
     * @param file_path CSV文件路径
     * @return 轨迹点数组
     * 
     * CSV格式: x,y,z,roll,pitch,yaw
     * - xyz: 毫米（自动转换为米）
     * - rpy: 弧度
     */
    std::vector<geometry_msgs::msg::Pose> loadTrajectoryFromCSV(const std::string& file_path)
    {
        std::vector<geometry_msgs::msg::Pose> waypoints;
        
        std::ifstream file(file_path);
        if (!file.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "无法打开文件: %s", file_path.c_str());
            return waypoints;
        }
        
        std::string line;
        int line_num = 0;
        
        while (std::getline(file, line)) {
            line_num++;
            
            // 跳过空行和注释行
            if (line.empty() || line[0] == '#') {
                continue;
            }
            
            std::stringstream ss(line);
            std::string token;
            std::vector<double> values;
            
            while (std::getline(ss, token, ',')) {
                try {
                    values.push_back(std::stod(token));
                } catch (const std::exception& e) {
                    RCLCPP_WARN(this->get_logger(), 
                               "第 %d 行解析警告: %s", line_num, e.what());
                }
            }
            
            // 需要6个值: x, y, z, roll, pitch, yaw
            if (values.size() >= 6) {
                geometry_msgs::msg::Pose pose;
                
                // 位置（mm -> m）
                pose.position.x = values[0] / 1000.0;
                pose.position.y = values[1] / 1000.0;
                pose.position.z = values[2] / 1000.0;
                
                // 姿态（rpy -> quaternion）
                tf2::Quaternion q;
                q.setRPY(values[3], values[4], values[5]);
                pose.orientation = tf2::toMsg(q);
                
                waypoints.push_back(pose);
            }
        }
        
        file.close();
        
        RCLCPP_INFO(this->get_logger(), 
                   "从 %s 加载了 %zu 个轨迹点", 
                   file_path.c_str(), waypoints.size());
        
        return waypoints;
    }
    
    // 成员变量
    std::string trajectory_dir_;
    rclcpp::Service<chery_paint_msg::srv::GetPaintTrajectory>::SharedPtr service_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TrajectoryServerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
