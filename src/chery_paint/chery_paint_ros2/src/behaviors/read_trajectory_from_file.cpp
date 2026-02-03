/**
 * @file read_trajectory_from_file.cpp
 * @brief 从YAML文件读取轨迹行为实现
 */

#include "chery_paint_ros2/behaviors.hpp"
#include <fstream>
#include <sstream>
#include <yaml-cpp/yaml.h>

ReadPaintTrajectoryFromFile::ReadPaintTrajectoryFromFile(
    const std::string &name, 
    const BT::NodeConfig &config,
    rclcpp::Node::SharedPtr node)
    : BT::SyncActionNode(name, config)
    , node_(node)
{
}

BT::PortsList ReadPaintTrajectoryFromFile::providedPorts()
{
    return {
        BT::InputPort<std::string>("file_path", 
            "/home/xuhongwei/AUBO_i10/temp/last_trajectory.yaml",
            "轨迹文件路径"),
        BT::OutputPort<std::vector<geometry_msgs::msg::Pose>>("waypoints", 
            "读取的轨迹点数组")
    };
}

BT::NodeStatus ReadPaintTrajectoryFromFile::tick()
{
    // 获取文件路径
    auto file_path = getInput<std::string>("file_path");
    if (!file_path)
    {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[ReadPaintTrajectoryFromFile] 未提供file_path参数");
        return BT::NodeStatus::FAILURE;
    }

    std::string path = file_path.value();
    RCLCPP_INFO(node_->get_logger(), 
               "[ReadPaintTrajectoryFromFile] 从文件读取轨迹: %s", path.c_str());

    // 读取轨迹
    std::vector<geometry_msgs::msg::Pose> waypoints;
    if (!readTrajectoryFromYAML(path, waypoints))
    {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[ReadPaintTrajectoryFromFile] 读取轨迹失败");
        return BT::NodeStatus::FAILURE;
    }

    if (waypoints.empty())
    {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[ReadPaintTrajectoryFromFile] 轨迹为空");
        return BT::NodeStatus::FAILURE;
    }

    // 输出到黑板
    setOutput("waypoints", waypoints);

    RCLCPP_INFO(node_->get_logger(), 
               "[ReadPaintTrajectoryFromFile] ✓ 成功读取 %zu 个轨迹点", 
               waypoints.size());
    
    // 打印前3个和后3个点用于验证
    if (waypoints.size() >= 3) {
        RCLCPP_INFO(node_->get_logger(), "  前3个轨迹点:");
        for (int i = 0; i < 3 && i < static_cast<int>(waypoints.size()); i++) {
            RCLCPP_INFO(node_->get_logger(), "    [%d] pos=(%.3f, %.3f, %.3f)", 
                       i, waypoints[i].position.x, 
                       waypoints[i].position.y, 
                       waypoints[i].position.z);
        }
        RCLCPP_INFO(node_->get_logger(), "  后3个轨迹点:");
        for (size_t i = waypoints.size() - 3; i < waypoints.size(); i++) {
            RCLCPP_INFO(node_->get_logger(), "    [%zu] pos=(%.3f, %.3f, %.3f)", 
                       i, waypoints[i].position.x, 
                       waypoints[i].position.y, 
                       waypoints[i].position.z);
        }
    }

    return BT::NodeStatus::SUCCESS;
}

bool ReadPaintTrajectoryFromFile::readTrajectoryFromYAML(
    const std::string& file_path,
    std::vector<geometry_msgs::msg::Pose>& waypoints)
{
    try {
        // 检查文件是否存在
        std::ifstream file(file_path);
        if (!file.good()) {
            RCLCPP_ERROR(node_->get_logger(), 
                        "[ReadPaintTrajectoryFromFile] 文件不存在: %s", 
                        file_path.c_str());
            return false;
        }
        file.close();

        // 加载YAML文件
        YAML::Node config = YAML::LoadFile(file_path);
        
        if (!config["trajectory"]) {
            RCLCPP_ERROR(node_->get_logger(), 
                        "[ReadPaintTrajectoryFromFile] YAML文件缺少'trajectory'节点");
            return false;
        }

        YAML::Node trajectory = config["trajectory"];
        
        if (!trajectory["waypoints"]) {
            RCLCPP_ERROR(node_->get_logger(), 
                        "[ReadPaintTrajectoryFromFile] YAML文件缺少'waypoints'节点");
            return false;
        }

        YAML::Node waypoints_node = trajectory["waypoints"];
        
        // 遍历所有waypoint
        for (const auto& wp : waypoints_node) {
            geometry_msgs::msg::Pose pose;
            
            // 读取position
            if (wp["position"]) {
                pose.position.x = wp["position"]["x"].as<double>();
                pose.position.y = wp["position"]["y"].as<double>();
                pose.position.z = wp["position"]["z"].as<double>();
            } else {
                RCLCPP_WARN(node_->get_logger(), 
                           "[ReadPaintTrajectoryFromFile] waypoint缺少position");
                continue;
            }
            
            // 读取orientation
            if (wp["orientation"]) {
                pose.orientation.x = wp["orientation"]["x"].as<double>();
                pose.orientation.y = wp["orientation"]["y"].as<double>();
                pose.orientation.z = wp["orientation"]["z"].as<double>();
                pose.orientation.w = wp["orientation"]["w"].as<double>();
            } else {
                RCLCPP_WARN(node_->get_logger(), 
                           "[ReadPaintTrajectoryFromFile] waypoint缺少orientation");
                continue;
            }
            
            waypoints.push_back(pose);
        }

        return true;

    } catch (const YAML::Exception& e) {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[ReadPaintTrajectoryFromFile] YAML解析错误: %s", e.what());
        return false;
    } catch (const std::exception& e) {
        RCLCPP_ERROR(node_->get_logger(), 
                    "[ReadPaintTrajectoryFromFile] 读取错误: %s", e.what());
        return false;
    }
}
