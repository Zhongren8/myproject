/**
 * @file scene_trajectory_node.cpp
 * @brief 场景设置与轨迹记录节点
 *
 * 功能：
 * - 启动时自动添加桌面碰撞对象（机械臂安装在桌子中心）
 * - 实时获取机械臂末端位置并发布轨迹
 * - 提供轨迹记录控制服务（start/stop/reset/save_to_file）
 * - 通过launch文件启动，环境配置与控制逻辑分离
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include "chery_paint_msg/srv/send_command.hpp"
#include <thread>
#include <chrono>
#include <algorithm>
#include <atomic>
#include <mutex>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <ctime>
#include <sys/stat.h>
#include <sys/types.h>
#include <fstream>
#include <iomanip>
#include <cmath>
#include <sys/stat.h>
#include <sys/types.h>

class SceneTrajectoryNode : public rclcpp::Node
{
public:
    SceneTrajectoryNode() : Node("scene_trajectory_node",
                            rclcpp::NodeOptions()
                                .allow_undeclared_parameters(true)
                                .automatically_declare_parameters_from_overrides(true)
                                .enable_rosout(true)
                                .use_global_arguments(false)), // 避免与其他节点的日志冲突
                       keep_publishing_(true),
                       is_recording_(false)
    {
        RCLCPP_INFO(this->get_logger(), "场景设置节点启动...");

        // 等待 MoveGroup 服务启动
        RCLCPP_INFO(this->get_logger(), "等待 MoveGroup 服务启动...");
        if (!waitForMoveGroupService())
        {
            RCLCPP_ERROR(this->get_logger(), "✗ MoveGroup 服务超时，场景设置失败");
            return;
        }
        RCLCPP_INFO(this->get_logger(), "✓ MoveGroup 服务已就绪");

        // 初始化规划场景接口
        planning_scene_interface_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();

        // 等待planning scene monitor完全启动（检测话题就绪）
        if (!waitForPlanningSceneMonitor())
        {
            RCLCPP_ERROR(this->get_logger(), "✗ Planning scene monitor 启动超时");
            return;
        }

        // 添加桌面障碍物
        addTableCollisionObject();

        RCLCPP_INFO(this->get_logger(), "✓ 场景设置完成，桌面障碍物已添加");

        // 初始化TF监听器
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // 声明并读取末端坐标系参数
        this->declare_parameter("trajectory_record_frame", "ee_link");
        end_effector_frame_ = this->get_parameter("trajectory_record_frame").as_string();
        RCLCPP_INFO(this->get_logger(), "使用末端坐标系: %s", end_effector_frame_.c_str());

        // 创建末端轨迹发布器
        ee_trajectory_publisher_ = this->create_publisher<nav_msgs::msg::Path>("ee_trajectory", 10);

        // 初始化累积轨迹
        ee_trajectory_path_.header.frame_id = "base_link";

        // 创建轨迹控制服务
        trajectory_control_service_ = this->create_service<chery_paint_msg::srv::SendCommand>(
            "trajectory_control",
            std::bind(&SceneTrajectoryNode::handleTrajectoryControl, this,
                      std::placeholders::_1, std::placeholders::_2));
        RCLCPP_INFO(this->get_logger(), "✓ 轨迹控制服务已创建: ~/trajectory_control");

        // 启动末端位姿发布线程
        pose_thread_ = std::thread(&SceneTrajectoryNode::publishEndEffectorPose, this);

        RCLCPP_INFO(this->get_logger(), "✓ 末端轨迹发布已启动（初始状态：未记录）");
    }

    ~SceneTrajectoryNode()
    {
        keep_publishing_ = false;
        if (pose_thread_.joinable())
        {
            pose_thread_.join();
        }
    }

private:
    std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> planning_scene_interface_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr ee_trajectory_publisher_;
    rclcpp::Service<chery_paint_msg::srv::SendCommand>::SharedPtr trajectory_control_service_;
    nav_msgs::msg::Path ee_trajectory_path_;
    std::atomic<bool> keep_publishing_;
    std::atomic<bool> is_recording_;
    std::thread pose_thread_;
    std::mutex path_mutex_;
    std::string end_effector_frame_;

    /**
     * @brief 四元数转欧拉角 (RPY)
     * @param q 四元数
     * @param roll 输出roll角（弧度）
     * @param pitch 输出pitch角（弧度）
     * @param yaw 输出yaw角（弧度）
     */
    void quaternionToEuler(const geometry_msgs::msg::Quaternion& q, double& roll, double& pitch, double& yaw)
    {
        // Roll (x-axis rotation)
        double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
        double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
        roll = std::atan2(sinr_cosp, cosr_cosp);

        // Pitch (y-axis rotation)
        double sinp = 2.0 * (q.w * q.y - q.z * q.x);
        if (std::abs(sinp) >= 1)
            pitch = std::copysign(M_PI / 2, sinp); // use 90 degrees if out of range
        else
            pitch = std::asin(sinp);

        // Yaw (z-axis rotation)
        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        yaw = std::atan2(siny_cosp, cosy_cosp);
    }

    bool waitForMoveGroupService()
    {
        // 创建客户端检查 /get_planning_scene 服务
        auto client = this->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");

        int timeout_seconds = 30; // 减少到30秒
        for (int i = 0; i < timeout_seconds * 2; ++i)
        {
            if (client->wait_for_service(std::chrono::milliseconds(500)))
            {
                return true;
            }
            if (i % 4 == 0)
            { // 每2秒打印一次
                RCLCPP_INFO(this->get_logger(), "等待中... (%d/%d)", i / 2, timeout_seconds);
            }
        }
        return false;
    }

    bool waitForPlanningSceneMonitor()
    {
        // 等待 /monitored_planning_scene 话题有发布者
        RCLCPP_INFO(this->get_logger(), "等待 planning scene monitor 启动...");

        int max_attempts = 20; // 最多等10秒
        for (int i = 0; i < max_attempts; ++i)
        {
            auto topic_info = this->get_publishers_info_by_topic("/monitored_planning_scene");
            if (!topic_info.empty())
            {
                RCLCPP_INFO(this->get_logger(), "✓ Planning scene monitor 已就绪");
                // 再等500ms确保稳定
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
        return false;
    }

    /**
     * @brief 将四元数转换为欧拉角（roll, pitch, yaw）
     */
    void quaternionToRPY(const geometry_msgs::msg::Quaternion &q, 
                         double &roll, double &pitch, double &yaw)
    {
        tf2::Quaternion tf_q(q.x, q.y, q.z, q.w);
        tf2::Matrix3x3 m(tf_q);
        m.getRPY(roll, pitch, yaw);
    }

    /**
     * @brief 保存轨迹数据到CSV文件
     * @return 保存的文件路径，失败则返回空字符串
     */
    std::string saveTrajectoryToCSV()
    {
        std::lock_guard<std::mutex> lock(path_mutex_);
        
        if (ee_trajectory_path_.poses.empty())
        {
            RCLCPP_WARN(this->get_logger(), "轨迹为空，无法保存");
            return "";
        }

        // 创建基础目录
        std::string base_dir = "/home/xuhongwei/AUBO_i10/trajectory";
        
        // 创建日期时间子目录（格式：MMDDHHmm）
        auto now = std::chrono::system_clock::now();
        auto in_time_t = std::chrono::system_clock::to_time_t(now);
        std::tm local_tm;
        localtime_r(&in_time_t, &local_tm);
        
        std::ostringstream date_dir_stream;
        date_dir_stream << std::setfill('0') 
                       << std::setw(2) << (local_tm.tm_mon + 1)
                       << std::setw(2) << local_tm.tm_mday
                       << std::setw(2) << local_tm.tm_hour
                       << std::setw(2) << local_tm.tm_min;
        std::string date_dir = base_dir + "/" + date_dir_stream.str();
        
        // 创建目录（如果不存在）
        mkdir(base_dir.c_str(), 0755);
        mkdir(date_dir.c_str(), 0755);
        
        // 生成文件名（tracking_data_时间戳.csv）
        auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(
            now.time_since_epoch()).count();
        std::string filename = date_dir + "/tracking_data_" + 
                              std::to_string(timestamp) + ".csv";
        
        // 写入CSV文件
        std::ofstream file(filename);
        if (!file.is_open())
        {
            RCLCPP_ERROR(this->get_logger(), "无法创建文件: %s", filename.c_str());
            return "";
        }
        
        // 写入表头
        file << "timestamp,x,y,z,roll,pitch,yaw\n";
        
        // 写入数据
        for (const auto &pose_stamped : ee_trajectory_path_.poses)
        {
            // 直接使用原始时间戳（秒）
            rclcpp::Time current_time(pose_stamped.header.stamp);
            double timestamp = current_time.seconds();
            
            // 转换姿态为RPY
            double roll, pitch, yaw;
            quaternionToRPY(pose_stamped.pose.orientation, roll, pitch, yaw);
            
            // 写入数据行
            file << std::fixed << std::setprecision(6)
                 << timestamp << ","
                 << pose_stamped.pose.position.x << ","
                 << pose_stamped.pose.position.y << ","
                 << pose_stamped.pose.position.z << ","
                 << roll << ","
                 << pitch << ","
                 << yaw << "\n";
        }
        
        file.close();
        RCLCPP_INFO(this->get_logger(), 
                   "✓ 轨迹已保存: %s (%zu个点)", 
                   filename.c_str(), ee_trajectory_path_.poses.size());
        
        return filename;
    }

    void addTableCollisionObject()
    {
        moveit_msgs::msg::CollisionObject table;
        table.header.frame_id = "base_link";
        table.header.stamp = this->now();
        table.id = "table";

        // 定义桌面尺寸和位置（机械臂安装在桌子中心）
        shape_msgs::msg::SolidPrimitive primitive;
        primitive.type = primitive.BOX;
        primitive.dimensions.resize(3);
        primitive.dimensions[primitive.BOX_X] = 2.0;  // 桌面宽度 1.0m (x方向)
        primitive.dimensions[primitive.BOX_Y] = 2.0;  // 桌面长度 2.0m (y方向)
        primitive.dimensions[primitive.BOX_Z] = 0.05; // 桌面厚度 5cm

        // 桌面位置（机械臂底座在桌子上方5cm）
        geometry_msgs::msg::Pose table_pose;
        table_pose.orientation.w = 1.0;
        table_pose.position.x = 0.0; // 桌子中心与机械臂基座对齐
        table_pose.position.y = 0.0;
        table_pose.position.z = -0.075; // 桌面顶部在 z=-0.05（机械臂底座在桌子上方5cm）

        table.primitives.push_back(primitive);
        table.primitive_poses.push_back(table_pose);
        table.operation = table.ADD;

        std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
        collision_objects.push_back(table);
        planning_scene_interface_->applyCollisionObjects(collision_objects);

        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        RCLCPP_INFO(this->get_logger(), "✓ 已添加桌面 (2.0m×2.0m×0.05m, 机械臂底座在桌面上方5cm)");
    }

    /**
     * @brief 轨迹控制服务回调函数
     * @param request 请求（包含command字段：start/stop/reset）
     * @param response 响应（success和message）
     */
    void handleTrajectoryControl(
        const std::shared_ptr<chery_paint_msg::srv::SendCommand::Request> request,
        std::shared_ptr<chery_paint_msg::srv::SendCommand::Response> response)
    {
        std::string cmd = request->command;
        
        if (cmd == "start")
        {
            is_recording_ = true;
            size_t current_count = 0;
            {
                std::lock_guard<std::mutex> lock(path_mutex_);
                current_count = ee_trajectory_path_.poses.size();
            }
            response->success = true;
            response->message = "轨迹记录已开始（当前已有 " + std::to_string(current_count) + " 个点）";
            RCLCPP_INFO(this->get_logger(), "✓ 轨迹记录已开始（当前已有 %zu 个点）", current_count);
        }
        else if (cmd == "start_with_reset")
        {
            // 先清空再开始记录
            {
                std::lock_guard<std::mutex> lock(path_mutex_);
                size_t old_count = ee_trajectory_path_.poses.size();
                ee_trajectory_path_.poses.clear();
                ee_trajectory_path_.header.stamp = this->now();
                ee_trajectory_publisher_->publish(ee_trajectory_path_);
                if (old_count > 0) {
                    RCLCPP_INFO(this->get_logger(), "  已清空 %zu 个旧轨迹点", old_count);
                }
            }
            is_recording_ = true;
            response->success = true;
            response->message = "轨迹已清空，开始新的记录";
            RCLCPP_INFO(this->get_logger(), "✓ 轨迹已清空，开始新的记录");
        }
        else if (cmd == "stop")
        {
            is_recording_ = false;
            size_t pose_count = 0;
            {
                std::lock_guard<std::mutex> lock(path_mutex_);
                pose_count = ee_trajectory_path_.poses.size();
            }
            response->success = true;
            response->message = "轨迹记录已停止，共 " + std::to_string(pose_count) + " 个位姿";
            RCLCPP_INFO(this->get_logger(), "✓ 轨迹记录已停止，共 %zu 个位姿", pose_count);
        }
        else if (cmd == "stop_with_reset")
        {
            // 先停止再清空
            is_recording_ = false;
            size_t old_count = 0;
            {
                std::lock_guard<std::mutex> lock(path_mutex_);
                old_count = ee_trajectory_path_.poses.size();
                ee_trajectory_path_.poses.clear();
                ee_trajectory_path_.header.stamp = this->now();
                ee_trajectory_publisher_->publish(ee_trajectory_path_);
            }
            response->success = true;
            response->message = "轨迹记录已停止并清空（已清除 " + std::to_string(old_count) + " 个点）";
            RCLCPP_INFO(this->get_logger(), "✓ 轨迹记录已停止并清空（已清除 %zu 个点）", old_count);
        }
        else if (cmd == "reset")
        {
            {
                std::lock_guard<std::mutex> lock(path_mutex_);
                ee_trajectory_path_.poses.clear();
                ee_trajectory_path_.header.stamp = this->now();
                ee_trajectory_publisher_->publish(ee_trajectory_path_);
            }
            response->success = true;
            response->message = "轨迹已重置（清空）";
            RCLCPP_INFO(this->get_logger(), "✓ 轨迹已重置（清空）");
        }
        else if (cmd == "save_to_file")
        {
            // 获取当前时间并创建文件夹
            auto now = std::chrono::system_clock::now();
            auto now_time_t = std::chrono::system_clock::to_time_t(now);
            auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                now.time_since_epoch()) % 1000;
            
            std::tm local_tm;
            localtime_r(&now_time_t, &local_tm);
            
            // 创建日期时间文件夹名 (格式: MMDDHHmm)
            char folder_name[32];
            std::strftime(folder_name, sizeof(folder_name), "%m%d%H%M", &local_tm);
            
            std::string trajectory_base_path = "/home/xuhongwei/AUBO_i10/trajectory";
            std::string folder_path = trajectory_base_path + "/" + folder_name;
            
            // 创建文件夹（如果不存在）
            mkdir(trajectory_base_path.c_str(), 0755);
            mkdir(folder_path.c_str(), 0755);
            
            // 创建文件名 (格式: tracking_data_<timestamp>.csv)
            auto timestamp_sec = std::chrono::duration_cast<std::chrono::seconds>(
                now.time_since_epoch()).count();
            std::string filename = folder_path + "/tracking_data_" + 
                                   std::to_string(timestamp_sec) + ".csv";
            
            // 保存轨迹数据
            std::ofstream outfile(filename);
            if (!outfile.is_open())
            {
                response->success = false;
                response->message = "无法创建文件: " + filename;
                RCLCPP_ERROR(this->get_logger(), "✗ 无法创建文件: %s", filename.c_str());
            }
            else
            {
                size_t pose_count = 0;
                {
                    std::lock_guard<std::mutex> lock(path_mutex_);
                    pose_count = ee_trajectory_path_.poses.size();
                    
                    if (pose_count == 0)
                    {
                        outfile.close();
                        response->success = false;
                        response->message = "轨迹为空，无法保存";
                        RCLCPP_WARN(this->get_logger(), "✗ 轨迹为空，无法保存");
                        return;
                    }
                    
                    // 写入CSV表头
                    outfile << "timestamp,x,y,z,roll,pitch,yaw\n";
                    outfile << std::fixed << std::setprecision(6);
                    
                    // 写入每个位姿数据
                    for (const auto& pose_stamped : ee_trajectory_path_.poses)
                    {
                        // 直接使用原始时间戳（秒）
                        double timestamp = rclcpp::Time(pose_stamped.header.stamp).seconds();
                        double x = pose_stamped.pose.position.x;
                        double y = pose_stamped.pose.position.y;
                        double z = pose_stamped.pose.position.z;
                        
                        double roll, pitch, yaw;
                        quaternionToEuler(pose_stamped.pose.orientation, roll, pitch, yaw);
                        
                        outfile << timestamp << ","
                                << x << ","
                                << y << ","
                                << z << ","
                                << roll << ","
                                << pitch << ","
                                << yaw << "\n";
                    }
                }
                
                outfile.close();
                response->success = true;
                response->message = "轨迹已保存至: " + filename + " (共 " + 
                                    std::to_string(pose_count) + " 个位姿)";
                RCLCPP_INFO(this->get_logger(), "✓ 轨迹已保存至: %s (共 %zu 个位姿)", 
                           filename.c_str(), pose_count);
            }
        }
        else if (cmd == "stop_save_and_reset")
        {
            // 组合命令：停止 -> 保存 -> 清空
            is_recording_ = false;
            
            // 创建时间戳文件夹和文件名
            auto now = std::chrono::system_clock::now();
            auto now_time_t = std::chrono::system_clock::to_time_t(now);
            
            std::tm local_tm;
            localtime_r(&now_time_t, &local_tm);
            
            char folder_name[32];
            std::strftime(folder_name, sizeof(folder_name), "%m%d%H%M", &local_tm);
            
            std::string trajectory_base_path = "/home/xuhongwei/AUBO_i10/trajectory";
            std::string folder_path = trajectory_base_path + "/" + folder_name;
            
            mkdir(trajectory_base_path.c_str(), 0755);
            mkdir(folder_path.c_str(), 0755);
            
            auto timestamp_sec = std::chrono::duration_cast<std::chrono::seconds>(
                now.time_since_epoch()).count();
            std::string filename = folder_path + "/tracking_data_" + 
                                   std::to_string(timestamp_sec) + ".csv";
            
            // 保存并清空
            std::ofstream outfile(filename);
            size_t pose_count = 0;
            
            if (!outfile.is_open())
            {
                response->success = false;
                response->message = "无法创建文件: " + filename;
                RCLCPP_ERROR(this->get_logger(), "✗ 无法创建文件: %s", filename.c_str());
            }
            else
            {
                {
                    std::lock_guard<std::mutex> lock(path_mutex_);
                    pose_count = ee_trajectory_path_.poses.size();
                    
                    if (pose_count == 0)
                    {
                        outfile.close();
                        response->success = false;
                        response->message = "轨迹为空，无法保存";
                        RCLCPP_WARN(this->get_logger(), "✗ 轨迹为空，无法保存");
                        return;
                    }
                    
                    // 写入CSV
                    outfile << "timestamp,x,y,z,roll,pitch,yaw\n";
                    outfile << std::fixed << std::setprecision(6);
                    
                    for (const auto& pose_stamped : ee_trajectory_path_.poses)
                    {
                        double timestamp = rclcpp::Time(pose_stamped.header.stamp).seconds();
                        double x = pose_stamped.pose.position.x;
                        double y = pose_stamped.pose.position.y;
                        double z = pose_stamped.pose.position.z;
                        
                        double roll, pitch, yaw;
                        quaternionToEuler(pose_stamped.pose.orientation, roll, pitch, yaw);
                        
                        outfile << timestamp << ","
                                << x << ","
                                << y << ","
                                << z << ","
                                << roll << ","
                                << pitch << ","
                                << yaw << "\n";
                    }
                    
                    // 清空轨迹
                    ee_trajectory_path_.poses.clear();
                    ee_trajectory_path_.header.stamp = this->now();
                    ee_trajectory_publisher_->publish(ee_trajectory_path_);
                }
                
                outfile.close();
                response->success = true;
                response->message = "轨迹已停止、保存至 " + filename + " 并清空 (共 " + 
                                    std::to_string(pose_count) + " 个位姿)";
                RCLCPP_INFO(this->get_logger(), 
                           "✓ 轨迹已停止、保存至: %s 并清空 (共 %zu 个位姿)", 
                           filename.c_str(), pose_count);
            }
        }
        else
        {
            response->success = false;
            response->message = "未知命令: " + cmd + "（支持: start, stop, reset, start_with_reset, stop_with_reset, save_to_file, stop_save_and_reset）";
            RCLCPP_WARN(this->get_logger(), "✗ 未知命令: %s", cmd.c_str());
        }
    }

    /**
     * @brief 后台线程：定时采集末端当前位姿并发布轨迹
     */
    void publishEndEffectorPose()
    {
        rclcpp::Rate rate(50); // 50Hz
        while (keep_publishing_ && rclcpp::ok())
        {
            try
            {
                // 获取末端坐标系相对于base_link的变换
                geometry_msgs::msg::TransformStamped transform_stamped =
                    tf_buffer_->lookupTransform("base_link", end_effector_frame_, tf2::TimePointZero, tf2::durationFromSec(0.1));

                // 转换为PoseStamped
                geometry_msgs::msg::PoseStamped current_pose_stamped;
                current_pose_stamped.header.frame_id = "base_link";
                current_pose_stamped.header.stamp = this->now(); // 记录当前时间戳
                current_pose_stamped.pose.position.x = transform_stamped.transform.translation.x;
                current_pose_stamped.pose.position.y = transform_stamped.transform.translation.y;
                current_pose_stamped.pose.position.z = transform_stamped.transform.translation.z;
                current_pose_stamped.pose.orientation = transform_stamped.transform.rotation;

                // 仅在记录状态下累积轨迹
                if (is_recording_)
                {
                    std::lock_guard<std::mutex> lock(path_mutex_);

                    // 检查是否与上一个位姿相同（避免静止时重复添加）
                    bool should_add = true;
                    if (!ee_trajectory_path_.poses.empty())
                    {
                        const auto &last_pose = ee_trajectory_path_.poses.back().pose;
                        const auto &current_pose = current_pose_stamped.pose;

                        // 比较位置和姿态（使用小阈值判断是否"相同"）
                        double pos_diff = std::abs(last_pose.position.x - current_pose.position.x) +
                                          std::abs(last_pose.position.y - current_pose.position.y) +
                                          std::abs(last_pose.position.z - current_pose.position.z);
                        double ori_diff = std::abs(last_pose.orientation.x - current_pose.orientation.x) +
                                          std::abs(last_pose.orientation.y - current_pose.orientation.y) +
                                          std::abs(last_pose.orientation.z - current_pose.orientation.z) +
                                          std::abs(last_pose.orientation.w - current_pose.orientation.w);

                        if (pos_diff < 1e-5 && ori_diff < 1e-5)
                        {
                            should_add = false;
                        }
                    }

                    if (should_add)
                    {
                        ee_trajectory_path_.poses.push_back(current_pose_stamped);

                        // 限制轨迹最多保留50000个位姿
                        if (ee_trajectory_path_.poses.size() > 50000)
                        {
                            ee_trajectory_path_.poses.erase(ee_trajectory_path_.poses.begin());
                        }
                    }
                }
                
                // 发布累积轨迹（不修改时间戳）
                ee_trajectory_path_.header.frame_id = "base_link";
                ee_trajectory_path_.header.stamp = this->now();
                ee_trajectory_publisher_->publish(ee_trajectory_path_);
            }
            catch (const tf2::TransformException &ex)
            {
                // 忽略TF错误（机械臂可能还未初始化）
            }

            rate.sleep();
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SceneTrajectoryNode>();

    // 场景设置完成后，节点可以保持运行或退出
    // 这里让它保持运行，以便可以动态更新场景和记录轨迹
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
