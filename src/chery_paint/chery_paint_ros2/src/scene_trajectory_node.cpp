/**
 * @file scene_trajectory_node.cpp
 * @brief 场景设置与轨迹记录节点
 *
 * 功能：
 * - 启动时自动添加桌面碰撞对象（机械臂安装在桌子中心）
 * - 实时获取任意坐标系的位置并发布轨迹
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
#include "chery_paint_msg/srv/save_trajectory.hpp"
#include <thread>
#include <chrono>
#include <algorithm>
#include <atomic>
#include <mutex>

class SceneTrajectoryNode : public rclcpp::Node
{
public:
    SceneTrajectoryNode() : Node("scene_trajectory_node"),
                       keep_publishing_(true),
                       is_recording_(false)
    {
        // 等待 MoveGroup 服务启动
        if (!waitForMoveGroupService())
        {
            RCLCPP_ERROR(this->get_logger(), "✗ MoveGroup 服务超时");
            return;
        }

        // 初始化规划场景接口
        planning_scene_interface_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();

        // 等待planning scene monitor完全启动
        if (!waitForPlanningSceneMonitor())
        {
            RCLCPP_ERROR(this->get_logger(), "✗ Planning scene monitor 启动超时");
            return;
        }

        // 初始化TF监听器
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // 声明并读取记录坐标系参数
        this->declare_parameter("trajectory_record_frame", "gripper_top");
        trajectory_record_frame_ = this->get_parameter("trajectory_record_frame").as_string();

        // 创建轨迹发布器
        recorded_trajectory_publisher_ = this->create_publisher<nav_msgs::msg::Path>("recorded_trajectory", 10);

        // 初始化累积轨迹
        recorded_trajectory_path_.header.frame_id = "base_link";

        // 创建轨迹控制服务
        trajectory_control_service_ = this->create_service<chery_paint_msg::srv::SendCommand>(
            "trajectory_control",
            std::bind(&SceneTrajectoryNode::handleTrajectoryControl, this,
                      std::placeholders::_1, std::placeholders::_2));

        // 创建轨迹保存服务客户端
        save_trajectory_client_ = this->create_client<chery_paint_msg::srv::SaveTrajectory>("save_trajectory");

        // 启动位姿发布线程
        pose_thread_ = std::thread(&SceneTrajectoryNode::publishRecordedTrajectoryPose, this);

        RCLCPP_INFO(this->get_logger(), "场景轨迹节点已启动 (记录坐标系: %s)", trajectory_record_frame_.c_str());
        
        // 使用定时器在节点完全初始化后添加碰撞对象（避免阻塞构造函数）
        collision_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            [this]() {
                addTableCollisionObject();
                RCLCPP_INFO(this->get_logger(), "✓ 桌面碰撞对象已添加");
                collision_timer_->cancel();
            });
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
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr recorded_trajectory_publisher_;
    rclcpp::Service<chery_paint_msg::srv::SendCommand>::SharedPtr trajectory_control_service_;
    rclcpp::Client<chery_paint_msg::srv::SaveTrajectory>::SharedPtr save_trajectory_client_;
    rclcpp::TimerBase::SharedPtr collision_timer_;  // 用于异步添加碰撞对象
    nav_msgs::msg::Path recorded_trajectory_path_;
    std::atomic<bool> keep_publishing_;
    std::atomic<bool> is_recording_;
    std::thread pose_thread_;
    std::mutex path_mutex_;
    std::string trajectory_record_frame_;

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
        auto client = this->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
        int timeout_seconds = 30;
        for (int i = 0; i < timeout_seconds * 2; ++i)
        {
            if (client->wait_for_service(std::chrono::milliseconds(500)))
            {
                return true;
            }
        }
        return false;
    }

    bool waitForPlanningSceneMonitor()
    {
        int max_attempts = 20;
        for (int i = 0; i < max_attempts; ++i)
        {
            auto topic_info = this->get_publishers_info_by_topic("/monitored_planning_scene");
            if (!topic_info.empty())
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
        return false;
    }

    void addTableCollisionObject()
    {
        moveit_msgs::msg::CollisionObject table;
        table.header.frame_id = "base_link";
        table.header.stamp = this->now();
        table.id = "table";

        // 桌面尺寸：长2.0m，宽1.2m
        // 机械臂安装在桌子右上角，基座圆（半径约0.15m）与桌面边缘相切
        // Y轴朝右下，与桌子短边夹角45度
        shape_msgs::msg::SolidPrimitive primitive;
        primitive.type = primitive.BOX;
        primitive.dimensions.resize(3);
        primitive.dimensions[primitive.BOX_X] = 2.0;  // 桌面长度 2.0m
        primitive.dimensions[primitive.BOX_Y] = 1.2;  // 桌面宽度 1.2m
        primitive.dimensions[primitive.BOX_Z] = 0.01; // 桌面厚度 1cm

        // 桌面姿态：绕Z轴旋转+45度（Y轴朝右下）
        geometry_msgs::msg::Pose table_pose;
        tf2::Quaternion q;
        q.setRPY(0, 0, M_PI / 4.0);  // 旋转+45度
        table_pose.orientation.x = q.x();
        table_pose.orientation.y = q.y();
        table_pose.orientation.z = q.z();
        table_pose.orientation.w = q.w();
        
        // 桌面位置计算
        // 机械臂在右上角，基座半径0.15m与边缘相切
        // 旋转+45度后，桌子中心相对机械臂的位置
        const double table_length = 2.0;  // 长边（X方向，旋转前）
        const double table_width = 1.2;   // 短边（Y方向，旋转前）
        const double base_radius = 0.15;  // 机械臂基座半径
        
        // 旋转前坐标系中，机械臂距离桌子右边缘和上边缘都是base_radius
        // 桌子中心在旋转前坐标系中的位置
        double center_x_local = -(table_length / 2.0 - base_radius);  // -0.85m
        double center_y_local = -(table_width / 2.0 - base_radius);   // -0.45m
        
        // 旋转+45度后的中心位置（绕Z轴旋转）
        double cos_45 = std::cos(M_PI / 4.0);
        double sin_45 = std::sin(M_PI / 4.0);
        table_pose.position.x = center_x_local * cos_45 - center_y_local * sin_45;  // 约-0.283m
        table_pose.position.y = center_x_local * sin_45 + center_y_local * cos_45;  // 约-0.919m
        table_pose.position.z = -0.10;  // 桌面顶部在z=-0.10（机械臂底座上方10cm）

        table.primitives.push_back(primitive);
        table.primitive_poses.push_back(table_pose);
        table.operation = table.ADD;

        std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
        collision_objects.push_back(table);
        planning_scene_interface_->applyCollisionObjects(collision_objects);

        std::this_thread::sleep_for(std::chrono::milliseconds(300));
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
                current_count = recorded_trajectory_path_.poses.size();
            }
            response->success = true;
            response->message = "轨迹记录已开始（当前已有 " + std::to_string(current_count) + " 个点）";
        }
        else if (cmd == "start_with_reset")
        {
            {
                std::lock_guard<std::mutex> lock(path_mutex_);
                recorded_trajectory_path_.poses.clear();
                recorded_trajectory_path_.header.stamp = this->now();
                recorded_trajectory_publisher_->publish(recorded_trajectory_path_);
            }
            is_recording_ = true;
            response->success = true;
            response->message = "轨迹已清空，开始新的记录";
        }
        else if (cmd == "stop")
        {
            is_recording_ = false;
            size_t pose_count = 0;
            {
                std::lock_guard<std::mutex> lock(path_mutex_);
                pose_count = recorded_trajectory_path_.poses.size();
            }
            response->success = true;
            response->message = "轨迹记录已停止，共 " + std::to_string(pose_count) + " 个位姿";
        }
        else if (cmd == "stop_with_reset")
        {
            is_recording_ = false;
            size_t old_count = 0;
            {
                std::lock_guard<std::mutex> lock(path_mutex_);
                old_count = recorded_trajectory_path_.poses.size();
                recorded_trajectory_path_.poses.clear();
                recorded_trajectory_path_.header.stamp = this->now();
                recorded_trajectory_publisher_->publish(recorded_trajectory_path_);
            }
            response->success = true;
            response->message = "轨迹记录已停止并清空（已清除 " + std::to_string(old_count) + " 个点）";
        }
        else if (cmd == "reset")
        {
            {
                std::lock_guard<std::mutex> lock(path_mutex_);
                recorded_trajectory_path_.poses.clear();
                recorded_trajectory_path_.header.stamp = this->now();
                recorded_trajectory_publisher_->publish(recorded_trajectory_path_);
            }
            response->success = true;
            response->message = "轨迹已重置（清空）";
        }
        else if (cmd == "save_to_file")
        {
            // 检查轨迹是否为空
            size_t pose_count = 0;
            nav_msgs::msg::Path trajectory_copy;
            {
                std::lock_guard<std::mutex> lock(path_mutex_);
                pose_count = recorded_trajectory_path_.poses.size();
                trajectory_copy = recorded_trajectory_path_;
            }
            
            if (pose_count == 0)
            {
                response->success = false;
                response->message = "轨迹为空，无法保存";
                RCLCPP_WARN(this->get_logger(), "轨迹为空，无法保存");
                return;
            }
            
            // 生成轨迹名称：<坐标系名称>_actual_trajectory
            std::string trajectory_name = trajectory_record_frame_ + "_actual_trajectory";
            
            // 调用trajectory_saver服务（异步，不阻塞）
            if (!save_trajectory_client_->wait_for_service(std::chrono::milliseconds(500)))
            {
                response->success = false;
                response->message = "轨迹保存服务不可用";
                RCLCPP_ERROR(this->get_logger(), "轨迹保存服务不可用");
                return;
            }
            
            auto request = std::make_shared<chery_paint_msg::srv::SaveTrajectory::Request>();
            request->trajectory = trajectory_copy;
            request->name = trajectory_name;
            
            // 异步发送，使用回调处理结果
            save_trajectory_client_->async_send_request(request,
                [this, trajectory_name, pose_count](
                    rclcpp::Client<chery_paint_msg::srv::SaveTrajectory>::SharedFuture future) {
                    try {
                        auto result = future.get();
                        if (result->success) {
                            RCLCPP_INFO(this->get_logger(), "轨迹保存成功: %s (共 %zu 个位姿)", 
                                       trajectory_name.c_str(), pose_count);
                        } else {
                            RCLCPP_ERROR(this->get_logger(), "轨迹保存失败: %s", result->message.c_str());
                        }
                    } catch (const std::exception& e) {
                        RCLCPP_ERROR(this->get_logger(), "轨迹保存异常: %s", e.what());
                    }
                });
            
            // 立即返回成功
            response->success = true;
            response->message = "轨迹保存请求已发送: " + trajectory_name + " (共 " + 
                                std::to_string(pose_count) + " 个位姿)";
            RCLCPP_INFO(this->get_logger(), "轨迹保存请求已发送: %s", trajectory_name.c_str());
        }
        else if (cmd == "stop_save_and_reset")
        {
            // 组合命令：停止 -> 保存 -> 清空
            is_recording_ = false;
            
            // 获取轨迹数据
            size_t pose_count = 0;
            nav_msgs::msg::Path trajectory_copy;
            {
                std::lock_guard<std::mutex> lock(path_mutex_);
                pose_count = recorded_trajectory_path_.poses.size();
                trajectory_copy = recorded_trajectory_path_;
            }
            
            if (pose_count == 0)
            {
                response->success = false;
                response->message = "轨迹为空，无法保存";
                RCLCPP_WARN(this->get_logger(), "轨迹为空，无法保存");
                return;
            }
            
            // 生成轨迹名称
            std::string trajectory_name = trajectory_record_frame_ + "_actual_trajectory";
            
            // 调用trajectory_saver服务（异步，不阻塞）
            if (!save_trajectory_client_->wait_for_service(std::chrono::milliseconds(500)))
            {
                response->success = false;
                response->message = "轨迹保存服务不可用";
                RCLCPP_ERROR(this->get_logger(), "轨迹保存服务不可用");
                return;
            }
            
            auto request = std::make_shared<chery_paint_msg::srv::SaveTrajectory::Request>();
            request->trajectory = trajectory_copy;
            request->name = trajectory_name;
            
            // 异步发送，使用回调处理结果
            save_trajectory_client_->async_send_request(request,
                [this, trajectory_name, pose_count](
                    rclcpp::Client<chery_paint_msg::srv::SaveTrajectory>::SharedFuture future) {
                    try {
                        auto result = future.get();
                        if (result->success) {
                            RCLCPP_INFO(this->get_logger(), "轨迹已停止、保存: %s (共 %zu 个位姿)", 
                                       trajectory_name.c_str(), pose_count);
                        } else {
                            RCLCPP_ERROR(this->get_logger(), "轨迹保存失败: %s", result->message.c_str());
                        }
                    } catch (const std::exception& e) {
                        RCLCPP_ERROR(this->get_logger(), "轨迹保存异常: %s", e.what());
                    }
                });
            
            // 清空轨迹（立即执行，不等待保存完成）
            {
                std::lock_guard<std::mutex> lock(path_mutex_);
                recorded_trajectory_path_.poses.clear();
                recorded_trajectory_path_.header.stamp = this->now();
                recorded_trajectory_publisher_->publish(recorded_trajectory_path_);
            }
            
            // 立即返回成功
            response->success = true;
            response->message = "轨迹已停止、保存并清空: " + trajectory_name + " (共 " + 
                                std::to_string(pose_count) + " 个位姿)";
            RCLCPP_INFO(this->get_logger(), "轨迹保存请求已发送并清空: %s", trajectory_name.c_str());
        }
        else
        {
            response->success = false;
            response->message = "未知命令: " + cmd + "（支持: start, stop, reset, start_with_reset, stop_with_reset, save_to_file, stop_save_and_reset）";
            RCLCPP_WARN(this->get_logger(), "未知命令: %s", cmd.c_str());
        }
    }

    /**
     * @brief 后台线程：定时采集末端当前位姿并发布轨迹
     */
    void publishRecordedTrajectoryPose()
    {
        rclcpp::Rate rate(50); // 50Hz
        while (keep_publishing_ && rclcpp::ok())
        {
            try
            {
                // 获取轨迹记录坐标系相对于base_link的变换
                geometry_msgs::msg::TransformStamped transform_stamped =
                    tf_buffer_->lookupTransform("base_link", trajectory_record_frame_, tf2::TimePointZero, tf2::durationFromSec(0.1));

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
                    if (!recorded_trajectory_path_.poses.empty())
                    {
                        const auto &last_pose = recorded_trajectory_path_.poses.back().pose;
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
                        recorded_trajectory_path_.poses.push_back(current_pose_stamped);

                        // 限制轨迹最多保留50000个位姿
                        if (recorded_trajectory_path_.poses.size() > 50000)
                        {
                            recorded_trajectory_path_.poses.erase(recorded_trajectory_path_.poses.begin());
                        }
                    }
                }
                
                // 发布累积轨迹（不修改时间戳）
                recorded_trajectory_path_.header.frame_id = "base_link";
                recorded_trajectory_path_.header.stamp = this->now();
                recorded_trajectory_publisher_->publish(recorded_trajectory_path_);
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
