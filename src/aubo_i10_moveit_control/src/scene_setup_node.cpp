/**
 * @file scene_setup_node.cpp
 * @brief 场景设置节点 - 在MoveIt环境中添加障碍物并发布末端轨迹
 *
 * 功能：
 * - 启动时自动添加桌面和墙壁碰撞对象
 * - 实时获取机械臂末端位置并发布轨迹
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
#include <thread>
#include <chrono>
#include <algorithm>
#include <atomic>
#include <mutex>

class SceneSetupNode : public rclcpp::Node
{
public:
    SceneSetupNode() : Node("scene_setup_node"), keep_publishing_(true)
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

        // 添加障碍物
        addTableCollisionObject();
        addWallCollisionObject();

        RCLCPP_INFO(this->get_logger(), "✓ 场景设置完成，障碍物已添加");

        // 初始化TF监听器
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // 创建末端轨迹发布器
        ee_trajectory_publisher_ = this->create_publisher<nav_msgs::msg::Path>("ee_trajectory", 10);

        // 初始化累积轨迹
        ee_trajectory_path_.header.frame_id = "base_link";

        // 启动末端位姿发布线程
        pose_thread_ = std::thread(&SceneSetupNode::publishEndEffectorPose, this);

        RCLCPP_INFO(this->get_logger(), "✓ 末端轨迹发布已启动");
    }

    ~SceneSetupNode()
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
    nav_msgs::msg::Path ee_trajectory_path_;
    std::atomic<bool> keep_publishing_;
    std::thread pose_thread_;
    std::mutex path_mutex_;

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

    void addTableCollisionObject()
    {
        moveit_msgs::msg::CollisionObject table;
        table.header.frame_id = "base_link";
        table.header.stamp = this->now();
        table.id = "table";

        // 定义桌面尺寸和位置（机械臂位于桌子中心）
        shape_msgs::msg::SolidPrimitive primitive;
        primitive.type = primitive.BOX;
        primitive.dimensions.resize(3);
        primitive.dimensions[primitive.BOX_X] = 1.0;  // 桌面宽度 1.0m (x方向)
        primitive.dimensions[primitive.BOX_Y] = 2.0;  // 桌面长度 2.0m (y方向)
        primitive.dimensions[primitive.BOX_Z] = 0.05; // 桌面厚度 5cm

        // 桌面位置（机械臂位于桌子中心）
        geometry_msgs::msg::Pose table_pose;
        table_pose.orientation.w = 1.0;
        table_pose.position.x = 0.0; // 桌子中心与机械臂对齐
        table_pose.position.y = 0.0;
        table_pose.position.z = -0.025; // 桌面顶部在 z=0

        table.primitives.push_back(primitive);
        table.primitive_poses.push_back(table_pose);
        table.operation = table.ADD;

        std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
        collision_objects.push_back(table);
        planning_scene_interface_->applyCollisionObjects(collision_objects);

        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        RCLCPP_INFO(this->get_logger(), "✓ 已添加桌面 (1.0m×2.0m×0.05m, 机械臂位于中心)");
    }

    void addWallCollisionObject()
    {
        moveit_msgs::msg::CollisionObject wall;
        wall.header.frame_id = "base_link";
        wall.header.stamp = this->now();
        wall.id = "back_wall";

        // 定义墙壁尺寸和位置
        shape_msgs::msg::SolidPrimitive primitive;
        primitive.type = primitive.BOX;
        primitive.dimensions.resize(3);
        primitive.dimensions[primitive.BOX_X] = 0.05; // 墙厚度 5cm
        primitive.dimensions[primitive.BOX_Y] = 2.0;  // 墙宽度 2m
        primitive.dimensions[primitive.BOX_Z] = 2.0;  // 墙高度 2m

        // 墙壁位置
        geometry_msgs::msg::Pose wall_pose;
        wall_pose.orientation.w = 1.0;
        wall_pose.position.x = -1.2; // x轴负方向1.2m
        wall_pose.position.y = 0.0;
        wall_pose.position.z = 1.0; // 墙中心高度1m

        wall.primitives.push_back(primitive);
        wall.primitive_poses.push_back(wall_pose);
        wall.operation = wall.ADD;

        std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
        collision_objects.push_back(wall);
        planning_scene_interface_->applyCollisionObjects(collision_objects);

        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        RCLCPP_INFO(this->get_logger(), "✓ 已添加后墙 (x=-1.2m, 2m×2m×0.05m)");
    }

    /**
     * @brief 后台线程：定时采集末端当前位姿并发布轨迹
     */
    void publishEndEffectorPose()
    {
        rclcpp::Rate rate(20); // 20Hz
        while (keep_publishing_ && rclcpp::ok())
        {
            try
            {
                // 获取末端坐标系相对于base_link的变换
                geometry_msgs::msg::TransformStamped transform_stamped =
                    tf_buffer_->lookupTransform("base_link", "wrist3_Link", tf2::TimePointZero, tf2::durationFromSec(0.1));

                // 转换为PoseStamped
                geometry_msgs::msg::PoseStamped current_pose_stamped;
                current_pose_stamped.header = transform_stamped.header;
                current_pose_stamped.header.frame_id = "base_link";
                current_pose_stamped.pose.position.x = transform_stamped.transform.translation.x;
                current_pose_stamped.pose.position.y = transform_stamped.transform.translation.y;
                current_pose_stamped.pose.position.z = transform_stamped.transform.translation.z;
                current_pose_stamped.pose.orientation = transform_stamped.transform.rotation;

                // 累积到轨迹
                {
                    std::lock_guard<std::mutex> lock(path_mutex_);
                    
                    // 检查是否与上一个位姿相同（避免静止时重复添加）
                    bool should_add = true;
                    if (!ee_trajectory_path_.poses.empty())
                    {
                        const auto& last_pose = ee_trajectory_path_.poses.back().pose;
                        const auto& current_pose = current_pose_stamped.pose;
                        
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
                        
                        // 限制轨迹最多保留500个位姿
                        if (ee_trajectory_path_.poses.size() > 500)
                        {
                            ee_trajectory_path_.poses.erase(ee_trajectory_path_.poses.begin());
                        }
                        
                        ee_trajectory_path_.header.stamp = this->now();
                        
                        // 发布累积轨迹
                        ee_trajectory_publisher_->publish(ee_trajectory_path_);
                    }
                }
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
    auto node = std::make_shared<SceneSetupNode>();

    // 场景设置完成后，节点可以保持运行或退出
    // 这里让它保持运行，以便可以动态更新场景
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
