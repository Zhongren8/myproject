/**
 * @file scene_setup_node.cpp
 * @brief 场景设置节点 - 在MoveIt环境中添加障碍物
 *
 * 功能：
 * - 启动时自动添加桌面和墙壁碰撞对象
 * - 通过launch文件启动，环境配置与控制逻辑分离
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <thread>
#include <chrono>

class SceneSetupNode : public rclcpp::Node
{
public:
    SceneSetupNode() : Node("scene_setup_node")
    {
        RCLCPP_INFO(this->get_logger(), "场景设置节点启动...");

        // 等待MoveGroup启动
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // 初始化规划场景接口
        planning_scene_interface_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();

        // 添加障碍物
        addTableCollisionObject();
        addWallCollisionObject();

        RCLCPP_INFO(this->get_logger(), "✓ 场景设置完成，障碍物已添加");
    }

private:
    std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> planning_scene_interface_;

    void addTableCollisionObject()
    {
        moveit_msgs::msg::CollisionObject table;
        table.header.frame_id = "base_link";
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
        planning_scene_interface_->addCollisionObjects(collision_objects);

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        RCLCPP_INFO(this->get_logger(), "✓ 已添加桌面碰撞物体 (1.0m x 2.0m x 0.05m, 机械臂位于中心)");
    }

    void addWallCollisionObject()
    {
        moveit_msgs::msg::CollisionObject wall;
        wall.header.frame_id = "base_link";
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
        wall_pose.position.x = -1.5; // x轴负方向1.5m
        wall_pose.position.y = 0.0;
        wall_pose.position.z = 1.0; // 墙中心高度1m

        wall.primitives.push_back(primitive);
        wall.primitive_poses.push_back(wall_pose);
        wall.operation = wall.ADD;

        std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
        collision_objects.push_back(wall);
        planning_scene_interface_->addCollisionObjects(collision_objects);

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        RCLCPP_INFO(this->get_logger(), "✓ 已添加后方墙壁碰撞物体 (x=-1.5m, 2m x 2m x 0.05m)");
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
