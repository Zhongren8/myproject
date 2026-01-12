/**
 * @file trajectory_following.cpp
 * @brief 笛卡尔空间轨迹跟随节点 - 让机械臂沿椭圆弧运动
 *
 * 功能说明：
 * 1. 定义一个椭圆弧形状的PoseArray轨迹
 * 2. 使用MoveIt2的computeCartesianPath进行轨迹规划
 * 3. 执行轨迹，让机械臂末端依次经过各个点
 * 4. 完成后返回初始位置
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <memory>
#include <thread>
#include <atomic>
#include <mutex>

using moveit::planning_interface::MoveGroupInterface;

// 全局变量
std::shared_ptr<rclcpp::Node> node;
std::shared_ptr<MoveGroupInterface> move_group;
rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher;
rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr current_pose_publisher; // 改为Path类型
std::shared_ptr<tf2_ros::Buffer> tf_buffer;
std::shared_ptr<tf2_ros::TransformListener> tf_listener;

// 线程控制变量
std::atomic<bool> keep_publishing{true}; // 控制轨迹发布线程的运行
std::atomic<int> publish_count{0};       // 统计成功发布次数
std::mutex tf_mutex;                     // 保护TF查询的互斥锁
nav_msgs::msg::Path ee_trajectory_path;  // 累积末端轨迹
std::mutex path_mutex;                   // 保护轨迹数据的互斥锁

/**
 * @brief 生成椭圆弧形状的PoseArray
 *
 * @param center_x 椭圆中心X坐标
 * @param center_y 椭圆中心Y坐标
 * @param center_z 椭圆中心Z坐标
 * @param a 椭圆长半轴（X方向）
 * @param b 椭圆短半轴（Y方向）
 * @param num_points 采样点数量
 * @param start_angle 起始角度（弧度）
 * @param end_angle 结束角度（弧度）
 * @return geometry_msgs::msg::PoseArray
 */
geometry_msgs::msg::PoseArray generateEllipseArc(
    double center_x, double center_y, double center_z,
    double a, double b,
    int num_points,
    double start_angle, double end_angle)
{
    geometry_msgs::msg::PoseArray pose_array;
    pose_array.header.frame_id = "base_link";
    pose_array.header.stamp = node->now();

    // 生成椭圆弧上的点
    double angle_step = (end_angle - start_angle) / (num_points - 1);

    for (int i = 0; i < num_points; ++i)
    {
        double angle = start_angle + i * angle_step;

        geometry_msgs::msg::Pose pose;

        // 椭圆参数方程
        pose.position.x = center_x + a * cos(angle);
        pose.position.y = center_y + b * sin(angle);
        pose.position.z = center_z;

        // 设置姿态：让末端法向始终指向下方（-Z方向）
        // 这里使用固定姿态，也可以根据轨迹切线方向调整
        tf2::Quaternion orientation;
        orientation.setRPY(M_PI, 0, 0); // Roll=180°, Pitch=0, Yaw=0
        pose.orientation = tf2::toMsg(orientation);

        pose_array.poses.push_back(pose);
    }

    RCLCPP_INFO(node->get_logger(), "✓ 生成椭圆弧轨迹: %zu 个点", pose_array.poses.size());
    RCLCPP_INFO(node->get_logger(), "  中心: (%.3f, %.3f, %.3f)", center_x, center_y, center_z);
    RCLCPP_INFO(node->get_logger(), "  长半轴: %.3f m, 短半轴: %.3f m", a, b);
    RCLCPP_INFO(node->get_logger(), "  角度范围: %.1f° ~ %.1f°",
                start_angle * 180.0 / M_PI, end_angle * 180.0 / M_PI);

    return pose_array;
}

/**
 * @brief 执行笛卡尔轨迹
 *
 * @param waypoints 路径点序列
 * @param eef_step 末端步长（米）
 * @param jump_threshold 跳跃阈值
 * @return true 执行成功
 * @return false 执行失败
 */
bool executeCartesianTrajectory(
    const std::vector<geometry_msgs::msg::Pose> &waypoints,
    double eef_step = 0.005,
    double jump_threshold = 5.0)
{
    RCLCPP_INFO(node->get_logger(), "→ 开始笛卡尔轨迹规划 (%zu 个路径点)", waypoints.size());

    // 关键修改：设置当前状态作为规划起始状态
    // 确保笛卡尔路径从当前关节位置开始，IK求解会优先选择近邻解
    move_group->setStartStateToCurrentState();

    // 计算笛卡尔路径
    moveit_msgs::msg::RobotTrajectory trajectory;
    double fraction = move_group->computeCartesianPath(
        waypoints,
        eef_step,       // 末端执行器步长
        jump_threshold, // 跳跃阈值（0表示禁用）
        trajectory);

    RCLCPP_INFO(node->get_logger(), "→ 轨迹规划完成度: %.1f%%", fraction * 100.0);

    // 只有当轨迹完成度足够高时才执行（放宽到90%）
    if (fraction > 0.90)
    {
        // 设置速度和加速度缩放因子
        move_group->setMaxVelocityScalingFactor(0.3);     // 30%最大速度
        move_group->setMaxAccelerationScalingFactor(0.3); // 30%最大加速度

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        plan.trajectory_ = trajectory;

        auto result = move_group->execute(plan);

        if (result == moveit::core::MoveItErrorCode::SUCCESS)
        {
            RCLCPP_INFO(node->get_logger(), "✓ 轨迹执行成功");
            return true;
        }
        else
        {
            RCLCPP_ERROR(node->get_logger(), "✗ 轨迹执行失败，错误码: %d", result.val);
            return false;
        }
    }
    else
    {
        RCLCPP_WARN(node->get_logger(), "✗ 轨迹规划不完整 (%.1f%%)，取消执行", fraction * 100.0);
        RCLCPP_WARN(node->get_logger(), "  建议: 增加路径点数量或减小步长");
        return false;
    }
}

/**
 * @brief 移动到指定姿态
 *
 * @param target_pose 目标姿态
 * @return true 成功
 * @return false 失败
 */
bool moveToPose(const geometry_msgs::msg::Pose &target_pose)
{
    // 关键修改：设置当前状态作为规划起始状态
    // 这样IK求解器会优先选择离当前关节位置最近的解
    move_group->setStartStateToCurrentState();

    move_group->setPoseTarget(target_pose);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    auto result = move_group->plan(plan);

    if (result == moveit::core::MoveItErrorCode::SUCCESS)
    {
        move_group->execute(plan);
        RCLCPP_INFO(node->get_logger(), "✓ 移动到目标位置成功");
        return true;
    }
    else
    {
        RCLCPP_ERROR(node->get_logger(), "✗ 规划失败");
        return false;
    }
}

/**
 * @brief 发布轨迹路径可视化
 */
void publishTrajectoryPath(const std::vector<geometry_msgs::msg::Pose> &waypoints)
{
    nav_msgs::msg::Path path_msg;
    path_msg.header.frame_id = "base_link";
    path_msg.header.stamp = node->now();

    for (const auto &pose : waypoints)
    {
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header = path_msg.header;
        pose_stamped.pose = pose;
        path_msg.poses.push_back(pose_stamped);
    }

    path_publisher->publish(path_msg);
    RCLCPP_INFO(node->get_logger(), "✓ 已发布轨迹路径可视化 (%zu 个点)", waypoints.size());
}

/**
 * @brief 发布当前末端位置（用于实时轨迹显示）
 * 使用TF2监听器获取，不会阻塞
 */
void publishCurrentPose()
{
    try
    {
        // 使用互斥锁保护TF查询
        std::lock_guard<std::mutex> lock(tf_mutex);

        // 使用TF2获取末端执行器相对于base_link的变换
        // 使用 rclcpp::Time(0) 获取最新可用的transform
        geometry_msgs::msg::TransformStamped transform_stamped =
            tf_buffer->lookupTransform("base_link", "ee_link", rclcpp::Time(0), rclcpp::Duration::from_seconds(0.1));

        // 转换为PoseStamped
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header.stamp = node->now();
        pose_stamped.header.frame_id = "base_link";
        pose_stamped.pose.position.x = transform_stamped.transform.translation.x;
        pose_stamped.pose.position.y = transform_stamped.transform.translation.y;
        pose_stamped.pose.position.z = transform_stamped.transform.translation.z;
        pose_stamped.pose.orientation = transform_stamped.transform.rotation;

        // 累积到轨迹路径中
        {
            std::lock_guard<std::mutex> path_lock(path_mutex);
            ee_trajectory_path.poses.push_back(pose_stamped);

            // 限制轨迹点数量，避免内存无限增长（保留最近500个点）
            if (ee_trajectory_path.poses.size() > 500)
            {
                ee_trajectory_path.poses.erase(ee_trajectory_path.poses.begin());
            }

            // 更新时间戳
            ee_trajectory_path.header.stamp = node->now();
            ee_trajectory_path.header.frame_id = "base_link";

            // 发布完整轨迹
            current_pose_publisher->publish(ee_trajectory_path);
        }

        publish_count.fetch_add(1); // 成功发布计数
    }
    catch (const tf2::TransformException &ex)
    {
        // TF查找失败，仅在前10次打印错误
        static int error_count = 0;
        if (error_count < 10)
        {
            RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
                                 "[轨迹发布] TF查询失败: %s", ex.what());
            error_count++;
        }
    }
}

/**
 * @brief 末端轨迹发布线程函数
 * 独立线程以10Hz频率持续发布末端位置，用于实时轨迹可视化
 */
void trajectoryPublishingThread()
{
    RCLCPP_INFO(node->get_logger(), "[轨迹发布线程] 启动，频率: 10Hz");

    // 等待TF可用（最多等待5秒）
    RCLCPP_INFO(node->get_logger(), "[轨迹发布线程] 等待TF变换可用...");
    for (int i = 0; i < 50; ++i)
    {
        try
        {
            tf_buffer->lookupTransform("base_link", "ee_link", rclcpp::Time(0), rclcpp::Duration::from_seconds(0.1));
            RCLCPP_INFO(node->get_logger(), "[轨迹发布线程] ✓ TF变换已就绪");
            break;
        }
        catch (const tf2::TransformException &ex)
        {
            if (i == 49)
            {
                RCLCPP_ERROR(node->get_logger(), "[轨迹发布线程] TF变换超时: %s", ex.what());
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    // 10Hz = 100ms周期
    auto period = std::chrono::milliseconds(100);
    int loop_count = 0;

    while (keep_publishing.load() && rclcpp::ok())
    {
        publishCurrentPose();
        std::this_thread::sleep_for(period);

        // 每50次循环（5秒）报告一次状态
        loop_count++;
        if (loop_count % 50 == 0)
        {
            int count = publish_count.load();
            RCLCPP_INFO(node->get_logger(), "[轨迹发布线程] 运行中，已发布 %d 次", count);
        }
    }

    RCLCPP_INFO(node->get_logger(), "[轨迹发布线程] 已停止，总共发布 %d 次", publish_count.load());
}

/**
 * @brief 保存当前位置
 */
geometry_msgs::msg::Pose getCurrentPose()
{
    return move_group->getCurrentPose().pose;
}

/**
 * @brief 打印位姿信息
 */
void printPose(const geometry_msgs::msg::Pose &pose, const std::string &name)
{
    RCLCPP_INFO(node->get_logger(), "%s: pos=(%.3f, %.3f, %.3f), ori=(%.3f, %.3f, %.3f, %.3f)",
                name.c_str(),
                pose.position.x, pose.position.y, pose.position.z,
                pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
}

int main(int argc, char **argv)
{
    // 初始化ROS2
    rclcpp::init(argc, argv);

    // 创建节点
    node = std::make_shared<rclcpp::Node>(
        "trajectory_following_node",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

    // 在单独的线程中处理ROS2回调
    std::thread spin_thread([&]()
                            { rclcpp::spin(node); });

    // 创建MoveGroupInterface
    RCLCPP_INFO(node->get_logger(), "========================================");
    RCLCPP_INFO(node->get_logger(), "  笛卡尔空间轨迹跟随演示");
    RCLCPP_INFO(node->get_logger(), "========================================");

    move_group = std::make_shared<MoveGroupInterface>(node, "manipulator");

    // 创建TF2监听器（用于获取末端实时位置）
    tf_buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);

    // 创建可视化发布器
    path_publisher = node->create_publisher<nav_msgs::msg::Path>("/planned_trajectory_path", 10);
    current_pose_publisher = node->create_publisher<nav_msgs::msg::Path>("/ee_pose_trace", 10);

    // 初始化末端轨迹Path
    ee_trajectory_path.header.frame_id = "base_link";
    ee_trajectory_path.poses.clear();

    // 启动末端轨迹发布线程（独立线程，与运动规划线程分离）
    keep_publishing.store(true);
    std::thread trajectory_thread(trajectoryPublishingThread);
    RCLCPP_INFO(node->get_logger(), "✓ 末端轨迹发布线程已启动 (独立线程, 10Hz)");

    // 设置规划参数
    move_group->setPlanningTime(10.0);
    move_group->setNumPlanningAttempts(10);
    move_group->setMaxVelocityScalingFactor(0.3);
    move_group->setMaxAccelerationScalingFactor(0.3);

    // 设置规划算法为 TRRT (Transition-based RRT)
    move_group->setPlannerId("TRRTkConfigDefault");

    RCLCPP_INFO(node->get_logger(), "✓ MoveGroupInterface 初始化完成");
    RCLCPP_INFO(node->get_logger(), "  规划组: %s", move_group->getName().c_str());
    RCLCPP_INFO(node->get_logger(), "  末端执行器: %s", move_group->getEndEffectorLink().c_str());
    RCLCPP_INFO(node->get_logger(), "  规划算法: %s", move_group->getPlannerId().c_str());

    // ============================================================
    // 主流程
    // ============================================================

    // 1. 保存初始位置
    RCLCPP_INFO(node->get_logger(), "\n[步骤 1/5] 记录初始位置");
    geometry_msgs::msg::Pose initial_pose = getCurrentPose();
    printPose(initial_pose, "初始位置");

    // 2. 生成椭圆弧轨迹（以当前位置为圆心）
    RCLCPP_INFO(node->get_logger(), "\n[步骤 2/5] 生成椭圆弧轨迹（以当前位置为圆心）");

    // 获取当前末端位置，作为椭圆圆心
    geometry_msgs::msg::Pose current_pose = getCurrentPose();
    double center_x = current_pose.position.x; // 椭圆中心X = 当前X
    double center_y = current_pose.position.y; // 椭圆中心Y = 当前Y
    double center_z = current_pose.position.z; // 椭圆中心Z = 当前Z

    RCLCPP_INFO(node->get_logger(), "✓ 当前末端位置作为椭圆圆心: (%.3f, %.3f, %.3f)",
                center_x, center_y, center_z);

    // 椭圆弧参数（在XY平面内，Z固定）
    double a = 0.15;     // 长半轴 15cm（直径30cm）
    double b = 0.10;     // 短半轴 10cm
    int num_points = 30; // 轨迹点数量

    // 计算起始角度：让椭圆从当前位置开始
    // 当前位置就是圆心，为了让轨迹从当前点开始，需要先移动到椭圆边缘的某个点
    // 这里选择沿X正方向的点作为起点
    double start_angle = 0.0;      // 起始角度 0°（X正方向）
    double end_angle = M_PI * 2.0; // 结束角度 360°（完整圆）

    // 自定义姿态：末端朝下（Z轴朝下）
    tf2::Quaternion orientation;
    orientation.setRPY(M_PI, 0, 0); // Roll=180°，末端朝下
    geometry_msgs::msg::Quaternion fixed_orientation = tf2::toMsg(orientation);

    // 生成椭圆弧轨迹（在XY平面，从当前位置开始）
    geometry_msgs::msg::PoseArray ellipse_trajectory;
    ellipse_trajectory.header.frame_id = "base_link";
    ellipse_trajectory.header.stamp = node->now();

    double angle_step = (end_angle - start_angle) / (num_points - 1);
    for (int i = 0; i < num_points; ++i)
    {
        double angle = start_angle + i * angle_step;
        geometry_msgs::msg::Pose pose;

        // 椭圆参数方程（在XY平面）
        pose.position.x = center_x + a * cos(angle);
        pose.position.y = center_y + b * sin(angle);
        pose.position.z = center_z; // Z坐标固定（与圆心相同）

        // 设置姿态：末端朝下（Z轴朝下）
        pose.orientation = fixed_orientation;

        ellipse_trajectory.poses.push_back(pose);
    }

    RCLCPP_INFO(node->get_logger(), "✓ 生成椭圆轨迹: %zu 个点（XY平面，Z=%.2fm）", ellipse_trajectory.poses.size(), center_z);
    RCLCPP_INFO(node->get_logger(), "  中心: (%.3f, %.3f, %.3f)", center_x, center_y, center_z);
    RCLCPP_INFO(node->get_logger(), "  长轴: %.2f m, 短轴: %.2f m", a * 2, b * 2);

    // 发布计划轨迹路径可视化
    std::vector<geometry_msgs::msg::Pose> waypoints_viz(ellipse_trajectory.poses.begin(), ellipse_trajectory.poses.end());
    publishTrajectoryPath(waypoints_viz);

    // 3. 移动到椭圆起点（圆心沿X方向偏移a）
    RCLCPP_INFO(node->get_logger(), "\n[步骤 3/5] 移动到椭圆起点");
    geometry_msgs::msg::Pose start_pose;
    start_pose.position.x = center_x + a; // 沿X正方向
    start_pose.position.y = center_y;
    start_pose.position.z = center_z;
    start_pose.orientation = fixed_orientation;

    printPose(start_pose, "椭圆起点");

    if (!moveToPose(start_pose))
    {
        RCLCPP_ERROR(node->get_logger(), "移动到椭圆起点失败");
    }
    else
    {
        RCLCPP_INFO(node->get_logger(), "✓ 已到达椭圆起点");
    }

    // 4. 执行椭圆弧轨迹
    RCLCPP_INFO(node->get_logger(), "\n[步骤 4/5] 执行椭圆弧轨迹跟随");

    // 将PoseArray转换为vector<Pose>用于执行
    std::vector<geometry_msgs::msg::Pose> waypoints(
        ellipse_trajectory.poses.begin(),
        ellipse_trajectory.poses.end());

    // 执行轨迹
    if (!executeCartesianTrajectory(waypoints, 0.01, 0.0))
    {
        RCLCPP_ERROR(node->get_logger(), "椭圆弧轨迹执行失败");
    }
    else
    {
        RCLCPP_INFO(node->get_logger(), "✓ 椭圆弧轨迹执行成功");
    }

    // 5. 返回初始位置
    RCLCPP_INFO(node->get_logger(), "\n[步骤 5/5] 返回初始位置");
    if (!moveToPose(initial_pose))
    {
        RCLCPP_ERROR(node->get_logger(), "返回初始位置失败");
    }
    else
    {
        RCLCPP_INFO(node->get_logger(), "✓ 已返回初始位置");
    }

    RCLCPP_INFO(node->get_logger(), "\n========================================");
    RCLCPP_INFO(node->get_logger(), "  轨迹跟随演示完成！");
    RCLCPP_INFO(node->get_logger(), "  持续发布末端实时轨迹，按Ctrl+C退出");
    RCLCPP_INFO(node->get_logger(), "========================================\n");

    // 保持程序运行，继续发布实时轨迹
    RCLCPP_INFO(node->get_logger(), "💡 提示：在RViz中查看 /ee_pose_trace 话题（绿色轨迹）");
    RCLCPP_INFO(node->get_logger(), "💡 提示：移动机械臂可以看到实时轨迹追踪效果");
    RCLCPP_INFO(node->get_logger(), "💡 线程状态：");
    RCLCPP_INFO(node->get_logger(), "   - 主线程：运动规划与控制");
    RCLCPP_INFO(node->get_logger(), "   - ROS回调线程：处理ROS消息");
    RCLCPP_INFO(node->get_logger(), "   - 轨迹发布线程：实时发布末端位置");

    // 等待用户Ctrl+C终止，正确关闭所有线程
    if (spin_thread.joinable())
    {
        spin_thread.join();
    }

    // 停止轨迹发布线程
    RCLCPP_INFO(node->get_logger(), "正在停止轨迹发布线程...");
    keep_publishing.store(false);
    if (trajectory_thread.joinable())
    {
        trajectory_thread.join();
    }
    RCLCPP_INFO(node->get_logger(), "所有线程已安全退出");

    return 0;
}
