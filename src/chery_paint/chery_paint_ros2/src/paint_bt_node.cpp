/**
 * @file paint_bt_node.cpp
 * @brief 喷漆行为树管理节点 - 基于 BehaviorTree.CPP
 *
 * 功能：
 * 1. 接收命令服务 (~/send_command)
 * 2. 动态加载和执行行为树
 * 3. 支持多种任务：paint, paint_loop, reset, test, stop, capture_point_cloud
 *
 * 服务接口:
 *   ~/send_command (chery_paint_msg/srv/SendCommand)
 *     - command: "paint"                    = 执行单次喷漆任务
 *     - command: "paint_loop"               = 循环执行喷漆任务
 *     - command: "reset"                    = 复位到Home位姿
 *     - command: "test"                     = 执行位姿测试任务
 *     - command: "paint_test"               = 执行测试任务(从文件读取轨迹)
 *     - command: "capture_point_cloud"      = 执行单次点云采集
 *     - command: "capture_point_cloud -l"   = 循环执行点云采集
 *     - command: "stop"                     = 停止当前任务
 */

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/bt_cout_logger.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>
#include <behaviortree_cpp/xml_parsing.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "chery_paint_ros2/behaviors.hpp"
#include "chery_paint_ros2/moveit_interface.hpp"
#include "chery_paint_msg/srv/send_command.hpp"

#include <thread>
#include <atomic>
#include <mutex>
#include <fstream>
#include <sstream>
#include <iostream>
#include <algorithm>

// ============================================================================
// 等待用户确认的行为节点（在 paint_bt_node.cpp 内部定义）
// ============================================================================

/**
 * @brief 等待用户在终端按 Enter 键确认的行为节点
 * 
 * 用于循环任务中，每次循环等待用户确认后再继续执行。
 * 在终端显示提示信息，等待用户按 Enter 键。
 */
class WaitForUserConfirmation : public BT::SyncActionNode
{
public:
    WaitForUserConfirmation(const std::string &name, const BT::NodeConfig &config)
        : BT::SyncActionNode(name, config)
    {
    }

    static BT::PortsList providedPorts()
    {
        return {
            BT::InputPort<std::string>("message", "Press Enter to continue...", "提示信息"),
        };
    }

    BT::NodeStatus tick() override
    {
        // 获取提示信息
        std::string message;
        if (!getInput("message", message))
        {
            message = "Press Enter to continue...";
        }

        // 从黑板获取 ROS 节点（用于日志）
        auto node_input = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
        if (node_input)
        {
            RCLCPP_INFO(node_input->get_logger(), "============================================================");
            RCLCPP_INFO(node_input->get_logger(), "⏸  等待用户确认");
            RCLCPP_INFO(node_input->get_logger(), "============================================================");
        }

        // 在终端显示提示信息
        std::cout << "\n" << std::string(60, '=') << std::endl;
        std::cout << "⏸  " << message << std::endl;
        std::cout << std::string(60, '=') << std::endl;
        std::cout << ">>> ";
        std::cout.flush();

        // 等待用户输入（按 Enter 键）
        std::string input;
        std::getline(std::cin, input);

        if (node_input)
        {
            RCLCPP_INFO(node_input->get_logger(), "✓ 用户已确认，继续执行");
        }

        return BT::NodeStatus::SUCCESS;
    }
};

class PaintBTNode : public rclcpp::Node
{
public:
    PaintBTNode()
        : Node("paint_bt_node"), running_(false), loop_mode_(false), stop_requested_(false)
    {
        RCLCPP_INFO(get_logger(), "============================================================");
        RCLCPP_INFO(get_logger(), "AUBO i10 C++ 行为树喷漆节点启动中...");
        RCLCPP_INFO(get_logger(), "============================================================");

        // 声明参数（带默认值）
        declareParameters();

        // 初始化行为树工厂（必须在loadConfig之前）
        registerBehaviors(factory_);
        


        // 加载配置
        loadConfig();

        // 创建服务
        command_service_ = create_service<chery_paint_msg::srv::SendCommand>(
            "~/send_command",
            std::bind(&PaintBTNode::commandCallback, this, std::placeholders::_1, std::placeholders::_2));

        // 创建状态发布器
        status_publisher_ = create_publisher<std_msgs::msg::String>("/paint_status", 10);

        RCLCPP_INFO(get_logger(), "✓ 喷漆节点初始化完成");
        RCLCPP_INFO(get_logger(), "等待命令... (调用 ~/send_command 服务)");
        RCLCPP_INFO(get_logger(), "============================================================");
    }

    /**
     * @brief 初始化 MoveIt2 接口（需要在 executor 中调用）
     */
    void initMoveIt()
    {
        auto shared_this = shared_from_this();
        moveit_interface_ = std::make_shared<MoveItInterface>(shared_this, "manipulator");

        // 注册需要 node 参数的行为（GetPaintTrajectory）
        factory_.registerBuilder<chery_paint::GetPaintTrajectory>(
            "GetPaintTrajectory",
            [shared_this](const std::string &name, const BT::NodeConfig &config) {
                return std::make_unique<chery_paint::GetPaintTrajectory>(name, config, shared_this);
            });

        // 注册 CalculatePaintTrajectory
        factory_.registerBuilder<chery_paint::CalculatePaintTrajectory>(
            "CalculatePaintTrajectory",
            [shared_this](const std::string &name, const BT::NodeConfig &config) {
                return std::make_unique<chery_paint::CalculatePaintTrajectory>(name, config, shared_this);
            });

        // 注册 ToggleTrajectoryRecording
        factory_.registerBuilder<chery_paint::ToggleTrajectoryRecording>(
            "ToggleTrajectoryRecording",
            [shared_this](const std::string &name, const BT::NodeConfig &config) {
                return std::make_unique<chery_paint::ToggleTrajectoryRecording>(name, config, shared_this);
            });

        // 注册 ReadPaintTrajectoryFromFile
        factory_.registerBuilder<ReadPaintTrajectoryFromFile>(
            "ReadPaintTrajectoryFromFile",
            [shared_this](const std::string &name, const BT::NodeConfig &config) {
                return std::make_unique<ReadPaintTrajectoryFromFile>(name, config, shared_this);
            });

        // 设置黑板变量
        blackboard_ = BT::Blackboard::create();
        blackboard_->set("moveit_interface", moveit_interface_);
        blackboard_->set("node", shared_this);
        
        // 从配置读取末端执行器坐标系
        std::string end_effector_frame = get_parameter("moveit.end_effector_frame").as_string();
        blackboard_->set("end_effector_frame", end_effector_frame);
        RCLCPP_INFO(get_logger(), "笛卡尔运动末端坐标系: %s", end_effector_frame.c_str());

        RCLCPP_INFO(get_logger(), "✓ MoveIt2 接口初始化完成");

        // 现在所有行为都已注册，可以注册 XML 文件了
        registerBehaviorTreeXMLs();

        // 导出TreeNodesModel供Groot2使用
        exportTreeNodesModel();

        // 启动行为树tick定时器（20Hz）
        tick_timer_ = create_wall_timer(
            std::chrono::milliseconds(50), // 50ms = 20Hz
            std::bind(&PaintBTNode::tickBehaviorTree, this));
    }

    /**
     * @brief 行为树tick回调（定时器版本，解决死锁问题）
     */
    void tickBehaviorTree()
    {
        std::lock_guard<std::mutex> lock(tree_mutex_);

        if (tree_ && running_)
        {
            // 检查停止请求
            if (stop_requested_)
            {
                RCLCPP_WARN(get_logger(), "⏹ 收到停止请求，中止当前任务");
                tree_->haltTree();
                tree_.reset();
                publisher_groot2_.reset();
                running_ = false;
                stop_requested_ = false;
                loop_mode_ = false;
                publishStatus("stopped");
                return;
            }

            // Tick 行为树
            BT::NodeStatus status = tree_->tickOnce();

            if (status == BT::NodeStatus::SUCCESS)
            {
                RCLCPP_INFO(get_logger(), "✓ 任务执行成功");

                if (loop_mode_)
                {
                    RCLCPP_INFO(get_logger(), "🔄 循环模式 - 重新执行任务...");
                    
                    // 先释放旧的publisher和树
                    publisher_groot2_.reset();
                    tree_.reset();
                    
                    // 重新创建树
                    tree_ = std::make_unique<BT::Tree>(factory_.createTree(current_tree_name_, blackboard_));

                    // 重新附加Groot2 publisher
                    if (groot_monitoring_)
                    {
                        publisher_groot2_ = std::make_unique<BT::Groot2Publisher>(*tree_, groot_port_);
                    }
                }
                else
                {
                    tree_.reset();
                    publisher_groot2_.reset();
                    running_ = false;
                    publishStatus("completed");
                }
            }
            else if (status == BT::NodeStatus::FAILURE)
            {
                RCLCPP_ERROR(get_logger(), "✗ 任务执行失败");
                tree_.reset();
                publisher_groot2_.reset();
                running_ = false;
                loop_mode_ = false;
                publishStatus("failed");
            }
        }
    }

private:
    void declareParameters()
    {
        // ========== MoveIt2 配置 ==========
        declare_parameter("moveit.group_name", "manipulator");
        declare_parameter("moveit.base_link_frame", "base_link");
        declare_parameter("moveit.end_effector_frame", "wrist3_Link");
        declare_parameter("moveit.joint_names", std::vector<std::string>{
                                                    "shoulder_joint", "upperArm_joint", "foreArm_joint",
                                                    "wrist1_joint", "wrist2_joint", "wrist3_joint"});
        declare_parameter("moveit.planner_id", "RRTConnectkConfigDefault");
        declare_parameter("moveit.max_velocity", 1.0);
        declare_parameter("moveit.max_acceleration", 1.0);

        // ========== 预定义关节位姿 ==========
        // 单位：度（系统会自动转换为弧度）
        declare_parameter("joint_positions.pre_paint", std::vector<double>{0.0, 42.0, 120.0, 12.0, 92.0, 0.0});
        declare_parameter("joint_positions.home", std::vector<double>{0.0, 30.0, 130.0, 15.0, 90.0, 0.0});
        declare_parameter("joint_positions.obstacle_scan", std::vector<double>{-45.0, 32.0, 66.0, -28.0, 66.0, 38.0});
        declare_parameter("joint_positions.point_cloud_capture_left", std::vector<double>{-33.63, 14.22, 89.52, -14.46, 92.27, 11.97});
        declare_parameter("joint_positions.point_cloud_capture_right", std::vector<double>{-74.24, 1.16, 68.63, -19.14, 87.20, -28.16});

        // ========== 轨迹文件路径 ==========
        declare_parameter("trajectory_file_path",
                          "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv");

        // ========== NICP 点云配准配置 ==========
        declare_parameter("nicp.template_cloud", "/home/xuhongwei/AUBO_i10/src/NICP/data/glass_1.csv");
        declare_parameter("nicp.template_trajectory", "/home/xuhongwei/AUBO_i10/src/NICP/data/trajectory_rad.csv");
        declare_parameter("nicp.max_iterations", 100);
        declare_parameter("nicp.normal_weight", 0.5);

        // ========== 行为树配置 ==========
        // 空字符串表示使用安装目录
        declare_parameter("bt_xml_dir", "");

        // ========== Groot2监控配置 ==========
        declare_parameter("groot_monitoring", false);
        declare_parameter("groot_port", 1667);
        
        // ========== 轨迹执行配置 ==========
        declare_parameter("trajectory_execute_behavior.trajectory_pull_up", 0.0);  // Z轴抬高（米）
        declare_parameter("trajectory_execute_behavior.trajectory_y_offset", 0.0);  // Y轴偏移（米，正值向机械臂方向移动）
        declare_parameter("trajectory_execute_behavior.max_reach_distance", 1.0);   // 最大可达水平距离（米）
    }

    void loadConfig()
    {
        trajectory_file_path_ = get_parameter("trajectory_file_path").as_string();
        bt_xml_dir_ = get_parameter("bt_xml_dir").as_string();
        groot_monitoring_ = get_parameter("groot_monitoring").as_bool();
        groot_port_ = get_parameter("groot_port").as_int();

        // 如果未配置XML目录，使用安装目录下的defaults
        if (bt_xml_dir_.empty())
        {
            std::string install_prefix = ament_index_cpp::get_package_share_directory("chery_paint_ros2");
            bt_xml_dir_ = install_prefix + "/tasks";
        }

        RCLCPP_INFO(get_logger(), "配置参数:");
        RCLCPP_INFO(get_logger(), "  轨迹文件: %s", trajectory_file_path_.c_str());
        RCLCPP_INFO(get_logger(), "  行为树任务目录: %s", bt_xml_dir_.c_str());
        RCLCPP_INFO(get_logger(), "  Groot2监控: %s (端口:%d)",
                    groot_monitoring_ ? "已启用" : "未启用", groot_port_);
    }

    void registerBehaviorTreeXMLs()
    {
        // 定义行为树文件
        std::vector<std::pair<std::string, std::string>> behavior_trees = {
            {"Paint", "paint.xml"},
            {"PaintWithRecording", "paint_with_recording.xml"},
            {"Reset", "reset.xml"},
            {"Test", "test.xml"},
            {"PaintTest", "paint_test.xml"},
            {"PointCloudCapture", "point_cloud_capture.xml"}};

        for (const auto &[tree_id, filename] : behavior_trees)
        {
            std::string file_path = bt_xml_dir_ + "/" + filename;

            // 读取XML文件
            std::ifstream xml_file(file_path);
            if (!xml_file.is_open())
            {
                RCLCPP_ERROR(get_logger(), "✗ 无法打开行为树文件: %s", file_path.c_str());
                continue;
            }

            std::stringstream buffer;
            buffer << xml_file.rdbuf();
            std::string xml_content = buffer.str();
            xml_file.close();

            // 替换变量占位符
            size_t pos = xml_content.find("@{trajectory_file_path}");
            if (pos != std::string::npos)
            {
                xml_content.replace(pos, std::string("@{trajectory_file_path}").length(), trajectory_file_path_);
            }

            // 注册行为树
            try
            {
                factory_.registerBehaviorTreeFromText(xml_content);
                RCLCPP_INFO(get_logger(), "✓ 已加载行为树: %s (%s)", tree_id.c_str(), file_path.c_str());
            }
            catch (const std::exception &e)
            {
                RCLCPP_ERROR(get_logger(), "✗ 注册行为树失败 %s: %s", tree_id.c_str(), e.what());
            }
        }

        RCLCPP_INFO(get_logger(), "✓ 行为树XML注册完成");
    }

    void exportTreeNodesModel()
    {

        // 导出TreeNodesModel XML供Groot2使用
        std::string xml_models = BT::writeTreeNodesModelXML(factory_);

        // 保存到文件
        std::string models_file = bt_xml_dir_ + "/tree_nodes_model.xml";
        std::ofstream file(models_file);
        if (file.is_open())
        {
            file << xml_models;
            file.close();
            RCLCPP_INFO(get_logger(), "✓ TreeNodesModel已导出: %s", models_file.c_str());
            RCLCPP_INFO(get_logger(), "  可在Groot2中导入此文件以获取节点模型");
        }
        else
        {
            RCLCPP_WARN(get_logger(), "✗ 无法保存TreeNodesModel到文件");
        }
    }

    void commandCallback(
        const std::shared_ptr<chery_paint_msg::srv::SendCommand::Request> request,
        std::shared_ptr<chery_paint_msg::srv::SendCommand::Response> response)
    {
        std::string cmd = request->command;
        RCLCPP_INFO(get_logger(), "收到命令: '%s'", cmd.c_str());

        std::lock_guard<std::mutex> lock(tree_mutex_);

        if (cmd == "stop")
        {
            if (running_)
            {
                stop_requested_ = true;
                response->success = true;
                response->message = "停止请求已发送";
            }
            else
            {
                response->success = false;
                response->message = "当前没有运行中的任务";
            }
            return;
        }

        if (running_)
        {
            response->success = false;
            response->message = "当前有任务正在运行，请先停止";
            return;
        }

        // 创建任务
        std::string tree_name;
        
        if (cmd == "paint")
        {
            tree_name = "Paint";
            loop_mode_ = false;
        }
        else if (cmd == "paint_with_recording")
        {
            tree_name = "PaintWithRecording";
            loop_mode_ = false;
        }
        else if (cmd == "paint_loop")
        {
            tree_name = "Paint";
            loop_mode_ = true;
        }
        else if (cmd == "reset")
        {
            tree_name = "Reset";
            loop_mode_ = false;
        }
        else if (cmd == "test")
        {
            tree_name = "Test";
            loop_mode_ = false;
        }
        else if (cmd == "paint_test")
        {
            tree_name = "PaintTest";
            loop_mode_ = false;
        }
        else if (cmd == "capture_point_cloud" || cmd.find("capture_point_cloud") == 0)
        {
            tree_name = "PointCloudCapture";
            loop_mode_ = false;
            
            // 解析参数: -l (loop)
            if (cmd.find("-l") != std::string::npos)
            {
                loop_mode_ = true;
                RCLCPP_INFO(get_logger(), "点云采集任务 - 循环模式");
            }
        }
        else
        {
            response->success = false;
            response->message = "不支持的命令: " + cmd + 
                "\n支持的命令: paint, paint_with_recording, paint_loop, reset, test, paint_test, " +
                "capture_point_cloud, capture_point_cloud -l, stop";
            RCLCPP_ERROR(get_logger(), "不支持的命令: '%s'", cmd.c_str());
            return;
        }

        // 创建行为树
        try
        {
            tree_ = std::make_unique<BT::Tree>(factory_.createTree(tree_name, blackboard_));
            current_tree_name_ = tree_name;

            // 如果启用Groot2监控，创建publisher
            if (groot_monitoring_)
            {
                try
                {
                    publisher_groot2_ = std::make_unique<BT::Groot2Publisher>(*tree_, groot_port_);
                    RCLCPP_INFO(get_logger(), "✓ Groot2监控已启动，端口: %d", groot_port_);
                    RCLCPP_INFO(get_logger(), "  请在Groot2中连接到 localhost:%d", groot_port_);
                }
                catch (const std::exception &e)
                {
                    RCLCPP_WARN(get_logger(), "✗ Groot2启动失败: %s", e.what());
                    RCLCPP_WARN(get_logger(), "  请确保安装了Groot2 PRO版本且端口未被占用");
                }
            }

            running_ = true;
            stop_requested_ = false;

            response->success = true;
            response->message = "任务 '" + cmd + "' 已启动";
            RCLCPP_INFO(get_logger(), "✓ 任务 '%s' 已启动", cmd.c_str());
            publishStatus("running:" + cmd);
        }
        catch (const std::exception &e)
        {
            response->success = false;
            response->message = "创建任务失败: " + std::string(e.what());
            RCLCPP_ERROR(get_logger(), "创建任务失败: %s", e.what());
        }
    }

    void publishStatus(const std::string &status)
    {
        auto msg = std_msgs::msg::String();
        msg.data = status;
        status_publisher_->publish(msg);
    }

    // ROS2 组件
    rclcpp::Service<chery_paint_msg::srv::SendCommand>::SharedPtr command_service_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
    rclcpp::TimerBase::SharedPtr tick_timer_; // 行为树tick定时器

    // MoveIt2 接口
    MoveItInterface::Ptr moveit_interface_;

    // 行为树
    BT::BehaviorTreeFactory factory_;
    BT::Blackboard::Ptr blackboard_;
    std::unique_ptr<BT::Tree> tree_;
    std::string current_tree_name_;
    std::mutex tree_mutex_;

    // 状态
    std::atomic<bool> running_;
    std::atomic<bool> loop_mode_;
    std::atomic<bool> stop_requested_;

    // 配置
    std::string trajectory_file_path_;
    std::string bt_xml_dir_;
    bool groot_monitoring_;
    int groot_port_;

    // Groot2 监控
    std::unique_ptr<BT::Groot2Publisher> publisher_groot2_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<PaintBTNode>();

    // 创建 executor 并添加节点（参考 trajectory_following.cpp）
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    
    // 在创建 MoveGroupInterface 之前就启动 spin 线程
    // 这样 MoveGroupInterface 的私有节点可以立即开始接收消息
    std::thread spin_thread([&executor]() {
        executor.spin();
    });

    // 等待一下让 executor 开始运行
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 初始化 MoveIt2（这会创建 MoveGroupInterface 和定时器）
    node->initMoveIt();

    // 等待 shutdown
    spin_thread.join();

    rclcpp::shutdown();
    return 0;
}
