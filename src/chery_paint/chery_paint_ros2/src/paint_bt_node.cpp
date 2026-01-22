/**
 * @file paint_bt_node.cpp
 * @brief 喷漆行为树管理节点 - 基于 BehaviorTree.CPP
 *
 * 功能：
 * 1. 接收命令服务 (~/send_command)
 * 2. 动态加载和执行行为树
 * 3. 支持多种任务：paint, paint_loop, reset, test, stop
 *
 * 服务接口:
 *   ~/send_command (chery_paint_msg/srv/SendCommand)
 *     - command: "paint"      = 执行单次喷漆任务
 *     - command: "paint_loop" = 循环执行喷漆任务
 *     - command: "reset"      = 复位到Home位姿
 *     - command: "test"       = 执行位姿测试任务
 *     - command: "stop"       = 停止当前任务
 */

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/bt_cout_logger.h>

#include "chery_paint_ros2/behaviors.hpp"
#include "chery_paint_ros2/moveit_interface.hpp"
#include "chery_paint_msg/srv/send_command.hpp"

#include <thread>
#include <atomic>
#include <mutex>

namespace chery_paint_ros2
{

    class PaintBTNode : public rclcpp::Node
    {
    public:
        PaintBTNode()
            : Node("paint_bt_node", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)), running_(false), loop_mode_(false), stop_requested_(false), paint_count_(0)
        {
            RCLCPP_INFO(get_logger(), "============================================================");
            RCLCPP_INFO(get_logger(), "AUBO i10 C++ 行为树喷漆节点启动中...");
            RCLCPP_INFO(get_logger(), "============================================================");

            // 声明参数
            declareParameters();

            // 加载配置
            loadConfig();

            // 创建服务
            command_service_ = create_service<chery_paint_msg::srv::SendCommand>(
                "~/send_command",
                std::bind(&PaintBTNode::commandCallback, this, std::placeholders::_1, std::placeholders::_2));

            // 创建状态发布器
            status_publisher_ = create_publisher<std_msgs::msg::String>("/paint_status", 10);

            // 初始化行为树工厂
            registerBehaviors(factory_);

            // 创建行为树XML
            createBehaviorTreeXML();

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

            // 设置黑板变量
            blackboard_ = BT::Blackboard::create();
            blackboard_->set("moveit_interface", moveit_interface_);
            blackboard_->set("node", shared_this);

            RCLCPP_INFO(get_logger(), "✓ MoveIt2 接口初始化完成");
        }

        /**
         * @brief 运行行为树主循环
         */
        void run()
        {
            rclcpp::Rate rate(20); // 20Hz tick 频率

            while (rclcpp::ok())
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
                        running_ = false;
                        stop_requested_ = false;
                        loop_mode_ = false;
                        publishStatus("stopped");
                        continue;
                    }

                    // Tick 行为树
                    BT::NodeStatus status = tree_->tickOnce();

                    if (status == BT::NodeStatus::SUCCESS)
                    {
                        paint_count_++;
                        RCLCPP_INFO(get_logger(), "============================================================");
                        RCLCPP_INFO(get_logger(), "✓ 任务执行成功！累计喷漆次数: %d", paint_count_);
                        RCLCPP_INFO(get_logger(), "============================================================");

                        if (loop_mode_)
                        {
                            // 循环模式：重新创建树
                            RCLCPP_INFO(get_logger(), "🔄 循环模式 - 开始下一次喷漆...");
                            std::this_thread::sleep_for(std::chrono::seconds(1));
                            tree_ = std::make_unique<BT::Tree>(factory_.createTree(current_tree_name_, blackboard_));
                        }
                        else
                        {
                            tree_.reset();
                            running_ = false;
                            publishStatus("completed");
                        }
                    }
                    else if (status == BT::NodeStatus::FAILURE)
                    {
                        RCLCPP_ERROR(get_logger(), "============================================================");
                        RCLCPP_ERROR(get_logger(), "✗ 任务执行失败！");
                        RCLCPP_ERROR(get_logger(), "============================================================");
                        tree_.reset();
                        running_ = false;
                        loop_mode_ = false;
                        publishStatus("failed");
                    }
                }

                rate.sleep();
            }
        }

    private:
        void declareParameters()
        {
            // 轨迹配置
            declare_parameter("trajectory.csv_file",
                              "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians.csv");
            declare_parameter("trajectory.csv_file_mirror",
                              "/home/xuhongwei/AUBO_i10/trajectory/trajectory_radians_mirror.csv");
            declare_parameter("trajectory.cartesian_speed", 0.05);
            declare_parameter("trajectory.use_mirror", false);
            declare_parameter("trajectory.enable_velocity_modulation", true);
            declare_parameter("trajectory.smooth_window", 40);
        }

        void loadConfig()
        {
            csv_file_ = get_parameter("trajectory.csv_file").as_string();
            csv_file_mirror_ = get_parameter("trajectory.csv_file_mirror").as_string();
            cartesian_speed_ = get_parameter("trajectory.cartesian_speed").as_double();
            use_mirror_ = get_parameter("trajectory.use_mirror").as_bool();
            enable_velocity_modulation_ = get_parameter("trajectory.enable_velocity_modulation").as_bool();
            smooth_window_ = get_parameter("trajectory.smooth_window").as_int();

            RCLCPP_INFO(get_logger(), "配置参数:");
            RCLCPP_INFO(get_logger(), "  轨迹文件: %s", csv_file_.c_str());
            RCLCPP_INFO(get_logger(), "  镜像轨迹: %s", csv_file_mirror_.c_str());
            RCLCPP_INFO(get_logger(), "  笛卡尔速度: %.3f m/s", cartesian_speed_);
            RCLCPP_INFO(get_logger(), "  使用镜像: %s", use_mirror_ ? "是" : "否");
            RCLCPP_INFO(get_logger(), "  速度调制: %s", enable_velocity_modulation_ ? "启用" : "禁用");
            RCLCPP_INFO(get_logger(), "  平滑窗口: %d", smooth_window_);
        }

        void createBehaviorTreeXML()
        {
            // 确定使用的轨迹文件
            std::string trajectory_file = use_mirror_ ? csv_file_mirror_ : csv_file_;

            // 喷漆任务树
            std::string paint_tree_xml = R"(
        <root BTCPP_format="4">
            <BehaviorTree ID="PaintTask">
                <Sequence>
                    <MoveToNamedPose pose_name="pre_paint" velocity_scale="0.1" acceleration_scale="0.1"/>
                    <Delay delay_seconds="1.0"/>
                    <ExecutePaintTrajectory 
                        csv_file=")" + trajectory_file +
                                         R"(" 
                        cartesian_speed=")" +
                                         std::to_string(cartesian_speed_) + R"("
                        enable_velocity_modulation=")" +
                                         (enable_velocity_modulation_ ? "true" : "false") + R"("
                        smooth_window=")" +
                                         std::to_string(smooth_window_) + R"("/>
                    <Delay delay_seconds="1.0"/>
                    <MoveToNamedPose pose_name="home" velocity_scale="0.1" acceleration_scale="0.1"/>
                </Sequence>
            </BehaviorTree>
        </root>
        )";

            // 复位任务树
            std::string reset_tree_xml = R"(
        <root BTCPP_format="4">
            <BehaviorTree ID="ResetTask">
                <Sequence>
                    <MoveToNamedPose pose_name="home" velocity_scale="0.1" acceleration_scale="0.1"/>
                </Sequence>
            </BehaviorTree>
        </root>
        )";

            // 测试任务树
            std::string test_tree_xml = R"(
        <root BTCPP_format="4">
            <BehaviorTree ID="TestTask">
                <Sequence>
                    <MoveToNamedPose pose_name="home" velocity_scale="0.1" acceleration_scale="0.1"/>
                    <Delay delay_seconds="2.0"/>
                    <MoveToNamedPose pose_name="pre_paint" velocity_scale="0.1" acceleration_scale="0.1"/>
                    <Delay delay_seconds="2.0"/>
                    <MoveToNamedPose pose_name="home" velocity_scale="0.1" acceleration_scale="0.1"/>
                </Sequence>
            </BehaviorTree>
        </root>
        )";

            // 注册行为树
            factory_.registerBehaviorTreeFromText(paint_tree_xml);
            factory_.registerBehaviorTreeFromText(reset_tree_xml);
            factory_.registerBehaviorTreeFromText(test_tree_xml);

            RCLCPP_INFO(get_logger(), "✓ 行为树XML注册完成");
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
                tree_name = "PaintTask";
                loop_mode_ = false;
            }
            else if (cmd == "paint_loop")
            {
                tree_name = "PaintTask";
                loop_mode_ = true;
            }
            else if (cmd == "reset")
            {
                tree_name = "ResetTask";
                loop_mode_ = false;
            }
            else if (cmd == "test")
            {
                tree_name = "TestTask";
                loop_mode_ = false;
            }
            else
            {
                response->success = false;
                response->message = "不支持的命令: " + cmd;
                RCLCPP_ERROR(get_logger(), "不支持的命令: '%s'", cmd.c_str());
                return;
            }

            // 创建行为树
            try
            {
                tree_ = std::make_unique<BT::Tree>(factory_.createTree(tree_name, blackboard_));
                current_tree_name_ = tree_name;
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
        int paint_count_;

        // 配置
        std::string csv_file_;
        std::string csv_file_mirror_;
        double cartesian_speed_;
        bool use_mirror_;
        bool enable_velocity_modulation_;
        int smooth_window_;
    };

} // namespace chery_paint_ros2

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<chery_paint_ros2::PaintBTNode>();

    // 创建多线程executor
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);

    // 在单独的线程中spin
    std::thread spin_thread([&executor]()
                            { executor.spin(); });

    // 等待一下让节点完成初始化
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 初始化MoveIt2
    node->initMoveIt();

    // 运行行为树主循环
    node->run();

    executor.cancel();
    if (spin_thread.joinable())
    {
        spin_thread.join();
    }

    rclcpp::shutdown();
    return 0;
}
