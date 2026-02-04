/**
 * @file register_behaviors.cpp
 * @brief 行为注册函数实现
 * 
 * 注册所有自定义行为节点到 BehaviorTree.CPP 工厂
 */

#include "chery_paint_ros2/behaviors.hpp"
#include <behaviortree_cpp/decorators/retry_node.h>

void registerBehaviors(BT::BehaviorTreeFactory &factory)
{
    factory.registerNodeType<MoveToNamedPose>("MoveToNamedPose");
    factory.registerNodeType<ExecutePaintTrajectory>("ExecutePaintTrajectory");
    factory.registerNodeType<DelayAction>("WaitSeconds");
    factory.registerNodeType<CapturePointCloud>("CapturePointCloud");
    factory.registerNodeType<CaptureColorImage>("CaptureColorImage");
    factory.registerNodeType<SavePointCloud>("SavePointCloud");
    
    // 注册内置的 Retry 装饰节点
    factory.registerNodeType<BT::RetryNode>("Retry");
    
    // 注意：内置Delay是装饰器节点需要子节点，我们的WaitSeconds是Action节点
    
    // GetPaintTrajectory 需要 node 参数，通过 registerBuilder 注册
    // 在 paint_bt_node.cpp 中通过 lambda 函数注册
}

/**
 * @brief 注册需要 ROS 节点的行为
 * @param factory BehaviorTree 工厂
 * @param node ROS 节点指针
 */
void registerBehaviorsWithNode(BT::BehaviorTreeFactory &factory, rclcpp::Node::SharedPtr node)
{
    // 注册基础行为
    registerBehaviors(factory);
    
    // 注册 GetPaintTrajectory（需要 node 参数）
    factory.registerBuilder<chery_paint::GetPaintTrajectory>(
        "GetPaintTrajectory",
        [node](const std::string &name, const BT::NodeConfig &config) {
            return std::make_unique<chery_paint::GetPaintTrajectory>(name, config, node);
        });
    
    // 注册 CalculatePaintTrajectory（需要 node 参数，调用NICP可执行文件）
    factory.registerBuilder<chery_paint::CalculatePaintTrajectory>(
        "CalculatePaintTrajectory",
        [node](const std::string &name, const BT::NodeConfig &config) {
            return std::make_unique<chery_paint::CalculatePaintTrajectory>(name, config, node);
        });
    
    // 注册 ToggleTrajectoryRecording（需要 node 参数）
    factory.registerBuilder<chery_paint::ToggleTrajectoryRecording>(
        "ToggleTrajectoryRecording",
        [node](const std::string &name, const BT::NodeConfig &config) {
            return std::make_unique<chery_paint::ToggleTrajectoryRecording>(name, config, node);
        });
    
    // 注册 TogglePointCloudTrajectoryPublisher（需要 node 参数）
    factory.registerBuilder<chery_paint::ToggleVisualizationPublishing>(
        "TogglePointCloudTrajectoryPublisher",
        [node](const std::string &name, const BT::NodeConfig &config) {
            return std::make_unique<chery_paint::ToggleVisualizationPublishing>(name, config, node);
        });
    
    // 注册 ReadPaintTrajectoryFromFile（需要 node 参数）
    factory.registerBuilder<ReadPaintTrajectoryFromFile>(
        "ReadPaintTrajectoryFromFile",
        [node](const std::string &name, const BT::NodeConfig &config) {
            return std::make_unique<ReadPaintTrajectoryFromFile>(name, config, node);
        });
}
