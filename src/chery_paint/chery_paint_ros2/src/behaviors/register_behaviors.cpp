/**
 * @file register_behaviors.cpp
 * @brief 行为注册函数实现
 */

#include "chery_paint_ros2/behaviors.hpp"

void registerBehaviors(BT::BehaviorTreeFactory &factory)
{
    factory.registerNodeType<MoveToNamedPose>("MoveToNamedPose");
    factory.registerNodeType<ExecutePaintTrajectory>("ExecutePaintTrajectory");
    factory.registerNodeType<DelayAction>("WaitSeconds");
    // 注意：内置Delay是装饰器节点需要子节点，我们的WaitSeconds是Action节点
}
