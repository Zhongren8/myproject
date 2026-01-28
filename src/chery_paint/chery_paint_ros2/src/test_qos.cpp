/**
 * @file test_qos.cpp
 * @brief Test different QoS settings to receive joint_states
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <map>

class TestJointStates : public rclcpp::Node
{
public:
    TestJointStates() : Node("test_joint_states")
    {
        RCLCPP_INFO(this->get_logger(), "=== Joint States QoS Test ===");
        RCLCPP_INFO(this->get_logger(), "Testing different QoS configurations...\n");
        
        // Test 1: BEST_EFFORT + VOLATILE (MoveIt2 default)
        setupSubscriber("test1_best_effort_volatile", 
            rclcpp::QoS(10).best_effort().durability_volatile());
        
        // Test 2: RELIABLE + VOLATILE
        setupSubscriber("test2_reliable_volatile",
            rclcpp::QoS(10).reliable().durability_volatile());
        
        // Test 3: BEST_EFFORT + TRANSIENT_LOCAL
        setupSubscriber("test3_best_effort_transient",
            rclcpp::QoS(10).best_effort().transient_local());
        
        // Test 4: RELIABLE + TRANSIENT_LOCAL (joint_state_broadcaster actual QoS)
        setupSubscriber("test4_reliable_transient",
            rclcpp::QoS(10).reliable().transient_local());
        
        // Test 5: System default QoS
        setupSubscriber("test5_system_default",
            rclcpp::SystemDefaultsQoS());
        
        // Test 6: Sensor data QoS
        setupSubscriber("test6_sensor_data",
            rclcpp::SensorDataQoS());
        
        timer_ = this->create_wall_timer(
            std::chrono::seconds(3),
            [this]() { printResults(); }
        );
    }

private:
    void setupSubscriber(const std::string& name, const rclcpp::QoS& qos)
    {
        auto callback = [this, name](const sensor_msgs::msg::JointState::SharedPtr msg) {
            if (received_count_[name] == 0) {
                RCLCPP_INFO(this->get_logger(), "✓ [%s] First message received! Timestamp: %.6f",
                    name.c_str(), msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9);
            }
            received_count_[name]++;
            last_msg_[name] = msg;
        };
        
        auto sub = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", qos, callback);
        
        subscribers_[name] = sub;
        received_count_[name] = 0;
        
        RCLCPP_INFO(this->get_logger(), "[%s] Subscriber created", name.c_str());
    }
    
    void printResults()
    {
        RCLCPP_INFO(this->get_logger(), "\n=== Test Results (after 3 seconds) ===");
        for (const auto& pair : received_count_) {
            if (pair.second > 0) {
                RCLCPP_INFO(this->get_logger(), "✓ [%s]: Received %d messages", 
                    pair.first.c_str(), pair.second);
                
                if (last_msg_.count(pair.first) > 0) {
                    auto msg = last_msg_[pair.first];
                    RCLCPP_INFO(this->get_logger(), "  Joints: %zu, Timestamp: %.6f",
                        msg->name.size(),
                        msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9);
                }
            } else {
                RCLCPP_WARN(this->get_logger(), "✗ [%s]: No messages received", 
                    pair.first.c_str());
            }
        }
        RCLCPP_INFO(this->get_logger(), "=== Test Complete ===\n");
        rclcpp::shutdown();
    }
    
    std::map<std::string, rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr> subscribers_;
    std::map<std::string, int> received_count_;
    std::map<std::string, sensor_msgs::msg::JointState::SharedPtr> last_msg_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TestJointStates>());
    rclcpp::shutdown();
    return 0;
}
