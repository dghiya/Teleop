#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

class PingPongNode : public rclcpp::Node
{
public:
    PingPongNode() : Node("ping_pong_node")
    {
        // Publisher for the return journey
        publisher_ = this->create_publisher<std_msgs::msg::Float64>("/vr_pong", 10);
        
        // Subscriber that instantly echoes the message back
        subscriber_ = this->create_subscription<std_msgs::msg::Float64>(
            "/vr_ping", 10,
            [this](const std_msgs::msg::Float64::SharedPtr msg) {
                publisher_->publish(*msg); 
            });
    }
private:
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr publisher_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr subscriber_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PingPongNode>());
    rclcpp::shutdown();
    return 0;
}