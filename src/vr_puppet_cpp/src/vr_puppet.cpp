#include <memory>
#include <string>
#include <algorithm>
#include <chrono>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "std_msgs/msg/bool.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "sensor_msgs/msg/joint_state.hpp"   

class VRServoBridge : public rclcpp::Node
{
public:
    VRServoBridge() : Node("vr_servo_bridge"),
                      clutch_active_(false),
                      calibrated_(false),
                      gripper_closed_(false), 
                      prev_gripper_btn_(false),
                      haptic_sent_(true),
                      last_msg_time_(this->now())
    {
        twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
            "/servo_node/delta_twist_cmds", 10);

        gripper_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
            "/gripper_controller/joint_trajectory", 10);

        haptic_pub_ = this->create_publisher<std_msgs::msg::Bool>("/vr_haptic", 10); 


        pose_sub_ = this->create_subscription<geometry_msgs::msg::Pose>(
            "/vr_hand_pose", 1, std::bind(&VRServoBridge::hand_callback, this, std::placeholders::_1));
            
        clutch_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/vr_clutch", 1, std::bind(&VRServoBridge::clutch_callback, this, std::placeholders::_1));

        gripper_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/vr_gripper", 1, std::bind(&VRServoBridge::gripper_callback, this, std::placeholders::_1));

        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10, std::bind(&VRServoBridge::joint_state_callback, this, std::placeholders::_1));

        watchdog_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(500), std::bind(&VRServoBridge::watchdog_callback, this));

        RCLCPP_INFO(this->get_logger(), "VR Servo Bridge Online. JOYSTICK MODE Active.");
    }

private:
    void watchdog_callback()
    {
        double silent_for = (this->now() - last_msg_time_).seconds();
        if (silent_for > 1.0) {
            clutch_active_ = false;
            calibrated_    = false;
            auto twist_msg = geometry_msgs::msg::TwistStamped();
            twist_msg.header.stamp = this->now();
            twist_msg.header.frame_id = "base_link";
            twist_pub_->publish(twist_msg);
        }
    }

    void clutch_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        last_msg_time_ = this->now();
        clutch_active_ = msg->data;
    }

    void gripper_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        last_msg_time_ = this->now();
        bool current_btn = msg->data;
        
        bool rising_edge = current_btn && !prev_gripper_btn_;
        prev_gripper_btn_ = current_btn;

        if (!rising_edge) return;

        gripper_closed_ = !gripper_closed_;

        if (gripper_closed_) {
            send_gripper_position(0.8, 0.5); // Close (0.8 rad) in 0.5 seconds
            RCLCPP_INFO(this->get_logger(), "Gripper Closing...");
        } else {
            send_gripper_position(0.0, 0.5); // Open (0.0 rad) in 0.5 seconds
            RCLCPP_INFO(this->get_logger(), "Gripper Opening...");
        }
    }

    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        if (!gripper_closed_ || haptic_sent_) return;

        for(size_t i=0; i < msg->name.size(); i++){
            if(msg->name[i] == "robotiq_85_left_knuckle_joint"){
                if(msg->position[i] >= 0.78){
                    auto haptic_msg = std_msgs::msg::Bool();
                    haptic_msg.data = true;
                    haptic_pub_->publish(haptic_msg);
                    
                    haptic_sent_ = true; 
                    RCLCPP_INFO(this->get_logger(), "Fully Closed! Haptic Sent.");
                }
                break;
            }
        }
    }

    void hand_callback(const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        last_msg_time_ = this->now();
        auto twist_msg = geometry_msgs::msg::TwistStamped();
        twist_msg.header.stamp    = this->now();
        twist_msg.header.frame_id = "base_link";

        if (!clutch_active_)
        {
            // Stop moving immediately when middle button is released
            twist_msg.twist.linear.x = 0.0;
            twist_msg.twist.linear.y = 0.0;
            twist_msg.twist.linear.z = 0.0;
            twist_pub_->publish(twist_msg);
            calibrated_ = false;
            return;
        }

        if (!calibrated_)
        {
            // The exact moment you press the middle button, that spot in the air becomes the "Zero Point" of your joystick.
            initial_hand_x_ = msg->position.x;
            initial_hand_y_ = msg->position.y;
            initial_hand_z_ = msg->position.z;
            calibrated_     = true;
            RCLCPP_INFO(this->get_logger(), "Joystick Zero Point Set!");
            return;
        }

        // Calculate how far your hand has pushed AWAY from the Zero Point
        double dx = msg->position.x - initial_hand_x_;
        double dy = msg->position.y - initial_hand_y_;
        double dz = msg->position.z - initial_hand_z_;

        // Distance pushed = Speed. We do NOT subtract the robot's current position anymore.
        double joystick_sensitivity = 1.5; // Increase this if you want it to drive faster
        
        double raw_vel_x = dx * joystick_sensitivity;
        double raw_vel_y = dy * joystick_sensitivity;
        double raw_vel_z = dz * joystick_sensitivity;

        // Add a tiny "deadzone" so the robot doesn't drift if your hand shakes slightly
        if (std::abs(raw_vel_x) < 0.05) raw_vel_x = 0.0;
        if (std::abs(raw_vel_y) < 0.05) raw_vel_y = 0.0;
        if (std::abs(raw_vel_z) < 0.05) raw_vel_z = 0.0;

        
        twist_msg.twist.linear.x = -raw_vel_y;  // Swapped Y into X
        twist_msg.twist.linear.y = raw_vel_x;  // Swapped X into Y
        twist_msg.twist.linear.z = raw_vel_z;  // Z (Up/Down) is usually fine

        // Clamp the final speed to a safe maximum of 0.5 m/s
        twist_msg.twist.linear.x = std::clamp(twist_msg.twist.linear.x, -0.5, 0.5);
        twist_msg.twist.linear.y = std::clamp(twist_msg.twist.linear.y, -0.5, 0.5);
        twist_msg.twist.linear.z = std::clamp(twist_msg.twist.linear.z, -0.5, 0.5);

        twist_pub_->publish(twist_msg);
    }

    void send_gripper_position(double position, double duration_sec)
    {
        auto traj = trajectory_msgs::msg::JointTrajectory();
        traj.header.stamp = this->now();
        traj.joint_names.push_back("robotiq_85_left_knuckle_joint");

        auto point = trajectory_msgs::msg::JointTrajectoryPoint();
        point.positions.push_back(position);
        point.velocities.push_back(0.0);

        point.time_from_start.sec     = static_cast<int>(duration_sec);
        point.time_from_start.nanosec = static_cast<int>((duration_sec - static_cast<int>(duration_sec)) * 1e9);

        traj.points.push_back(point);
        gripper_pub_->publish(traj); 
    }

    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr gripper_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr haptic_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr pose_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr clutch_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr gripper_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;

    bool   clutch_active_;
    bool   calibrated_;
    bool   gripper_closed_;
    bool   prev_gripper_btn_;
    bool   haptic_sent_;

    double initial_hand_x_;
    double initial_hand_y_;
    double initial_hand_z_;
    
    rclcpp::Time last_msg_time_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<VRServoBridge>());
    rclcpp::shutdown();
    return 0;
}


