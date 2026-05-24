#include<rclcpp/rclcpp.hpp>
#include<geometry_msgs/msg/pose.hpp>
#include<trajectory_msgs/msg/joint_trajectory.hpp>
#include<trajectory_msgs/msg/joint_trajectory_point.hpp>

#include<memory>
#include<algorithm>

class VRPuppet: public rclcpp::Node
{
    private:

        rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr ur_brain;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr vr_hand;
        

        void hand_callback_(const geometry_msgs::msg::Pose::SharedPtr msg) const
        {
            double hand_z = msg->position.z;

            hand_z = std::max(0.5, std::min(1.5, hand_z) );

            double shoulder_angle = -2.0 + (hand_z - 0.5);

            auto traj_msg = trajectory_msgs::msg::JointTrajectory();
            traj_msg.joint_names = {
                "shoulder_pan_joint",
                "shoulder_lift_joint",
                "elbow_joint",
                "wrist_1_joint",
                "wrist_2_joint",
                "wrist_3_joint"
            };

            auto point = trajectory_msgs::msg::JointTrajectoryPoint();
            point.positions = {0.0, shoulder_angle, 1.5, 0.0, 0.0, 0.0};
            
            point.time_from_start.sec = 0;
            point.time_from_start.nanosec = 500000000;

            traj_msg.points.push_back(point);

            ur_brain->publish(traj_msg);
        }


    public:
        VRPuppet() : Node("vr_puppet")
        {
            ur_brain = this->create_publisher<trajectory_msgs::msg::JointTrajectory>
            (
                "/joint_trajectory_controller/joint_trajectory",
                10
            );

            vr_hand = this->create_subscription<geometry_msgs::msg::Pose>
            (
                "/vr_hand_pose",
                10,
                std::bind(&VRPuppet::hand_callback_, this, std::placeholders::_1)
            );

            RCLCPP_INFO
            (
                this->get_logger(),
                "c++ puppet master node started. Waiting for VR Hand (see cr_puppet.cpp file)"
            );

        }
    };

    int main(int argc, char * argv[])
    {
        rclcpp::init(argc, argv);
        rclcpp::spin(std::make_shared<VRPuppet>());
        rclcpp::shutdown();
        return 0;
    }
