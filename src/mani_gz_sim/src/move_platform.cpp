#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

using namespace std::chrono_literals;

class MoveJoint : public rclcpp::Node
{
public:
    MoveJoint() = delete;
    MoveJoint(const int& x, const int &y)
    : Node("move_platform"), command_sent_(false)
    {
        publisher_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>("/joint_trajectory_controller/joint_trajectory", 10);
        timer_ = this->create_wall_timer(500ms, [this, x, y]() {
            this->send_command(x, y);
        });

        RCLCPP_INFO(
            this->get_logger(),
            "Waiting for the joint trajectory controller...");
    }

private:
    void send_command(const int &x, const int &y)
    {
        // Wait until the controller subscribes to the topic.
        if (publisher_->get_subscription_count() == 0) {
            RCLCPP_INFO_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "Waiting for the controller subscription...");
            return;
        }

        if (command_sent_) 
            return;

        trajectory_msgs::msg::JointTrajectory trajectory;

        // Joint positions must follow the same order as joint_names.
        trajectory.joint_names = {"platform_joint", "arm_joint_1", "arm_joint_2", "arm_joint_3"};

        trajectory_msgs::msg::JointTrajectoryPoint point;

        // Target positions in radians:
        auto zmienna = atan2(y, x);
        point.positions = {zmienna, 0.0, 1.5708, 1.5708};

        // Request the target position in 3 seconds.
        point.time_from_start.sec = 3;
        point.time_from_start.nanosec = 0;

        trajectory.points.push_back(point);

        publisher_->publish(trajectory);

        RCLCPP_INFO(
            this->get_logger(),
            "Published trajectory: joint_1 = 90 degrees, joint_2 = 0 degrees.");

        command_sent_ = true;
        timer_->cancel();
    }

    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;

    bool command_sent_;
};

int main(int argc, char * argv[])
{

    if (argc != 3)
    {
        std::cerr << "There is not enough arguments\n Exampl command: ros2 run mani_gz_sim move_platform 2.0 3.0\n";
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::init(argc, argv);

    auto node = std::make_shared<MoveJoint>(std::stoi(argv[1]), std::stoi(argv[2]));

    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}