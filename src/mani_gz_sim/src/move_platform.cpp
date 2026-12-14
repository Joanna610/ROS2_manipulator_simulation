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
    MoveJoint(const float& x, const float &y, const float &z)
    : Node("move_platform"), command_sent_(false)
    {
        publisher_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>("/joint_trajectory_controller/joint_trajectory", 10);
        timer_ = this->create_wall_timer(500ms, [this, x, y, z]() {
            this->send_command(x, y, z);
        });

        RCLCPP_INFO(
            this->get_logger(),
            "Waiting for the joint trajectory controller...");
    }

private:
    float base_station = 0.3;

    float d1 = 0.9;
    float d2 = 1.5;
    float d3 = 0.55;

    float phi = M_PI;


    void send_command(const float &x, const float &y, const float& z)
    {
        RCLCPP_INFO(this->get_logger(),
            "x = %f, y = %f, z = %f\n",
            x, y, z);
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

        trajectory.joint_names = {"platform_joint", "arm_joint_1", "arm_joint_2", "arm_joint_3"};

        trajectory_msgs::msg::JointTrajectoryPoint point;

        auto platform_angle = atan2(y, x);

        auto r = sqrt(x*x+y*y);

        auto rw = r - d3*cos(phi);
        auto zw = z - base_station - d3*sin(phi);

        // twierdzenie cosinusow
        auto D = (rw*rw + zw*zw - d1*d1 - d2*d2)/(2*d1*d2);

        //  If $\vert{}D\vert{} > 1$, the target is out of reach.
        if (D < -1.0 || D > 1.0) {
            RCLCPP_ERROR(this->get_logger(), "Target is unreachable!");
            return;
        }

        // auto arm_joint_2 = acos(D);

        auto arm_joint_2 = atan2(sqrt(1.0 - D*D), D);

        auto arm_joint_1 = atan2(zw, rw) - atan2(d2*sin(arm_joint_2), d1 + d2*cos(arm_joint_2));

        auto arm_joint_3 = phi - arm_joint_1 - arm_joint_2;

        point.positions = {platform_angle, arm_joint_1, arm_joint_2, arm_joint_3};

        RCLCPP_INFO(this->get_logger(),
            "platform_angle = %fl, arm_joint_1 = %fl, arm_joint_2 = %fl, arm_joint_3 = %fl\n",
            platform_angle*180/M_PI, arm_joint_1*180/M_PI, arm_joint_2*180/M_PI, arm_joint_3*180/M_PI);

        // Request the target position in 3 seconds.
        point.time_from_start.sec = 3;
        point.time_from_start.nanosec = 0;

        trajectory.points.push_back(point);

        publisher_->publish(trajectory);

        command_sent_ = true;
        timer_->cancel();
    }

    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;

    bool command_sent_;
};

int main(int argc, char * argv[])
{

    if (argc != 4)
    {
        std::cerr << "There is not enough arguments\n Exampl command: ros2 run mani_gz_sim move_platform 2.0 3.0, 2.0\n";
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::init(argc, argv);


    // the order is because in robot_core.xacro you have rpy="0 1.5708 0" so x is z
    auto node = std::make_shared<MoveJoint>(std::stod(argv[3]), std::stod(argv[2]), std::stod(argv[1]));

    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}