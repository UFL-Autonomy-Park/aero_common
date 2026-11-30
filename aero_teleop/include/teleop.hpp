// SPDX-License-Identifier: MPL-2.0
#ifndef AERO_TELEOP_HPP
#define AERO_TELEOP_HPP

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/msg/joy.hpp>

#include <aero_barrier_functions/barrier_functions.hpp>
#include <aero_parameters/aero_parameters.hpp>

//Joystick velocity commands for one vehicle, in the park frame, through
//the barrier functions, published at 50 Hz to
//autonomy_park/setpoint_velocity/cmd_vel (aero_px4_interface relays them)
class Teleop : public rclcpp::Node {
private:
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr vel_publisher_;
    rclcpp::TimerBase::SharedPtr setpoint_timer_;

    //A joystick axis: velocity = axes[axis] * factor + offset
    struct Axis {
        Axis() : axis(0), factor(0.0), offset(0.0) {}

        int axis;
        double factor;
        double offset;
    };

    struct {
        Axis x;
        Axis y;
        Axis z;
        Axis yaw;
    } axes_;

    geometry_msgs::msg::Pose agent_pose_;

    std::string agent_id_;
    geometry_msgs::msg::TwistStamped setpoint_vel_;

    bool pose_init_;
    std::unique_ptr<aero_barrier_functions::BarrierFunctions> barrier_functions_;

    void joy_callback(const sensor_msgs::msg::Joy::SharedPtr joy_msg);
    void pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr pose_msg);

    void publish_setpoint();

    double get_axis(const sensor_msgs::msg::Joy::SharedPtr &joy_msg, const Axis &axis);
public:
    Teleop();
};

#endif
