// SPDX-License-Identifier: MPL-2.0
#include "teleop.hpp"

using std::placeholders::_1;
using namespace std::chrono_literals;

Teleop::Teleop() : Node("teleop"), pose_init_(false) {
	RCLCPP_INFO(this->get_logger(), "Initializing teleop");

    //Get my namespace (remove the slash with substr)
    agent_id_ = std::string(this->get_namespace()).substr(1);

    //Parameters (aero_bringup/config). None has a default, and a parameter
    //this node does not know stops it too (aero_parameters)
    axes_.x.axis = aero_parameters::require<int>(*this, "x_axis");
    axes_.y.axis = aero_parameters::require<int>(*this, "y_axis");
    axes_.z.axis = aero_parameters::require<int>(*this, "z_axis");
    axes_.yaw.axis = aero_parameters::require<int>(*this, "yaw_axis");
    axes_.x.factor = aero_parameters::require<double>(*this, "x_velocity_max_mps");
    axes_.y.factor = aero_parameters::require<double>(*this, "y_velocity_max_mps");
    axes_.z.factor = aero_parameters::require<double>(*this, "z_velocity_max_mps");
    axes_.yaw.factor = aero_parameters::require<double>(*this, "yaw_rate_max_radps");

    RCLCPP_INFO(this->get_logger(), "Joystick axes: x %d, y %d, z %d, yaw %d", axes_.x.axis, axes_.y.axis, axes_.z.axis, axes_.yaw.axis);

    //Barrier functions: declare their parameters on this node
    try {
        barrier_functions_ = std::make_unique<aero_barrier_functions::BarrierFunctions>(*this);
    } catch (const std::runtime_error &e) {
        RCLCPP_FATAL(this->get_logger(), "%s", e.what());
        throw;
    }
    aero_parameters::reject_undeclared(*this);

    setpoint_vel_.header.frame_id = agent_id_;

    //Publish setpoints at 50Hz, in the park frame: aero_px4_interface rotates them
    //into PX4's frame and relays them to mavros/setpoint_velocity/cmd_vel
    setpoint_timer_ = this->create_wall_timer(20ms, std::bind(&Teleop::publish_setpoint, this));
    vel_publisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("autonomy_park/setpoint_velocity/cmd_vel", 10);
    
    joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>("joy", 10, std::bind(&Teleop::joy_callback, this, _1));
    pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>("autonomy_park/pose", 10, std::bind(&Teleop::pose_callback, this, _1));

    RCLCPP_INFO(this->get_logger(), "Teleop initialized.");
}

void Teleop::joy_callback(const sensor_msgs::msg::Joy::SharedPtr joy_msg) {
    if (!pose_init_) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Ignoring joy inputs until agent pose is initialized.");
        return;
    }

    double apark_vx = get_axis(joy_msg, axes_.x);
    double apark_vy = get_axis(joy_msg, axes_.y);

    geometry_msgs::msg::Twist unsafe_cmd_vel;
    unsafe_cmd_vel.linear.x = apark_vx;
    unsafe_cmd_vel.linear.y = apark_vy;
    unsafe_cmd_vel.linear.z = get_axis(joy_msg, axes_.z);
    unsafe_cmd_vel.angular.z = get_axis(joy_msg, axes_.yaw);

    //Generate safe velocity command
    geometry_msgs::msg::Twist safe_cmd_vel = barrier_functions_->compute_safe_cmd_vel(agent_pose_, unsafe_cmd_vel);

    setpoint_vel_.twist.linear.x = safe_cmd_vel.linear.x;
    setpoint_vel_.twist.linear.y = safe_cmd_vel.linear.y;
    setpoint_vel_.twist.linear.z = safe_cmd_vel.linear.z;
    setpoint_vel_.twist.angular.z = safe_cmd_vel.angular.z;
}

void Teleop::pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr pose_msg) {
    //Update PX4 agent pose
    agent_pose_ = pose_msg->pose;

    if (!pose_init_) pose_init_ = true;
}

void Teleop::publish_setpoint() {
    setpoint_vel_.header.stamp = this->get_clock()->now();
    vel_publisher_->publish(setpoint_vel_);
}

double Teleop::get_axis(const sensor_msgs::msg::Joy::SharedPtr &joy_msg, const Axis &axis) {
    if (axis.axis < 0 || std::abs(axis.axis) > (int)joy_msg->axes.size()-1) {
        RCLCPP_ERROR(this->get_logger(), "Axis %d out of range, joy has %d axes", axis.axis, (int)joy_msg->axes.size());
        return -1;
    }

    double output = joy_msg->axes[std::abs(axis.axis)] * axis.factor + axis.offset;

    return output;
}
