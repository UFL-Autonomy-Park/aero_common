#ifndef AERO_PX4_INTERFACE_HPP
#define AERO_PX4_INTERFACE_HPP

#include <cmath>

#include <rclcpp/rclcpp.hpp>

//TF2
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <GeographicLib/LocalCartesian.hpp>

//Message types
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geographic_msgs/msg/geo_point_stamped.hpp>
#include <geographic_msgs/msg/geo_pose.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/joy.hpp>

//Mavros message and service types
#include <mavros_msgs/msg/altitude.hpp>
#include <mavros_msgs/msg/command_code.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/msg/extended_state.hpp>
#include <mavros_msgs/msg/position_target.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <mavros_msgs/srv/command_long.hpp>
#include <mavros_msgs/srv/command_tol.hpp>
#include <mavros_msgs/srv/set_mode.hpp>

class PX4Interface : public rclcpp::Node {
private:
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;

    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
    rclcpp::Subscription<mavros_msgs::msg::ExtendedState>::SharedPtr ext_state_sub_;
    rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;

    rclcpp::Subscription<mavros_msgs::msg::Altitude>::SharedPtr altitude_sub_;
    rclcpp::Subscription<geographic_msgs::msg::GeoPointStamped>::SharedPtr ekf_origin_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr local_pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_sub_;

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr apark_pose_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr apark_twist_publisher_;

    //Setpoint relay: park-frame commands in, PX4-frame commands out to MAVROS
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr park_cmd_vel_sub_;
    rclcpp::Subscription<mavros_msgs::msg::PositionTarget>::SharedPtr park_setpoint_raw_sub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_publisher_;
    rclcpp::Publisher<mavros_msgs::msg::PositionTarget>::SharedPtr setpoint_raw_publisher_;
    //Watch the MAVROS setpoint topics for any publisher but this node's relay
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_watch_sub_;
    rclcpp::Subscription<mavros_msgs::msg::PositionTarget>::SharedPtr setpoint_raw_watch_sub_;

    //Declare service clients for mode, arming, takeoff/landing and the EKF origin request
    rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr set_mode_client_;
    rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arm_client_;
    rclcpp::Client<mavros_msgs::srv::CommandTOL>::SharedPtr takeoff_client_, land_client_;
    rclcpp::Client<mavros_msgs::srv::CommandLong>::SharedPtr command_client_;
    rclcpp::TimerBase::SharedPtr ekf_origin_request_timer_;

    geometry_msgs::msg::PoseStamped apark_pose_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> apark_tf_broadcaster_;
    geometry_msgs::msg::TransformStamped apark_tf_;

    std::string px4_id_;

    //Park frame (park_coordinates.yaml): the WGS-84 ellipsoid's tangent
    //plane at the park origin, +x origin_rotation_deg clockwise from east;
    //z measured from origin_ground_height
    GeographicLib::LocalCartesian park_origin_;
    double rotation_rad_;
    double origin_ground_height_;
    tf2::Quaternion q_enu_to_park_, q_park_to_enu_;

    //PX4's EKF origin (mavros/global_position/gp_origin): the point PX4's
    //local position is measured from. Altitude is WGS-84 ellipsoidal (MAVROS
    //converts PX4's AMSL with the egm96-5 geoid)
    bool have_ekf_origin_;
    double ekf_origin_lat_, ekf_origin_lon_, ekf_origin_alt_;

    mavros_msgs::msg::State current_state_;

    struct Button {
        Button() : button(0) {}
        int button;
    };

    struct {
        Button arm;
        Button disarm;
        Button offboard;
    } buttons_;

    //Button state for debouncing
    struct ButtonState {
        ButtonState() : state(0) {}
        int state;
    };

    struct {
        ButtonState arm;
        ButtonState disarm;
        ButtonState offboard;
    } button_state_;

    enum LandedState {
        undefined = 0,
        on_ground,
        in_air,
        takeoff,
        landing
    };

    LandedState landed_state_;

    bool landing_requested_;
    std::string loiter_str_, offboard_str_;
    double altitude_amsl_;
    double battery_voltage_;

    //Track initialization of various messages
    bool alt_init_, pose_init_;

    bool relay_setpoints_;
    //Latched once another publisher is seen on a MAVROS setpoint topic
    bool relay_blocked_;

    void joy_callback(const sensor_msgs::msg::Joy::SharedPtr joy_msg);

    void state_callback(const mavros_msgs::msg::State::SharedPtr state_msg);
    void ext_state_callback(const mavros_msgs::msg::ExtendedState::SharedPtr ext_state_msg);
    void battery_callback(const sensor_msgs::msg::BatteryState::SharedPtr msg);
    void altitude_callback(const mavros_msgs::msg::Altitude::SharedPtr msg);
    void ekf_origin_callback(const geographic_msgs::msg::GeoPointStamped::SharedPtr msg);
    void local_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void velocity_callback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
    void park_cmd_vel_callback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
    void park_setpoint_raw_callback(const mavros_msgs::msg::PositionTarget::SharedPtr msg);
    void check_setpoint_source(const rclcpp::MessageInfo &info, const rclcpp::PublisherBase &own, const char *topic);
    void request_ekf_origin();

    //Rotate a horizontal vector between the park frame and PX4's local ENU
    //frame (by origin_rotation_deg)
    void park_to_px4(double x, double y, double &x_out, double &y_out) const;
    void px4_to_park(double x, double y, double &x_out, double &y_out) const;

    int get_button(const sensor_msgs::msg::Joy::SharedPtr &joy_msg, const Button &button);
    void send_arming_request(bool arm);
    void send_tol_request(bool takeoff);

    //Service response callbacks
    void loiter_mode_response_callback(rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future);
    void offboard_mode_response_callback(rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future);
    void arm_response_callback(rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedFuture future);
    void tol_response_callback(rclcpp::Client<mavros_msgs::srv::CommandTOL>::SharedFuture future);

    //Utility functions
    geographic_msgs::msg::GeoPose apark_to_global(const geometry_msgs::msg::Pose &apark_pose);
    double quat_to_yaw(geometry_msgs::msg::Quaternion quat);

public:
    PX4Interface();
};

//PX4's local position (north, east, in meters from its EKF origin) back to
//latitude and longitude: the inverse of PX4's MapProjection::project, a
//spherical azimuthal equidistant projection (PX4 src/lib/geo/geo.cpp,
//MapProjection::reproject, v1.16.2)
void px4_reproject(double ref_lat, double ref_lon, double north, double east, double &lat, double &lon);

#endif
