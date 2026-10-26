#include "px4_interface.hpp"

using std::placeholders::_1;
using std::placeholders::_2;
using namespace std::chrono_literals;

//MAVLink GPS_GLOBAL_ORIGIN message id, requested with MAV_CMD_REQUEST_MESSAGE
static constexpr float GPS_GLOBAL_ORIGIN_MSG_ID = 49.0f;
//PX4's CONSTANTS_RADIUS_OF_EARTH (src/lib/geo/geo.h), used by its local projection
static constexpr double PX4_EARTH_RADIUS_M = 6371000.0;

void px4_reproject(double ref_lat, double ref_lon, double north, double east, double &lat, double &lon) {
    const double ref_lat_rad = ref_lat * M_PI / 180.0;
    const double ref_lon_rad = ref_lon * M_PI / 180.0;
    const double x_rad = north / PX4_EARTH_RADIUS_M;
    const double y_rad = east / PX4_EARTH_RADIUS_M;
    const double c = sqrt(x_rad * x_rad + y_rad * y_rad);
    //At the origin itself the formula below divides by zero
    if (c == 0.0) {
        lat = ref_lat;
        lon = ref_lon;
        return;
    }
    const double sin_c = sin(c);
    const double cos_c = cos(c);
    const double lat_rad = asin(cos_c * sin(ref_lat_rad) + (x_rad * sin_c * cos(ref_lat_rad)) / c);
    const double lon_rad = ref_lon_rad + atan2(y_rad * sin_c, c * cos(ref_lat_rad) * cos_c - x_rad * sin(ref_lat_rad) * sin_c);
    lat = lat_rad * 180.0 / M_PI;
    lon = lon_rad * 180.0 / M_PI;
}

PX4Interface::PX4Interface() : Node("px4_interface"), have_ekf_origin_(false), ekf_origin_lat_(0.0), ekf_origin_lon_(0.0), ekf_origin_alt_(0.0), landing_requested_(false), alt_init_(false), pose_init_(false), relay_blocked_(false) {
    RCLCPP_INFO(this->get_logger(), "Initializing PX4 interface");

    //Get my namespace (remove the slash with substr)
    px4_id_ = std::string(this->get_namespace()).substr(1);

    //Park frame (park_coordinates.yaml). No defaults: a missing parameter
    //stops the node here, naming the parameter
    const double origin_lat = this->declare_parameter<double>("origin_lat");
    const double origin_lon = this->declare_parameter<double>("origin_lon");
    const double origin_rotation_deg = this->declare_parameter<double>("origin_rotation_deg");
    origin_ground_height_ = this->declare_parameter<double>("origin_ground_height");
    park_origin_.Reset(origin_lat, origin_lon, 0.0);
    rotation_rad_ = origin_rotation_deg * M_PI / 180.0;
    q_enu_to_park_.setRPY(0, 0, rotation_rad_);
    q_park_to_enu_.setRPY(0, 0, -rotation_rad_);
    RCLCPP_INFO(this->get_logger(), "Park origin %.9f, %.9f; +x %.5f deg clockwise from east; ground at %.3f m (WGS-84 ellipsoidal)",
                origin_lat, origin_lon, origin_rotation_deg, origin_ground_height_);

    //Joy button config
    this->declare_parameter("arm_button", -1);
    this->declare_parameter("disarm_button", -1);
    this->get_parameter("arm_button", buttons_.arm.button);
    this->get_parameter("disarm_button", buttons_.disarm.button);

    RCLCPP_INFO(this->get_logger(), "Loaded joy parameters:\nArm: %d, Disarm: %d", buttons_.arm.button, buttons_.disarm.button);

    //Relay park-frame setpoints to MAVROS. False only for a second, view-only
    //copy of this node (minimal_startup_air's watch_all), which must never
    //command the vehicle
    this->declare_parameter("relay_setpoints", true);
    this->get_parameter("relay_setpoints", relay_setpoints_);
    if (!relay_setpoints_) {
        RCLCPP_WARN(this->get_logger(), "relay_setpoints is false: not relaying setpoints to MAVROS (view only).");
    }

    //Autonomy park tf broadcaster
    apark_tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    apark_tf_.header.frame_id = "autonomy_park";
    apark_tf_.child_frame_id = px4_id_;

    //Autonomy park pose publisher
    apark_pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("autonomy_park/pose", 1);
    apark_pose_.header.frame_id = "autonomy_park";

    //Autonomy park velocity publisher (local_position/velocity_local rotated into the park frame)
    apark_twist_publisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("autonomy_park/twist", 1);

    set_mode_client_ = this->create_client<mavros_msgs::srv::SetMode>("mavros/set_mode");
    arm_client_ = this->create_client<mavros_msgs::srv::CommandBool>("mavros/cmd/arming");
    takeoff_client_ = this->create_client<mavros_msgs::srv::CommandTOL>("mavros/cmd/takeoff");
    land_client_ = this->create_client<mavros_msgs::srv::CommandTOL>("mavros/cmd/land");
    command_client_ = this->create_client<mavros_msgs::srv::CommandLong>("mavros/cmd/command");

    // Wait for set mode service
    while (!set_mode_client_->wait_for_service(1s)) {
        if (!rclcpp::ok()) {
            RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for mode service. Exiting.");
            rclcpp::shutdown();
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Mode service not available, waiting again...");
    }

    //Wait for arm service
    while (!arm_client_->wait_for_service(1s)) {
        if (!rclcpp::ok()) {
            RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for arming service. Exiting.");
            rclcpp::shutdown();
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Arming service not available, waiting again...");
    }

    //Wait for TOL service
    while (!takeoff_client_->wait_for_service(1s)) {
        if (!rclcpp::ok()) {
            RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for TOL service. Exiting.");
            rclcpp::shutdown();
            return;
        }
        RCLCPP_INFO(this->get_logger(), "TOL service not available, waiting again...");
    }

    joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>("joy", 10, std::bind(&PX4Interface::joy_callback, this, _1));

    //Set mavros QOS to keep last
    auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(1), rmw_qos_profile_default);
    sub_qos.best_effort();
    sub_qos.durability_volatile();

    //Mavros subscribers
    state_sub_ = this->create_subscription<mavros_msgs::msg::State>("mavros/state", sub_qos, std::bind(&PX4Interface::state_callback, this, _1));
    ext_state_sub_ = this->create_subscription<mavros_msgs::msg::ExtendedState>("mavros/extended_state", sub_qos, std::bind(&PX4Interface::ext_state_callback, this, _1));
    battery_sub_ = this->create_subscription<sensor_msgs::msg::BatteryState>("mavros/battery", sub_qos, std::bind(&PX4Interface::battery_callback, this, _1));

    altitude_sub_ = this->create_subscription<mavros_msgs::msg::Altitude>("mavros/altitude", sub_qos, std::bind(&PX4Interface::altitude_callback, this, _1));
    local_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>("mavros/local_position/pose", sub_qos, std::bind(&PX4Interface::local_pose_callback, this, _1));
    velocity_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>("mavros/local_position/velocity_local", sub_qos, std::bind(&PX4Interface::velocity_callback, this, _1));

    //EKF origin. MAVROS publishes it latched (reliable, transient local), so
    //a matching subscription also gets the last one sent before this node
    //started. PX4 sends GPS_GLOBAL_ORIGIN only when the origin changes, so a
    //MAVROS started after that never gets it unaided: ask PX4 to send it
    //again, every second, for as long as this node runs
    ekf_origin_sub_ = this->create_subscription<geographic_msgs::msg::GeoPointStamped>("mavros/global_position/gp_origin", rclcpp::QoS(1).reliable().transient_local(), std::bind(&PX4Interface::ekf_origin_callback, this, _1));
    ekf_origin_request_timer_ = this->create_wall_timer(1s, std::bind(&PX4Interface::request_ekf_origin, this));

    //Setpoint relay. Each command is rotated and republished as soon as it
    //arrives, with its stamp kept, and nothing is sent on a timer: when a
    //commander stops publishing, the setpoints to PX4 stop too, so PX4's
    //offboard-loss failsafe and the commanders' hands-off logic still see it.
    //Best-effort subscriptions accept reliable and best-effort publishers
    if (relay_setpoints_) {
        cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("mavros/setpoint_velocity/cmd_vel", 10);
        setpoint_raw_publisher_ = this->create_publisher<mavros_msgs::msg::PositionTarget>("mavros/setpoint_raw/local", rclcpp::SensorDataQoS());
        park_cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>("autonomy_park/setpoint_velocity/cmd_vel", rclcpp::SensorDataQoS(), std::bind(&PX4Interface::park_cmd_vel_callback, this, _1));
        park_setpoint_raw_sub_ = this->create_subscription<mavros_msgs::msg::PositionTarget>("autonomy_park/setpoint_raw/local", rclcpp::SensorDataQoS(), std::bind(&PX4Interface::park_setpoint_raw_callback, this, _1));

        //Only one relay per vehicle: a second px4_interface (e.g. one on the
        //Jetson and one on the lab PC) would send every command twice. Watch
        //the actual traffic on the MAVROS setpoint topics rather than count
        //publishers in the ROS graph, which a discovery-server client may not
        //fully see. Anything there not from this node's relay (a second relay,
        //or a node still publishing to MAVROS directly) stops this relay for
        //the rest of the session; the other copy stops the same way. With the
        //setpoints gone, PX4's offboard-loss failsafe takes over
        cmd_vel_watch_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>("mavros/setpoint_velocity/cmd_vel", rclcpp::SensorDataQoS(),
            [this](const geometry_msgs::msg::TwistStamped::SharedPtr, const rclcpp::MessageInfo &info) {
                check_setpoint_source(info, *cmd_vel_publisher_, "mavros/setpoint_velocity/cmd_vel");
            });
        setpoint_raw_watch_sub_ = this->create_subscription<mavros_msgs::msg::PositionTarget>("mavros/setpoint_raw/local", rclcpp::SensorDataQoS(),
            [this](const mavros_msgs::msg::PositionTarget::SharedPtr, const rclcpp::MessageInfo &info) {
                check_setpoint_source(info, *setpoint_raw_publisher_, "mavros/setpoint_raw/local");
            });
    }

    loiter_str_ = std::string("AUTO.LOITER");
    offboard_str_ = std::string("OFFBOARD");

    RCLCPP_INFO(this->get_logger(), "PX4 interface initialized.");
}

void PX4Interface::joy_callback(const sensor_msgs::msg::Joy::SharedPtr joy_msg) {
    //Takeoff and landing need the pose and the AMSL altitude
    if (!(alt_init_ && pose_init_)) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Button presses ignored until the pose and altitude have arrived.");
        return;
    }

    //Check for arm button press
    int arm_button_state = get_button(joy_msg, buttons_.arm);
    if (arm_button_state != button_state_.arm.state) {
        if (arm_button_state == 1) {
            RCLCPP_INFO(this->get_logger(), "Arm/takeoff button pressed");

            //Arm or takeoff, depending on the state
            if (!current_state_.armed) {
                //Arm
                send_arming_request(true);
            } else {
                send_tol_request(true);
            }
        }

        button_state_.arm.state = arm_button_state;
    }

    //Check for disarm button press
    int disarm_button_state = get_button(joy_msg, buttons_.disarm);
    if (disarm_button_state != button_state_.disarm.state) {
        if (disarm_button_state == 1) {
            RCLCPP_INFO(this->get_logger(), "Disarm/land button pressed");

            if (current_state_.armed) {
                if (landed_state_ == on_ground) {
                    //Send disarm request
                    send_arming_request(false);
                } else {
                    if (current_state_.mode == loiter_str_) {
                        //If in auto loiter, go ahead and land
                        send_tol_request(false);
                    } else {
                        //Otherwise, set landing request flag and request auto loiter mode
                        landing_requested_ = true;

                        auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
                        request->custom_mode = loiter_str_;
                        auto set_mode_result = set_mode_client_->async_send_request(request, std::bind(&PX4Interface::loiter_mode_response_callback, this, _1));
                    }
                }
            } else {
                RCLCPP_ERROR(this->get_logger(), "Not armed - disarm/land request ignored.");
            }
        }
        button_state_.disarm.state = disarm_button_state;
    }

    //Check for offboard button press
    int offboard_button_state = get_button(joy_msg, buttons_.offboard);
    if (offboard_button_state != button_state_.offboard.state) {
        if (offboard_button_state == 1) {
            RCLCPP_INFO(this->get_logger(), "Offboard button pressed.");

            //Toggle between offboard and auto loiter
            if (current_state_.mode == offboard_str_) {
                auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
                request->custom_mode = loiter_str_;
                auto set_mode_result = set_mode_client_->async_send_request(request, std::bind(&PX4Interface::loiter_mode_response_callback, this, _1));
            } else {
                auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
                request->custom_mode = offboard_str_;
                auto set_mode_result = set_mode_client_->async_send_request(request, std::bind(&PX4Interface::offboard_mode_response_callback, this, _1));
            }
        }
        button_state_.offboard.state = offboard_button_state;
    }
}

void PX4Interface::state_callback(const mavros_msgs::msg::State::SharedPtr state_msg) {

    if (state_msg->armed && !current_state_.armed) {
        RCLCPP_WARN(this->get_logger(), "Armed");
    } else if (!state_msg->armed && current_state_.armed) {
        RCLCPP_WARN(this->get_logger(), "Disarmed");
    }

    if (state_msg->mode == loiter_str_ && current_state_.mode != loiter_str_) {
        RCLCPP_WARN(this->get_logger(), "Loiter mode enabled.");

        if (landing_requested_) {
            //Send landing request
            send_tol_request(false);
            landing_requested_ = false;
        }
    } else if (state_msg->mode == offboard_str_ && current_state_.mode != offboard_str_) {
        RCLCPP_WARN(this->get_logger(), "Offboard mode enabled.");
    }

    current_state_ = *state_msg;
}

void PX4Interface::ext_state_callback(const mavros_msgs::msg::ExtendedState::SharedPtr ext_state_msg) {

    if ((LandedState)ext_state_msg->landed_state != landed_state_) {
        switch (ext_state_msg->landed_state) {
            case undefined: {
                RCLCPP_ERROR(this->get_logger(), "Undefined landed state!");
                break;
            } case on_ground: {
                RCLCPP_WARN(this->get_logger(), "Entered on ground state.");
                break;
            } case in_air: {
                RCLCPP_WARN(this->get_logger(), "Entered in air state.");
                break;
            } case takeoff: {
                RCLCPP_WARN(this->get_logger(), "Entered takeoff state.");
                break;
            } case landing: {
                RCLCPP_WARN(this->get_logger(), "Entered landing state.");
                break;
            }
        }

        landed_state_ = (LandedState)ext_state_msg->landed_state;
    }
}

void PX4Interface::battery_callback(const sensor_msgs::msg::BatteryState::SharedPtr msg) {
    battery_voltage_ = msg->voltage;
}

//AMSL altitude, for the joystick takeoff target only (send_tol_request)
void PX4Interface::altitude_callback(const mavros_msgs::msg::Altitude::SharedPtr msg) {
    altitude_amsl_ = msg->amsl;

    //Set initialization flag
    if (!alt_init_) alt_init_ = true;
}

void PX4Interface::request_ekf_origin() {
    //A request sent with no MAVROS to answer it would wait forever
    if (!command_client_->service_is_ready()) return;
    auto request = std::make_shared<mavros_msgs::srv::CommandLong::Request>();
    request->command = mavros_msgs::msg::CommandCode::REQUEST_MESSAGE;
    request->param1 = GPS_GLOBAL_ORIGIN_MSG_ID;
    command_client_->async_send_request(request, [](rclcpp::Client<mavros_msgs::srv::CommandLong>::SharedFuture) {});
}

void PX4Interface::ekf_origin_callback(const geographic_msgs::msg::GeoPointStamped::SharedPtr msg) {
    const geographic_msgs::msg::GeoPoint &p = msg->position;
    //Arrives every second (request_ekf_origin); log only a new origin
    if (!have_ekf_origin_ || p.latitude != ekf_origin_lat_ || p.longitude != ekf_origin_lon_ || p.altitude != ekf_origin_alt_) {
        RCLCPP_WARN(this->get_logger(), "PX4 EKF origin: %.7f, %.7f, %.3f m (WGS-84 ellipsoidal)", p.latitude, p.longitude, p.altitude);
    }
    ekf_origin_lat_ = p.latitude;
    ekf_origin_lon_ = p.longitude;
    ekf_origin_alt_ = p.altitude;
    have_ekf_origin_ = true;
}

//Park pose from PX4's local position. That position is floats, unlike
//global_position/global's lat/lon, which MAVLink rounds to 1e-7 degrees
//(about 1 cm). It is measured from PX4's EKF origin on a sphere
//(px4_reproject), so it goes back to latitude and longitude first, and then
//onto the park's ellipsoidal tangent plane. That recovers PX4's estimate of
//latitude and longitude unrounded, except for the origin's own 1e-7 degree
//rounding in GPS_GLOBAL_ORIGIN: a constant offset of at most 0.6 cm
void PX4Interface::local_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    if (!have_ekf_origin_) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Waiting for PX4's EKF origin (mavros/global_position/gp_origin): autonomy_park/pose not published.");
        return;
    }

    //MAVROS's local position is ENU: x east, y north, z up
    double lat, lon, east, north, up;
    px4_reproject(ekf_origin_lat_, ekf_origin_lon_, msg->pose.position.y, msg->pose.position.x, lat, lon);
    park_origin_.Forward(lat, lon, 0.0, east, north, up);
    px4_to_park(east, north, apark_pose_.pose.position.x, apark_pose_.pose.position.y);

    //Height above the ground at the park origin. PX4's local z is measured
    //from the EKF origin's altitude, which is whatever the GNSS read when the
    //EKF started (before any RTK fix); adding it back makes z the same on
    //every boot
    apark_pose_.pose.position.z = ekf_origin_alt_ + msg->pose.position.z - origin_ground_height_;

    tf2::Quaternion q_enu, q_apark;
    tf2::fromMsg(msg->pose.orientation, q_enu);
    q_apark = q_enu_to_park_*q_enu;
    apark_pose_.pose.orientation = tf2::toMsg(q_apark);

    //Keep PX4's sample time (MAVROS-synchronized), not the arrival time, so
    //consumers can tell how old the position is
    apark_pose_.header.stamp = msg->header.stamp;

    //Publish pose
    this->apark_pose_publisher_->publish(apark_pose_);

    //Broadcast TF
    apark_tf_.header.stamp = msg->header.stamp;
    apark_tf_.transform.translation.x = apark_pose_.pose.position.x;
    apark_tf_.transform.translation.y = apark_pose_.pose.position.y;
    apark_tf_.transform.translation.z = apark_pose_.pose.position.z;
    apark_tf_.transform.rotation = apark_pose_.pose.orientation;

    apark_tf_broadcaster_->sendTransform(apark_tf_);

    //Set initialization flag
    if (!pose_init_) pose_init_ = true;
}

void PX4Interface::px4_to_park(double x, double y, double &x_out, double &y_out) const {
    x_out = cos(rotation_rad_)*x - sin(rotation_rad_)*y;
    y_out = sin(rotation_rad_)*x + cos(rotation_rad_)*y;
}

void PX4Interface::park_to_px4(double x, double y, double &x_out, double &y_out) const {
    x_out = cos(rotation_rad_)*x + sin(rotation_rad_)*y;
    y_out = -sin(rotation_rad_)*x + cos(rotation_rad_)*y;
}

//Rotate MAVROS's local ENU velocity into the park frame, like the pose
void PX4Interface::velocity_callback(const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
    auto twist = geometry_msgs::msg::TwistStamped();
    //Keep PX4's sample time, as for the pose
    twist.header.stamp = msg->header.stamp;
    twist.header.frame_id = "autonomy_park";
    px4_to_park(msg->twist.linear.x, msg->twist.linear.y, twist.twist.linear.x, twist.twist.linear.y);
    twist.twist.linear.z = msg->twist.linear.z;
    px4_to_park(msg->twist.angular.x, msg->twist.angular.y, twist.twist.angular.x, twist.twist.angular.y);
    twist.twist.angular.z = msg->twist.angular.z;
    apark_twist_publisher_->publish(twist);
}

void PX4Interface::check_setpoint_source(const rclcpp::MessageInfo &info, const rclcpp::PublisherBase &own, const char *topic) {
    const rmw_gid_t &sender = info.get_rmw_message_info().publisher_gid;
    if (own == sender) return;
    if (!relay_blocked_) {
        relay_blocked_ = true;
        RCLCPP_FATAL(this->get_logger(), "Another node publishes %s: a second px4_interface for this vehicle, or a node commanding MAVROS directly. Setpoint relay STOPPED for this session; run one px4_interface per vehicle and restart it.", topic);
    }
}

//Park-frame velocity command (px4_teleop) to MAVROS's local ENU frame
void PX4Interface::park_cmd_vel_callback(const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
    if (relay_blocked_) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Setpoint relay stopped: another publisher on the MAVROS setpoint topics (see above).");
        return;
    }
    auto cmd = *msg;
    park_to_px4(msg->twist.linear.x, msg->twist.linear.y, cmd.twist.linear.x, cmd.twist.linear.y);
    park_to_px4(msg->twist.angular.x, msg->twist.angular.y, cmd.twist.angular.x, cmd.twist.angular.y);
    cmd_vel_publisher_->publish(cmd);
}

//Park-frame setpoint_raw/local (apark_rise_controller) to MAVROS's local ENU
//frame: velocity, acceleration and yaw. Positions are refused: the park and
//PX4 local frames also differ by an offset (PX4's local origin), which this
//relay does not convert. So are body frames, which need no rotation
void PX4Interface::park_setpoint_raw_callback(const mavros_msgs::msg::PositionTarget::SharedPtr msg) {
    using PT = mavros_msgs::msg::PositionTarget;
    if (relay_blocked_) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Setpoint relay stopped: another publisher on the MAVROS setpoint topics (see above).");
        return;
    }
    const uint16_t ignore_position = PT::IGNORE_PX | PT::IGNORE_PY | PT::IGNORE_PZ;
    if ((msg->type_mask & ignore_position) != ignore_position) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Dropping autonomy_park/setpoint_raw/local: position setpoints are not supported (set IGNORE_PX/PY/PZ).");
        return;
    }
    if (msg->coordinate_frame != PT::FRAME_LOCAL_NED) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Dropping autonomy_park/setpoint_raw/local: coordinate_frame %d is not FRAME_LOCAL_NED.", msg->coordinate_frame);
        return;
    }
    auto sp = *msg;
    park_to_px4(msg->velocity.x, msg->velocity.y, sp.velocity.x, sp.velocity.y);
    park_to_px4(msg->acceleration_or_force.x, msg->acceleration_or_force.y, sp.acceleration_or_force.x, sp.acceleration_or_force.y);
    //Park yaw = ENU yaw + origin_rotation_deg (see local_pose_callback). PX4
    //ignores the value when IGNORE_YAW is set
    sp.yaw = std::remainder(msg->yaw - rotation_rad_, 2.0*M_PI);
    setpoint_raw_publisher_->publish(sp);
}

int PX4Interface::get_button(const sensor_msgs::msg::Joy::SharedPtr &joy_msg, const Button &button) {
    if (button.button < 0 || button.button > (int)joy_msg->buttons.size()-1) {
        RCLCPP_ERROR(this->get_logger(), "Button %d out of range, joy has %d buttons", button.button, (int)joy_msg->buttons.size());
        return -1;
    }

    return joy_msg->buttons[button.button];
}

void PX4Interface::send_arming_request(bool arm) {
    bool valid_request = false;
    if (arm) {
        if (!current_state_.armed) {
            RCLCPP_WARN(this->get_logger(), "Sending arm request.");
            valid_request = true;
        } else {
            RCLCPP_WARN(this->get_logger(), "Device already armed - arm request ignored.");
            return;
        }
    } else {
        if (current_state_.armed) {
            RCLCPP_WARN(this->get_logger(), "Sending disarm request.");
            valid_request = true;
        } else {
            RCLCPP_WARN(this->get_logger(), "Device already disarmed - disarm request ignored.");
            return;
        }
    }

    if (valid_request) {
        auto arm_request = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
        arm_request->value = arm;
        auto arm_result = arm_client_->async_send_request(arm_request, std::bind(&PX4Interface::arm_response_callback, this, _1));
    }
}

void PX4Interface::send_tol_request(bool takeoff) {
    auto tol_request = std::make_shared<mavros_msgs::srv::CommandTOL::Request>();

    if (takeoff) {
        //Take off above the current position
        geographic_msgs::msg::GeoPose global_pose = apark_to_global(apark_pose_.pose);
        tol_request->yaw = quat_to_yaw(global_pose.orientation);
        tol_request->latitude = global_pose.position.latitude;
        tol_request->longitude = global_pose.position.longitude;

        //Take off to a height of 2 meters above the current AMSL
        tol_request->altitude = altitude_amsl_ + 2.0;

        RCLCPP_WARN(this->get_logger(), "Sending takeoff request: to %.2f meters AMSL", tol_request->altitude);

        auto tol_result = takeoff_client_->async_send_request(tol_request, std::bind(&PX4Interface::tol_response_callback, this, _1));
    } else {
        RCLCPP_WARN(this->get_logger(), "Sending landing request.");

        //Land below the current position
        geographic_msgs::msg::GeoPose global_pose = apark_to_global(apark_pose_.pose);
        tol_request->yaw = quat_to_yaw(global_pose.orientation);
        tol_request->latitude = global_pose.position.latitude;
        tol_request->longitude = global_pose.position.longitude;
        tol_request->altitude = 0.0;

        auto tol_result = land_client_->async_send_request(tol_request, std::bind(&PX4Interface::tol_response_callback, this, _1));
    }
}

void PX4Interface::loiter_mode_response_callback(rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future) {
    auto response = future.get();

    if (response->mode_sent) {
        RCLCPP_INFO(this->get_logger(), "Loiter mode request succeeded.");
    } else {
        RCLCPP_ERROR(this->get_logger(), "Loiter mode request failed!");
    }
}

void PX4Interface::offboard_mode_response_callback(rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future) {
    auto response = future.get();

    if (response->mode_sent) {
        RCLCPP_INFO(this->get_logger(), "Offboard mode request succeeded.");
    } else {
        RCLCPP_ERROR(this->get_logger(), "Offboard mode request failed!");
    }
}

void PX4Interface::arm_response_callback(rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedFuture future) {
    auto response = future.get();

    if (response->success) {
        RCLCPP_INFO(this->get_logger(), "Arm/disarm request succeeded. Result=%d", response->result);
    } else {
        RCLCPP_ERROR(this->get_logger(), "Arm/disarm request failed!");
    }
}

void PX4Interface::tol_response_callback(rclcpp::Client<mavros_msgs::srv::CommandTOL>::SharedFuture future) {
    auto response = future.get();

    if (response->success) {
        RCLCPP_INFO(this->get_logger(), "TOL request succeeded. Result=%d", response->result);
    } else {
        RCLCPP_ERROR(this->get_logger(), "TOL request failed!");
    }
}

double PX4Interface::quat_to_yaw(geometry_msgs::msg::Quaternion quat) {

    // yaw (z-axis rotation)
    double siny_cosp = 2 * (quat.w * quat.z + quat.x * quat.y);
    double cosy_cosp = 1 - 2 * (quat.y * quat.y + quat.z * quat.z);
    double yaw = std::atan2(siny_cosp, cosy_cosp);
    return yaw;
}

//Converts a pose in the autonomy park frame to latitude, longitude and ENU
//orientation. The altitude is the current AMSL altitude: the takeoff and
//landing commands set their own
geographic_msgs::msg::GeoPose PX4Interface::apark_to_global(const geometry_msgs::msg::Pose &apark_pose) {
    double east, north, height;
    park_to_px4(apark_pose.position.x, apark_pose.position.y, east, north);

    geographic_msgs::msg::GeoPose global_pose;
    park_origin_.Reverse(east, north, 0.0, global_pose.position.latitude, global_pose.position.longitude, height);
    global_pose.position.altitude = altitude_amsl_;

    tf2::Quaternion q_apark, q_enu;
    tf2::fromMsg(apark_pose.orientation, q_apark);
    q_enu = q_park_to_enu_*q_apark;
    global_pose.orientation = tf2::toMsg(q_enu);

    return global_pose;
}
