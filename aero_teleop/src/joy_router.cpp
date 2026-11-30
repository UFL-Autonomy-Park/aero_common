// SPDX-License-Identifier: MPL-2.0
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/string.hpp>

#include <aero_parameters/aero_parameters.hpp>

using std::placeholders::_1;

//One controller for several vehicles: forwards /joy to /<active vehicle>/joy,
//where that vehicle's teleop and px4_interface listen. The switch button
//moves to the next vehicle in the list. Before switching, the vehicle being
//left gets one neutral message (sticks centred, no buttons), so its teleop
//commands zero velocity and it holds position instead of keeping the last
//stick command. With one vehicle it only forwards. The active vehicle is
//published, latched, on /active_vehicle.
class JoyRouter : public rclcpp::Node {
private:
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    std::vector<rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr> joy_publishers_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr active_publisher_;

    std::vector<std::string> vehicles_;
    int switch_button_;
    size_t active_;
    int last_switch_state_;

    void joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg) {
        const int switch_state = (switch_button_ >= 0 && switch_button_ < (int)msg->buttons.size()) ? msg->buttons[switch_button_] : 0;
        if (switch_state == 1 && last_switch_state_ == 0 && vehicles_.size() > 1) {
            sensor_msgs::msg::Joy neutral;
            neutral.header = msg->header;
            neutral.axes.assign(msg->axes.size(), 0.0f);
            neutral.buttons.assign(msg->buttons.size(), 0);
            joy_publishers_[active_]->publish(neutral);
            active_ = (active_ + 1) % vehicles_.size();
            publish_active();
        }
        last_switch_state_ = switch_state;
        joy_publishers_[active_]->publish(*msg);
    }

    void publish_active() {
        std_msgs::msg::String msg;
        msg.data = vehicles_[active_];
        active_publisher_->publish(msg);
        RCLCPP_WARN(this->get_logger(), "Joystick now flies %s", vehicles_[active_].c_str());
    }

public:
    JoyRouter() : Node("joy_router"), active_(0), last_switch_state_(0) {
        //Parameters: no defaults (aero_parameters)
        vehicles_ = aero_parameters::require<std::vector<std::string>>(*this, "vehicles");
        switch_button_ = aero_parameters::require<int>(*this, "switch_vehicle_button");
        aero_parameters::reject_undeclared(*this);
        if (vehicles_.empty()) throw std::runtime_error("vehicles is empty");

        for (const auto &vehicle : vehicles_) {
            joy_publishers_.push_back(this->create_publisher<sensor_msgs::msg::Joy>("/" + vehicle + "/joy", 10));
        }
        active_publisher_ = this->create_publisher<std_msgs::msg::String>("/active_vehicle", rclcpp::QoS(1).transient_local());
        joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>("/joy", 10, std::bind(&JoyRouter::joy_callback, this, _1));
        publish_active();
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<JoyRouter>());
    rclcpp::shutdown();
    return 0;
}
