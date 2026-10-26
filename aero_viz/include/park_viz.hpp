// SPDX-License-Identifier: MPL-2.0
#ifndef AERO_VIZ_PARK_VIZ_HPP
#define AERO_VIZ_PARK_VIZ_HPP

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <aero_parameters/aero_parameters.hpp>

//The park's net for RViz, in the autonomy_park frame, published once a
//second: the border at the ground and at the top of the net
//(low_border, high_border, PolygonStamped) and the posts (posts, MarkerArray)
class ParkViz : public rclcpp::Node {
private:
    rclcpp::TimerBase::SharedPtr timer_;

    rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr low_border_publisher_, high_border_publisher_;
    geometry_msgs::msg::PolygonStamped low_border_poly_msg_, high_border_poly_msg_;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr posts_publisher_;
    visualization_msgs::msg::MarkerArray post_markers_;

    void timer_callback();
public:
    ParkViz();
};

#endif
