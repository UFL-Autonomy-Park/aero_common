// SPDX-License-Identifier: MPL-2.0
#include "park_viz.hpp"

#include <algorithm>

#include <std_msgs/msg/color_rgba.hpp>

using namespace std::chrono_literals;

ParkViz::ParkViz() : Node("park_viz") {
    //Parameters (aero_bringup/config/park_geometry.yaml): no defaults (aero_parameters)
    const auto post_x_m = aero_parameters::require<std::vector<double>>(*this, "post_x_m");
    const auto post_y_m = aero_parameters::require<std::vector<double>>(*this, "post_y_m");
    const double net_height_m = aero_parameters::require<double>(*this, "net_height_m");
    aero_parameters::reject_undeclared(*this);
    if (post_x_m.empty() || post_x_m.size() != post_y_m.size()) {
        throw std::runtime_error("post_x_m and post_y_m must be the same, non-zero length");
    }

    //The border: the rectangle around the posts
    const auto [min_x, max_x] = std::minmax_element(post_x_m.begin(), post_x_m.end());
    const auto [min_y, max_y] = std::minmax_element(post_y_m.begin(), post_y_m.end());
    const double corners[4][2] = {{*min_x, *min_y}, {*max_x, *min_y}, {*max_x, *max_y}, {*min_x, *max_y}};

    rclcpp::Time now = this->get_clock()->now();
    low_border_poly_msg_.header.frame_id = high_border_poly_msg_.header.frame_id = "autonomy_park";
    low_border_poly_msg_.header.stamp = high_border_poly_msg_.header.stamp = now;
    for (const auto &corner : corners) {
        geometry_msgs::msg::Point32 p_low, p_high;
        p_low.x = p_high.x = corner[0];
        p_low.y = p_high.y = corner[1];
        p_low.z = 0.0;
        p_high.z = net_height_m;
        low_border_poly_msg_.polygon.points.push_back(p_low);
        high_border_poly_msg_.polygon.points.push_back(p_high);
    }

    //Posts: the first and last (the shed end, park_geometry.yaml) in red
    std_msgs::msg::ColorRGBA post_color, end_post_color;
    post_color.a = 1.0;
    post_color.r = 102.0;
    post_color.g = 51.0;
    post_color.b = 0.0;
    end_post_color.a = 1.0;
    end_post_color.r = 100.0;
    end_post_color.g = 0.0;
    end_post_color.b = 0.0;

    geometry_msgs::msg::Vector3 post_scale;
    post_scale.x = post_scale.y = 0.5;
    post_scale.z = net_height_m;

    for (size_t i = 0; i < post_x_m.size(); i++) {
        visualization_msgs::msg::Marker post;
        post.header.stamp = now;
        post.header.frame_id = "autonomy_park";
        post.action = visualization_msgs::msg::Marker::ADD;
        post.ns = "posts";
        post.id = i;
        post.type = visualization_msgs::msg::Marker::CYLINDER;
        post.scale = post_scale;
        post.color = (i == 0 || i == post_x_m.size() - 1) ? end_post_color : post_color;
        post.pose.position.x = post_x_m[i];
        post.pose.position.y = post_y_m[i];
        post.pose.position.z = net_height_m / 2.0;
        post.pose.orientation.w = 1.0;
        post_markers_.markers.push_back(post);
    }

    low_border_publisher_ = this->create_publisher<geometry_msgs::msg::PolygonStamped>("low_border", 1);
    high_border_publisher_ = this->create_publisher<geometry_msgs::msg::PolygonStamped>("high_border", 1);
    posts_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("posts", rclcpp::QoS(1));

    timer_ = this->create_wall_timer(1s, std::bind(&ParkViz::timer_callback, this));
}

void ParkViz::timer_callback() {
    low_border_publisher_->publish(low_border_poly_msg_);
    high_border_publisher_->publish(high_border_poly_msg_);
    posts_publisher_->publish(post_markers_);
}
