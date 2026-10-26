// SPDX-License-Identifier: MPL-2.0
#include "park_viz.hpp"

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ParkViz>());
    rclcpp::shutdown();
    return 0;
}

