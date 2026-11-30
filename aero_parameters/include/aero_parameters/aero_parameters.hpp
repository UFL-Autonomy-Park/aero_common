// SPDX-License-Identifier: MPL-2.0
#ifndef AERO_PARAMETERS_HPP
#define AERO_PARAMETERS_HPP

#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

//Strict ROS parameters for the aero nodes. ROS on its own uses a default
//when a parameter is missing and ignores a parameter nobody declared, so a
//typo in a YAML file goes unnoticed. With these, a node stops at startup
//and names the problem:
//  1. declare every parameter with aero_parameters::require (no default);
//  2. then call aero_parameters::reject_undeclared.
//Parameter files must address nodes by name (/**/teleop:), not /**:, or
//every node would receive, and refuse, the others' parameters.
namespace aero_parameters {

//Declare a parameter with no default and return its value. A missing one
//throws rclcpp::exceptions::UninitializedStaticallyTypedParameterException,
//naming it; a wrong type throws rclcpp::exceptions::InvalidParameterTypeException
template <typename T>
T require(rclcpp::Node &node, const std::string &name) {
    return node.declare_parameter<T>(name);
}

//Throw std::runtime_error, naming them, if this node was given parameters
//(in a parameter file, a launch file or -p) that it did not declare. Call
//after declaring all of them. QoS overrides are left to ROS
inline void reject_undeclared(rclcpp::Node &node) {
    std::vector<std::string> unknown;
    for (const auto &override_entry : node.get_node_parameters_interface()->get_parameter_overrides()) {
        const std::string &name = override_entry.first;
        if (name.rfind("qos_overrides.", 0) == 0) continue;
        if (!node.has_parameter(name)) unknown.push_back(name);
    }
    if (unknown.empty()) return;
    std::string message = "Unknown parameters for node '" + std::string(node.get_fully_qualified_name()) + "' (a typo, or meant for another node):";
    for (const auto &name : unknown) message += " " + name;
    throw std::runtime_error(message);
}

}  // namespace aero_parameters

#endif
