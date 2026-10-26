// SPDX-License-Identifier: MPL-2.0
#include <aero_barrier_functions/barrier_functions.hpp>

using namespace std::chrono_literals;

namespace aero_barrier_functions {

    BarrierFunctions::BarrierFunctions(rclcpp::Node &parent_node) : node_(parent_node){
        initialize();
    }

    void BarrierFunctions::initialize() {
        init_parameters();

        if (enable_viz_ && obstacles_.size() > 0) 
            visualize_obstacles();

        //Compute rho_min (activation distance)
        rho_min_fence_ = fence_p_*(1+fence_b_)/fence_b_;
        rho_min_obs_ = obs_p_*(1+obs_b_)/obs_b_;

        //Dynamically subscribe to obstacle poses
        int i = 0;
        for (const auto &obstacle : obstacles_) {
            obs_pose_subs_.emplace_back(
                node().create_subscription<geometry_msgs::msg::PoseStamped>(
                    "/" + obstacle + "/autonomy_park/pose",
                    10,
                    [this, i](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
                        obstacle_pose_callback(msg, i);
                    }
                )
            );
            ++i;
        }

        RCLCPP_WARN(node().get_logger(), "Initialized barrier functions.");
    }

    void BarrierFunctions::obstacle_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr pose_msg, int obs_id) {
        obs_poses_.poses[obs_id] = pose_msg->pose;

        if (enable_viz_) {
            //Update visualization marker position if enabled
            obs_markers_.markers[obs_id].pose.position.x = pose_msg->pose.position.x;
            obs_markers_.markers[obs_id].pose.position.y = pose_msg->pose.position.y;
			obs_markers_.markers[obs_id].pose.position.z = pose_msg->pose.position.z;
        }
    }


    geometry_msgs::msg::Point BarrierFunctions::normalize_vector(geometry_msgs::msg::Point vector_in) {
        geometry_msgs::msg::Point vector_out;
        double norm_v = vector_norm(vector_in);
        vector_out.x = vector_in.x/norm_v;
        vector_out.y = vector_in.y/norm_v;
        vector_out.z = vector_in.z/norm_v;
        return vector_out;
    }

    double BarrierFunctions::vector_norm(geometry_msgs::msg::Point vector_in) {
        return sqrt(vector_in.x*vector_in.x + vector_in.y*vector_in.y + vector_in.z*vector_in.z);
    }

    double BarrierFunctions::euclidean_distance(geometry_msgs::msg::Point vector0, geometry_msgs::msg::Point vector1) {
        geometry_msgs::msg::Point vector_sub;
        vector_sub.x = vector1.x - vector0.x;
        vector_sub.y = vector1.y - vector0.y;
        vector_sub.z = vector1.z - vector0.z;
        return vector_norm(vector_sub);
    }

    geometry_msgs::msg::Point BarrierFunctions::vector_sum(geometry_msgs::msg::Point vector_0, geometry_msgs::msg::Point vector_1) {
        geometry_msgs::msg::Point vector_out;
        vector_out.x = vector_0.x + vector_1.x;
        vector_out.y = vector_0.y + vector_1.y;
        vector_out.z = vector_0.z + vector_1.z;
        return vector_out;
    }

    double BarrierFunctions::fence_influence_function(double dist) {
        double influence_magnitude;
        if (dist == 0) {
            influence_magnitude = max_influence_;
        } else if (dist > 0 && dist <= fence_p_) {
            influence_magnitude = fence_a_*pow(dist, -fence_b_);
        } else if (dist > fence_p_ && dist <= rho_min_fence_) {
            influence_magnitude = -fence_a_*fence_b_*pow(fence_p_, -(fence_b_+1))*dist + fence_a_*pow(fence_p_,-fence_b_)*(1+fence_b_);
        } else {
            influence_magnitude = 0.0;
        }

        influence_magnitude = std::min(influence_magnitude, max_influence_);

        return influence_magnitude;
    }

    double BarrierFunctions::obs_influence_function(double dist) {
        double influence_magnitude;
        if (dist == 0) {
            influence_magnitude = max_influence_;
        } else if (dist > 0 && dist <= obs_p_) {
            influence_magnitude = obs_a_*pow(dist, -obs_b_);
        } else if (dist > obs_p_ && dist <= rho_min_obs_) {
            influence_magnitude = -obs_a_*obs_b_*pow(obs_p_, -(obs_b_+1))*dist + obs_a_*pow(obs_p_,-obs_b_)*(1+obs_b_);
        } else {
            influence_magnitude = 0.0;
        }

        influence_magnitude = std::min(influence_magnitude, max_influence_);

        return influence_magnitude;
    }

    //Function to compute safe velocity commands
    geometry_msgs::msg::Twist BarrierFunctions::compute_safe_cmd_vel(geometry_msgs::msg::Pose agent_pose, geometry_msgs::msg::Twist cmd_vel_in) {

        std::vector<geometry_msgs::msg::Point> influence_vectors;

        //First, compute influence of virtual fence
        double norm_x_min = fabs(agent_pose.position.x - fence_min_.x);
        double norm_x_max = fabs(agent_pose.position.x - fence_max_.x);

        double norm_y_min = fabs(agent_pose.position.y - fence_min_.y);
        double norm_y_max = fabs(agent_pose.position.y - fence_max_.y);

        double norm_z_min = fabs(agent_pose.position.z - fence_min_.z);
        double norm_z_max = fabs(agent_pose.position.z - fence_max_.z);

        geometry_msgs::msg::Point x_min_inf, x_max_inf, y_min_inf, y_max_inf, z_min_inf, z_max_inf;
        if (agent_pose.position.x > fence_min_.x) {
            x_min_inf.x = ((agent_pose.position.x - fence_min_.x)/norm_x_min) * fence_influence_function(norm_x_min);
        } else {
            x_min_inf.x = max_influence_;
        }

        if (agent_pose.position.x < fence_max_.x) {
            x_max_inf.x = ((agent_pose.position.x - fence_max_.x)/norm_x_max) * fence_influence_function(norm_x_max);
        } else {
            x_min_inf.x = -max_influence_;
        }
        
        if (agent_pose.position.y > fence_min_.y) {
            y_min_inf.y = ((agent_pose.position.y - fence_min_.y)/norm_y_min) * fence_influence_function(norm_y_min);
        } else {
            y_min_inf.y = max_influence_;
        } 

        if (agent_pose.position.y < fence_max_.y) {
            y_max_inf.y = ((agent_pose.position.y - fence_max_.y)/norm_y_max) * fence_influence_function(norm_y_max);
        } else {
            y_min_inf.y = -max_influence_;
        }

        if (agent_pose.position.z > fence_min_.z) {
            z_min_inf.z = ((agent_pose.position.z - fence_min_.z)/norm_z_min) * fence_influence_function(norm_z_min);
        } else {
            z_min_inf.z = max_influence_;
        } 

        if (agent_pose.position.z < fence_max_.z) {
            y_max_inf.z = ((agent_pose.position.z - fence_max_.z)/norm_z_max) * fence_influence_function(norm_z_max);
        } else {
            y_min_inf.z = -max_influence_;
        }

        //Push virtual fence influences onto the stack
        influence_vectors.push_back(x_min_inf);
        influence_vectors.push_back(x_max_inf);

        influence_vectors.push_back(y_min_inf);
        influence_vectors.push_back(y_max_inf);

        influence_vectors.push_back(z_min_inf);
        influence_vectors.push_back(z_max_inf);

        //Loop through relevant poses and compute their influence
        for (int i = 0; i < (int)obs_poses_.poses.size(); i++) {
            geometry_msgs::msg::Point obs_influence;

            //Only include X/Y influence since we don't allow Z overlap
            geometry_msgs::msg::Point obs_to_agent;
            obs_to_agent.x = agent_pose.position.x - obs_poses_.poses[i].position.x;
            obs_to_agent.y = agent_pose.position.y - obs_poses_.poses[i].position.y;
            obs_to_agent.z = 0.0;

            double obs_to_agent_norm = vector_norm(obs_to_agent);
            double obs_influence_mag = obs_influence_function(obs_to_agent_norm);

            obs_influence.x = (obs_to_agent.x/obs_to_agent_norm)*obs_influence_mag;
            obs_influence.y = (obs_to_agent.y/obs_to_agent_norm)*obs_influence_mag;
            obs_influence.z = 0.0;

            influence_vectors.push_back(obs_influence);
        }

        geometry_msgs::msg::Point influence_sum;
        for (int i = 0; i < (int)influence_vectors.size(); i++) {
            influence_sum = vector_sum(influence_sum, influence_vectors[i]);
        }

        //Add influence vectors to velocity command
        geometry_msgs::msg::Twist cmd_vel_out;
        cmd_vel_out.linear.x = cmd_vel_in.linear.x + influence_sum.x;
        cmd_vel_out.linear.y = cmd_vel_in.linear.y + influence_sum.y;
        cmd_vel_out.linear.z = cmd_vel_in.linear.z + influence_sum.z;

        cmd_vel_out.angular.z = cmd_vel_in.angular.z;

        //Return the safe velocity command to the controller
        return cmd_vel_out;
    }


    void BarrierFunctions::visualize_obstacles() {

        RCLCPP_INFO(node().get_logger(), "(BarrierFunctions) Safety visualization enabled.");

        //Precompute post colors
        std_msgs::msg::ColorRGBA obs_color;
        obs_color.a = 0.5;
        obs_color.r = 100.0;
        obs_color.b = 0.0;
        obs_color.g = 0.0;

        //Precompute post scales
        geometry_msgs::msg::Vector3 obs_scale;
        obs_scale.x = obs_scale.y = 1.0;
        obs_scale.z = 1.0;

        rclcpp::Time now = node().get_clock()->now();

        for (size_t i=0; i < obstacles_.size(); i++) {

            visualization_msgs::msg::Marker obs_marker;
            obs_marker.header.stamp = now;
            obs_marker.header.frame_id = "autonomy_park";
            obs_marker.action = visualization_msgs::msg::Marker::ADD;

            obs_marker.ns = "obstacles";
            obs_marker.id = i;
            obs_marker.type = visualization_msgs::msg::Marker::SPHERE;
            obs_marker.scale = obs_scale;
            obs_marker.color = obs_color;

            obs_marker.pose.position.x = obs_poses_.poses[i].position.x;
            obs_marker.pose.position.y = obs_poses_.poses[i].position.y;
            obs_marker.pose.position.z = obs_poses_.poses[i].position.z;
            obs_marker.pose.orientation.w = 1.0;

            obs_markers_.markers.push_back(obs_marker);
        }

        obs_viz_publisher_ = node().create_publisher<visualization_msgs::msg::MarkerArray>("obstacles", rclcpp::QoS(1));

        // Publish obstacle visualization at 10 Hz
        obs_viz_timer_ = node().create_wall_timer(100ms,
            [this]() {
                obs_viz_publisher_->publish(obs_markers_);
            }
        );

    }

    void BarrierFunctions::init_parameters() {
        //No defaults (aero_parameters): the enclosure comes from
        //aero_bringup/config/enclosure.yaml, the gains from
        //barrier_functions.yaml, the obstacle vehicles from the launch file
        fence_min_.x = aero_parameters::require<double>(node(), "enclosure.min_x_m");
        fence_max_.x = aero_parameters::require<double>(node(), "enclosure.max_x_m");
        fence_min_.y = aero_parameters::require<double>(node(), "enclosure.min_y_m");
        fence_max_.y = aero_parameters::require<double>(node(), "enclosure.max_y_m");
        fence_min_.z = aero_parameters::require<double>(node(), "enclosure.min_z_m");
        fence_max_.z = aero_parameters::require<double>(node(), "enclosure.max_z_m");
        max_influence_ = aero_parameters::require<double>(node(), "barrier_functions.max_influence_mps");
        fence_a_ = aero_parameters::require<double>(node(), "barrier_functions.fence_a");
        fence_b_ = aero_parameters::require<double>(node(), "barrier_functions.fence_b");
        fence_p_ = aero_parameters::require<double>(node(), "barrier_functions.fence_p_m");
        obs_a_ = aero_parameters::require<double>(node(), "barrier_functions.obstacle_a");
        obs_b_ = aero_parameters::require<double>(node(), "barrier_functions.obstacle_b");
        obs_p_ = aero_parameters::require<double>(node(), "barrier_functions.obstacle_p_m");
        enable_viz_ = aero_parameters::require<bool>(node(), "barrier_functions.enable_viz");
        //Comma-separated vehicle namespaces, possibly empty: a ROS parameter
        //cannot be an empty list
        const std::string obstacle_vehicles = aero_parameters::require<std::string>(node(), "barrier_functions.obstacle_vehicles");

        RCLCPP_WARN(node().get_logger(), "(BarrierFunctions) Virtual fence set to (%.4f, %.4f), (%.4f, %.4f), (%.4f, %.4f)",
            fence_min_.x, fence_max_.x, fence_min_.y, fence_max_.y, fence_min_.z, fence_max_.z);
        RCLCPP_WARN(node().get_logger(), "(BarrierFunctions) Safety influence gains set to: Fence=(%.4f, %.4f, %.4f), Obstacle=(%.4f, %.4f, %.4f)",
            fence_a_, fence_b_, fence_p_, obs_a_, obs_b_, obs_p_);

        std::stringstream stream(obstacle_vehicles);
        std::string obstacle;
        while (std::getline(stream, obstacle, ',')) {
            if (obstacle.empty()) continue;
            obstacles_.push_back(obstacle);
            obs_poses_.poses.emplace_back();
        }
        RCLCPP_INFO(node().get_logger(), "(BarrierFunctions) Obstacle vehicles: %s", obstacle_vehicles.empty() ? "none" : obstacle_vehicles.c_str());
    }
}
