#include "mujoco_ros2_control/mujoco_ros2_control.hpp"

#include <chrono>
#include <future>
#include <stdexcept>
#include <thread>

namespace mujoco_ros2_control {

std::string MujocoRos2ControlPluginPrivate::getURDF() const
{
	using namespace std::chrono_literals;
	// Simulation time may be paused throughout startup.
	const auto deadline = std::chrono::steady_clock::now() + 15s;
	const auto context  = node_->get_node_base_interface()->get_context();
	auto client = std::make_shared<rclcpp::AsyncParametersClient>(node_, robot_description_node_);
	while (rclcpp::ok(context) && std::chrono::steady_clock::now() < deadline) {
		if (!client->wait_for_service(100ms)) {
			continue;
		}

		// The environment already spins the plugin node. Only wait for its response here.
		auto response = client->get_parameters({ robot_description_ });
		while (response.wait_for(100ms) != std::future_status::ready) {
			if (!rclcpp::ok(context) || std::chrono::steady_clock::now() >= deadline) {
				throw std::runtime_error("Interrupted or timed out waiting for " + robot_description_node_ +
				                         " to return " + robot_description_);
			}
		}

		const auto &values = response.get();
		if (values.size() == 1 && values.front().get_type() == rclcpp::ParameterType::PARAMETER_STRING &&
		    !values.front().as_string().empty()) {
			RCLCPP_INFO(node_->get_logger(), "Received URDF from %s", robot_description_node_.c_str());
			return values.front().as_string();
		}
		std::this_thread::sleep_for(100ms);
	}
	throw std::runtime_error("Interrupted or timed out waiting for a non-empty " + robot_description_ +
	                         " from " + robot_description_node_);
}

} // namespace mujoco_ros2_control
