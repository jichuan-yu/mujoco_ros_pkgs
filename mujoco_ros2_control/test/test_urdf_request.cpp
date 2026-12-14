#include <chrono>
#include <memory>
#include <stdexcept>
#include <thread>

#include <gtest/gtest.h>
#include <mujoco_ros2_control/mujoco_ros2_control.hpp>

namespace {
using namespace std::chrono_literals;

class UrdfRequest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		rclcpp::init(0, nullptr);
		plugin.node_                   = std::make_shared<rclcpp_lifecycle::LifecycleNode>("urdf_test_client");
		plugin.robot_description_node_ = "/urdf_test_server";
		plugin.executor_               = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
		plugin.executor_->add_node(plugin.node_->get_node_base_interface());
		server = std::make_shared<rclcpp::Node>("urdf_test_server");
		server->declare_parameter<std::string>("robot_description", "");
		plugin.executor_->add_node(server);
		worker = std::thread([this]() { plugin.executor_->spin(); });
		const auto deadline = std::chrono::steady_clock::now() + 2s;
		while (!plugin.executor_->is_spinning() && std::chrono::steady_clock::now() < deadline) {
			std::this_thread::sleep_for(1ms);
		}
		ASSERT_TRUE(plugin.executor_->is_spinning());
	}

	void TearDown() override
	{
		rclcpp::shutdown();
		if (worker.joinable()) {
			worker.join();
		}
	}

	mujoco_ros2_control::MujocoRos2ControlPluginPrivate plugin;
	rclcpp::Node::SharedPtr server;
	std::thread worker;
};

TEST_F(UrdfRequest, ReadsDelayedDescriptionWithRunningExecutor)
{
	const std::string urdf = "<robot name='test'/>";
	auto timer = server->create_wall_timer(250ms, [this, urdf]() {
		server->set_parameter(rclcpp::Parameter("robot_description", urdf));
	});
	EXPECT_EQ(plugin.getURDF(), urdf);
	EXPECT_TRUE(plugin.executor_->is_spinning());
}

TEST_F(UrdfRequest, MissingServerTimesOutWithPausedSimulationClock)
{
	plugin.node_->set_parameter(rclcpp::Parameter("use_sim_time", true));
	plugin.robot_description_node_ = "/urdf_test_missing_server";
	const auto start = std::chrono::steady_clock::now();
	EXPECT_THROW(plugin.getURDF(), std::runtime_error);
	const auto elapsed = std::chrono::steady_clock::now() - start;
	EXPECT_GE(elapsed, 14s);
	EXPECT_LT(elapsed, 18s);
}
} // namespace
