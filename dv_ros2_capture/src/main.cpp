#include <dv_ros2_capture/capture_node.hpp>

#include <chrono>
#include <cstdlib>
#include <exception>

using namespace dv_capture_node;

int main(int argc, char **argv) {
	using namespace std::chrono_literals;

	// Initialize ROS2
	rclcpp::init(argc, argv);

	try {
		// Destroy the executor, then the camera and its publisher threads, before ROS shutdown.
		auto node = std::make_shared<CaptureNode>(rclcpp::NodeOptions());
		rclcpp::executors::SingleThreadedExecutor executor;
		executor.add_node(node);
		while (rclcpp::ok() && node->isRunning()) {
			executor.spin_once(20ms);
		}
	}
	catch (const std::exception &error) {
		// A missing or busy serial is recoverable by the per-camera launch supervisor.
		RCLCPP_ERROR(rclcpp::get_logger("dv_capture"), "Capture failed: %s", error.what());
		rclcpp::shutdown();
		return EXIT_FAILURE;
	}

	rclcpp::shutdown();
	return 0;
}
