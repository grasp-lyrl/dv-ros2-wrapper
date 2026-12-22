#include <dv_ros2_capture/parameters_loader.hpp>
#include <dv_ros2_capture/queue_diagnostics.hpp>

#include <gtest/gtest.h>

namespace {
TEST(QueueDiagnostics, DetectsMissingImuAtStartupAndDuringCapture) {
	using namespace std::chrono_literals;
	dv_capture_node::ImuWatchdog monitor;
	const auto start = monitor.lastActivity;
	EXPECT_TRUE(monitor.update(false, 1ms, start + 1s));
	EXPECT_FALSE(monitor.update(true, 1ms, start + 2s));
	EXPECT_FALSE(monitor.update(false, 1ms, start + 2100ms));
	EXPECT_TRUE(monitor.update(false, 1ms, start + 3s));
	EXPECT_FALSE(monitor.update(true, 1ms, start + 4s));
	EXPECT_FALSE(monitor.update(false, 2s, start + 5s));
	EXPECT_TRUE(monitor.update(false, 2s, start + 8s));
}

TEST(QueueDiagnostics, ReportsNewLossThenRetainsTotals) {
	using Status = diagnostic_msgs::msg::DiagnosticStatus;
	struct Statistics {
		uint64_t queuedPackets = 0, capacity = 256, peakPackets = 256;
		uint64_t receivedPackets = 0, receivedSamples = 0, overwrittenPackets = 0, overwrittenSamples = 0;
	};
	const Statistics initial{};
	EXPECT_EQ(dv_capture_node::queueStatus(initial, initial, true).level, Status::OK);
	EXPECT_EQ(dv_capture_node::queueStatus(initial, initial, true, true).level, Status::STALE);
	EXPECT_EQ(dv_capture_node::queueStatus(initial, initial, false, true).level, Status::ERROR);
	auto stats               = initial;
	stats.receivedSamples    = 20000;
	stats.overwrittenPackets = 2;
	stats.overwrittenSamples = 14000;
	auto warning             = dv_capture_node::queueStatus(stats, initial, true);
	EXPECT_EQ(warning.level, Status::WARN);
	auto recovered = dv_capture_node::queueStatus(stats, stats, true);
	EXPECT_EQ(recovered.level, Status::OK);
	EXPECT_EQ(dv_capture_node::queueStatus(stats, stats, false).level, Status::ERROR);
	const auto value = [](const Status &status, std::string_view key) -> std::string {
		for (const auto &entry : status.values) {
			if (entry.key == key)
				return entry.value;
		}
		return {};
	};
	EXPECT_EQ(value(warning, "new_overwritten_samples"), "14000");
	EXPECT_EQ(value(warning, "new_received_samples"), "20000");
	EXPECT_EQ(value(recovered, "new_received_samples"), "0");
	EXPECT_EQ(value(recovered, "new_overwritten_samples"), "0");
	EXPECT_EQ(value(recovered, "overwritten_samples"), "14000");
}

class CaptureParameters : public testing::Test {
protected:
	static void SetUpTestSuite() {
		rclcpp::init(0, nullptr);
	}

	static void TearDownTestSuite() {
		rclcpp::shutdown();
	}
};

TEST_F(CaptureParameters, DefaultMipiTimeoutIsIndependentOfPacketInterval) {
	rclcpp::Node node("capture_defaults");
	const auto params = dv_ros2_node::ParametersLoader(node).getParams();
	EXPECT_EQ(params.mipiTimeoutUs, 250);
	EXPECT_EQ(params.timeIncrement, 1000);
	EXPECT_FALSE(params.useQueueNotifications);
	EXPECT_TRUE(params.lowLatencyImu);
	EXPECT_FALSE(node.set_parameter(rclcpp::Parameter("lowLatencyImu", false)).successful);
	EXPECT_FALSE(node.set_parameter(rclcpp::Parameter("mipiTimeoutUs", 2000)).successful);
	EXPECT_FALSE(node.set_parameter(rclcpp::Parameter("timeIncrement", 2000)).successful);
	EXPECT_FALSE(node.set_parameter(rclcpp::Parameter("imuGyroDataRate", "1600Hz")).successful);
	EXPECT_TRUE(node.set_parameter(rclcpp::Parameter("noiseFiltering", true)).successful);
}

TEST_F(CaptureParameters, AcceptsStartupOverride) {
	rclcpp::NodeOptions options;
	options.append_parameter_override("mipiTimeoutUs", 2000);
	options.append_parameter_override("useQueueNotifications", true);
	options.append_parameter_override("lowLatencyImu", false);
	rclcpp::Node node("capture_override", options);
	const auto params = dv_ros2_node::ParametersLoader(node).getParams();
	EXPECT_EQ(params.mipiTimeoutUs, 2000);
	EXPECT_TRUE(params.useQueueNotifications);
	EXPECT_FALSE(params.lowLatencyImu);
}

TEST_F(CaptureParameters, RejectsNonpositiveTimeout) {
	for (const auto timeout : {0, -1}) {
		rclcpp::NodeOptions options;
		options.append_parameter_override("mipiTimeoutUs", timeout);
		rclcpp::Node node("capture_invalid", options);
		EXPECT_THROW((void) dv_ros2_node::ParametersLoader(node), std::invalid_argument);
	}
}

TEST_F(CaptureParameters, RejectsInvalidPacketIntervalBeforeOpeningDevice) {
	for (const int64_t interval : {0LL, -1LL, 4'294'967'297LL}) {
		rclcpp::NodeOptions options;
		options.append_parameter_override("timeIncrement", interval);
		rclcpp::Node node("capture_bad_interval", options);
		EXPECT_THROW((void) dv_ros2_node::ParametersLoader(node), std::invalid_argument);
	}
}
} // namespace
