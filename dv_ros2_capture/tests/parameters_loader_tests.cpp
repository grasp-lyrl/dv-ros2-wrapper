#include <dv_ros2_capture/parameters_loader.hpp>
#include <gtest/gtest.h>

namespace {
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
	EXPECT_FALSE(node.set_parameter(rclcpp::Parameter("mipiTimeoutUs", 2000)).successful);
}

TEST_F(CaptureParameters, AcceptsStartupOverride) {
	rclcpp::NodeOptions options;
	options.append_parameter_override("mipiTimeoutUs", 2000);
	rclcpp::Node node("capture_override", options);
	EXPECT_EQ(dv_ros2_node::ParametersLoader(node).getParams().mipiTimeoutUs, 2000);
}

TEST_F(CaptureParameters, RejectsNonpositiveTimeout) {
	for (const auto timeout : {0, -1}) {
		rclcpp::NodeOptions options;
		options.append_parameter_override("mipiTimeoutUs", timeout);
		rclcpp::Node node("capture_invalid", options);
		EXPECT_THROW((void) dv_ros2_node::ParametersLoader(node), std::invalid_argument);
	}
}
} // namespace
