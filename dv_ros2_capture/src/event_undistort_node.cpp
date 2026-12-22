#include "../include/dv_ros2_capture/event_undistortion.hpp"

#include <dv_ros2_messaging/messaging.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <memory>
#include <string>

namespace dv_capture_node {

/// Undistorts a recorded event stream with the same calibration and lookup as the capture node.
class EventUndistortNode : public rclcpp::Node {
public:
	explicit EventUndistortNode(const rclcpp::NodeOptions &options) : rclcpp::Node("event_undistort_node", options) {
		const auto inputTopic  = this->declare_parameter("input_topic", std::string("events"));
		const auto outputTopic = this->declare_parameter("output_topic", std::string("events_undistorted"));
		const auto path        = this->declare_parameter("calibration_file", std::string(""));
		if (path.empty()) {
			throw std::invalid_argument("calibration_file is required: an OpenCV FileStorage calibration");
		}
		mCalibration = readOpenCvCalibration(path);

		const auto &K = mCalibration.cameraMatrix;
		RCLCPP_INFO(this->get_logger(), "Loaded OpenCV calibration [%s]: f=(%.1f, %.1f), c=(%.1f, %.1f), %s.",
			path.c_str(), K.at<double>(0, 0), K.at<double>(1, 1), K.at<double>(0, 2), K.at<double>(1, 2),
			mCalibration.fisheye ? "fisheye" : "plumb-bob");

		// Reliable, matching the capture node's /events.
		mPublisher  = this->create_publisher<dv_ros2_msgs::PackedEventsMessage>(outputTopic, 100);
		mSubscriber = this->create_subscription<dv_ros2_msgs::PackedEventsMessage>(
			inputTopic, 100, [this](const dv_ros2_msgs::PackedEventsMessage::ConstSharedPtr &events) {
				this->onEvents(events);
			});

		RCLCPP_INFO(this->get_logger(), "Undistorting %s -> %s", inputTopic.c_str(), outputTopic.c_str());
	}

private:
	/// Built on the first message, in case the calibration lacks a resolution.
	void buildMap(const cv::Size &sensor) {
		if (!mCalibration.resolution.empty() && mCalibration.resolution != sensor) {
			throw std::invalid_argument("Calibration resolution does not match the event stream");
		}
		auto undistortion
			= buildUndistortionMap(mCalibration.cameraMatrix, mCalibration.distortion, sensor, mCalibration.fisheye);
		mRemap = std::move(undistortion.remap);

		const auto &Knew = undistortion.newCameraMatrix;
		RCLCPP_INFO(this->get_logger(), "Rectified %dx%d frame: f=(%.1f, %.1f), c=(%.1f, %.1f).", sensor.width,
			sensor.height, Knew.at<double>(0, 0), Knew.at<double>(1, 1), Knew.at<double>(0, 2), Knew.at<double>(1, 2));
	}

	void onEvents(const dv_ros2_msgs::PackedEventsMessage::ConstSharedPtr &msg) {
		if (mPublisher->get_subscription_count() == 0 || msg->words.empty()) {
			return;
		}
		try {
			const auto events = dv_ros2_msgs::toEventStore(*msg);
			const cv::Size sensor(static_cast<int>(msg->width), static_cast<int>(msg->height));
			if (mRemap.width() != sensor.width || mRemap.height() != sensor.height) {
				buildMap(sensor);
			}
			dv_ros2_msgs::packEvents(
				events, sensor,
				[&](dv_ros2_msgs::PackedEventsMessage &&out) {
					out.header.frame_id = msg->header.frame_id;
					mPublisher->publish(std::make_unique<dv_ros2_msgs::PackedEventsMessage>(std::move(out)));
				},
				mRemap);
		}
		catch (const std::invalid_argument &error) {
			RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s", error.what());
		}
	}

	OpenCvCalibration mCalibration;
	PixelRemap mRemap;
	rclcpp::Publisher<dv_ros2_msgs::PackedEventsMessage>::SharedPtr mPublisher;
	rclcpp::Subscription<dv_ros2_msgs::PackedEventsMessage>::SharedPtr mSubscriber;
};

} // namespace dv_capture_node

RCLCPP_COMPONENTS_REGISTER_NODE(dv_capture_node::EventUndistortNode)
