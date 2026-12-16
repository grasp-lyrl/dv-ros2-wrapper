#include <dv-processing/processing.hpp>

#include <dv_ros2_messaging/messaging.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <chrono>

namespace dv_visualization_node {

class VisualizationNode : public rclcpp::Node {
public:
	explicit VisualizationNode(const rclcpp::NodeOptions &options) :
		rclcpp::Node("visualization_node", options) {
		using namespace std::chrono_literals;
		framePublisher_ = this->create_publisher<dv_ros2_msgs::ImageMessage>("image", 10);

		// ConstSharedPtr lets subscribers share one intra-process buffer instead of copying.
		const auto format = declare_parameter<std::string>("event_format", "packed");
		if (format == "packed") {
			subscribe<dv_ros2_msgs::PackedEventsMessage>();
		}
		else if (format == "legacy") {
			subscribe<dv_ros2_msgs::EventArrayMessage>();
		}
		else {
			throw std::invalid_argument("event_format must be packed or legacy");
		}

		slicer_.doEveryTimeInterval(33ms, [this](const dv::EventStore &events) {
			if (visualizer_ != nullptr) {
				cv::Mat image                 = visualizer_->generateImage(events);
				dv_ros2_msgs::ImageMessage msg = dv_ros2_msgs::toRosImageMessage(image);
				msg.header.stamp              = dv_ros2_msgs::toRosTime(events.getLowestTime());
				framePublisher_->publish(msg);
			}
		});
	}

private:
	template<class Message>
	void subscribe() {
		eventSubscriber_ = create_subscription<Message>("events", 200,
			[this](typename Message::ConstSharedPtr events) {
				try {
					// Both overloads recover individual event times in camera microseconds.
					auto store = dv_ros2_msgs::toEventStore(*events);
					if (store.isEmpty()) {
						return;
					}
					if (!visualizer_) {
						visualizer_ = std::make_unique<dv::visualization::EventVisualizer>(
							cv::Size(events->width, events->height));
					}
					slicer_.accept(store);
				}
				catch (const std::exception &exception) {
					RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s", exception.what());
				}
			});
	}

	dv::EventStreamSlicer slicer_;
	std::unique_ptr<dv::visualization::EventVisualizer> visualizer_ = nullptr;
	rclcpp::Publisher<dv_ros2_msgs::ImageMessage>::SharedPtr framePublisher_;
	rclcpp::SubscriptionBase::SharedPtr eventSubscriber_;
};

} // namespace dv_visualization_node

RCLCPP_COMPONENTS_REGISTER_NODE(dv_visualization_node::VisualizationNode)
