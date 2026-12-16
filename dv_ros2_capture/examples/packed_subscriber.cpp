#include <dv_ros2_msgs/msg/packed_events.hpp>
#include <rclcpp/rclcpp.hpp>

#include <cinttypes>

// Only rclcpp and dv_ros2_msgs are required for this path.
class PackedSubscriber : public rclcpp::Node {
	using Packet = dv_ros2_msgs::msg::PackedEvents;

public:
	PackedSubscriber() : Node("packed_subscriber") {
		// ConstSharedPtr lets composed subscribers share the same packet.
		subscription_ = create_subscription<Packet>("events", 100,
			[this](Packet::ConstSharedPtr packet) { process(*packet); });
	}

private:
	void process(const Packet &packet) {
		if (packet.words.empty()) {
			return;
		}
		if ((packet.words.front() >> 21) != 0 || packet.width > 1024 || packet.height > 1024) {
			RCLCPP_WARN(get_logger(), "Invalid packed header");
			return;
		}

		// Reset at every packet. A lost packet never affects the next one's clock.
		const auto &stamp = packet.header.stamp;
		int64_t timeUs = static_cast<int64_t>(stamp.sec) * 1'000'000 + stamp.nanosec / 1000;
		size_t positive = 0;
		for (const uint32_t word : packet.words) {
			const auto x = word & 1023u;
			const auto y = (word >> 10) & 1023u;
			const bool polarity = (word >> 20) & 1u;
			timeUs += word >> 21;
			if (x >= packet.width || y >= packet.height) {
				RCLCPP_WARN(get_logger(), "Event outside sensor bounds");
				return;
			}
			// Process (x, y, polarity, timeUs) here without allocating an event array.
			positive += polarity;
		}
		RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
			"Latest packet has %zu events (%zu positive), last timestamp %" PRId64 " us",
			packet.words.size(), positive, timeUs);
	}

	rclcpp::Subscription<Packet>::SharedPtr subscription_;
};

int main(int argc, char **argv) {
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<PackedSubscriber>());
	rclcpp::shutdown();
}
