// Optional profiling harness. Load the installed component like a component
// container, or run just the subscriber against a separate driver process.
#include <class_loader/class_loader.hpp>
#include <dv_ros2_msgs/msg/packed_events.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <chrono>
#include <fstream>
#include <iostream>
#include <vector>

using namespace std::chrono;
using Events = dv_ros2_msgs::msg::PackedEvents;
using Imu = sensor_msgs::msg::Imu;

struct Sample {
	int64_t arrival, first, last, source;
	size_t count;
	bool imu;
};

static int64_t micros(const builtin_interfaces::msg::Time &stamp) {
	return int64_t(stamp.sec) * 1'000'000 + stamp.nanosec / 1000;
}

// Zero in the intra-process path. DDS source time is distinct from camera time.
static int64_t sourceTime(const rclcpp::MessageInfo &info) {
	const auto &rmw = info.get_rmw_message_info();
	return rmw.from_intra_process ? 0 : rmw.source_timestamp / 1000;
}

int main(int argc, char **argv) {
	rclcpp::init(argc, argv);
	auto args = rclcpp::remove_ros_arguments(argc, argv);
	if (args.size() != 4) {
		std::cerr << "usage: probe LIBRARY_OR_DASH both|events|imu|none OUTPUT.csv [--ros-args ...]\n";
		return 2;
	}
	const auto &mode = args.at(2);
	rclcpp::NodeOptions options;
	options.use_intra_process_comms(true);
	std::shared_ptr<class_loader::ClassLoader> loader;
	rclcpp_components::NodeInstanceWrapper capture;
	rclcpp::executors::SingleThreadedExecutor executor;
	if (args.at(1) != "-") {
		loader = std::make_shared<class_loader::ClassLoader>(args.at(1));
		using Factory = rclcpp_components::NodeFactory;
		auto factory = loader->createInstance<Factory>(loader->getAvailableClasses<Factory>().at(0));
		capture = factory->create_node_instance(options);
		executor.add_node(capture.get_node_base_interface());
	}
	std::vector<Sample> rows;
	rows.reserve(64000);
	rclcpp::Node::SharedPtr node;
	rclcpp::Subscription<Events>::SharedPtr events;
	rclcpp::Subscription<Imu>::SharedPtr imu;
	const auto now = [] { return duration_cast<microseconds>(system_clock::now().time_since_epoch()).count(); };
	if (mode != "none") {
		node = std::make_shared<rclcpp::Node>("profile_subscriber", options);
		executor.add_node(node);
	}
	if (mode == "events" || mode == "both") {
		events = node->create_subscription<Events>("events", 1000,
			[&](Events::ConstSharedPtr packet, const rclcpp::MessageInfo &info) {
				const auto arrival = now();
				const auto first = micros(packet->header.stamp);
				auto last = first;
				for (auto word : packet->words) {
					last += word >> 21;
				}
				rows.push_back({arrival, first, last, sourceTime(info), packet->words.size(), false});
			});
	}
	if (mode == "imu" || mode == "both") {
		imu = node->create_subscription<Imu>("imu", 1000,
			[&](Imu::ConstSharedPtr sample, const rclcpp::MessageInfo &info) {
				const auto arrival = now();
				const auto stamp = micros(sample->header.stamp);
				rows.push_back({arrival, stamp, stamp, sourceTime(info), 1, true});
			});
	}
	std::cout << "READY" << std::endl;
	executor.spin();
	// Keep file I/O outside the measured period.
	std::ofstream file(args.at(3));
	file << "arrival,first,last,source,count,imu\n";
	for (const auto &r : rows) {
		file << r.arrival << ',' << r.first << ',' << r.last << ',' << r.source
			 << ',' << r.count << ',' << r.imu << '\n';
	}
	return file.good() ? 0 : 1;
}
