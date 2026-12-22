// CPU cost of individual stages, independent of camera scene and DDS scheduling.
#include <dv_ros2_messaging/messaging.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <algorithm>
#include <array>
#include <ctime>
#include <iostream>

using namespace dv_ros2_msgs;

static int64_t threadNs() {
	timespec t{};
	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
	return t.tv_sec * 1'000'000'000LL + t.tv_nsec;
}

// Force materialization of each result, including the output buffer.
template<class T> void consume(const T &result) {
	asm volatile("" : : "g"(&result) : "memory");
}

template<class Fn> void measure(int n, const char *label, Fn fn) {
	const int iterations = std::max(100, 500000 / n);
	std::array<double, 7> samples;
	for (int i = 0; i < 10; ++i) {
		fn();
	}
	for (auto &ns : samples) {
		const auto start = threadNs();
		for (int i = 0; i < iterations; ++i) {
			fn();
		}
		ns = static_cast<double>(threadNs() - start) / iterations;
	}
	std::sort(samples.begin(), samples.end());
	const double median = samples[samples.size() / 2];
	std::cout << n << ',' << label << ',' << median << ',' << median / n << '\n';
}

int main() {
	std::cout << "events,stage,ns_per_packet,ns_per_event\n";
	for (int n : {64, 256, 1024, 4096, 16384}) {
		dv::EventStore store;
		for (int i = 0; i < n; ++i) {
			store.emplace_back(1'700'000'000'999'999LL + i * 1000 / n, i % 640, i % 480, i % 2);
		}
		PackedEventsMessage packet;
		const cv::Size size(640, 480);
		packEvents(store, size, [&](auto &&message) { packet = std::move(message); });
		packet.header.frame_id = "camera";
		measure(n, "pack", [&] {
			packEvents(store, size, [](auto &&message) { consume(message); });
		});
		const std::vector<dv::Event> contiguous(store.begin(), store.end());
		measure(n, "pack_contiguous", [&] {
			packEvents(contiguous, size, [](auto &&message) {
				consume(message);
			});
		});
		measure(n, "to_event_store", [&] { consume(toEventStore(packet)); });
		measure(n, "scan_words", [&] {
			int64_t end = toDvTime(packet.header.stamp);
			size_t positive = 0;
			for (uint32_t word : packet.words) {
				end += word >> 21;
				positive += (word >> 20) & 1;
			}
			consume(end);
			consume(positive);
		});
		rclcpp::Serialization<PackedEventsMessage> codec;
		rclcpp::SerializedMessage bytes;
		measure(n, "serialize_reuse_buffer", [&] {
			codec.serialize_message(&packet, &bytes);
			consume(bytes);
		});
		measure(n, "deserialize_new_message", [&] {
			PackedEventsMessage output;
			codec.deserialize_message(&bytes, &output);
			consume(output);
		});
	}
}
