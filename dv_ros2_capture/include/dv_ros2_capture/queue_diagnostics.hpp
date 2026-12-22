#pragma once

#include <dv_ros2_capture/parameters_loader.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <memory>
#include <string>
#include <utility>

namespace dv_capture_node {

// A quiet scene or an idle trigger can legitimately produce no samples.
// A running IMU is periodic even in a completely dark scene.
struct ImuWatchdog {
	using Clock                    = std::chrono::steady_clock;
	Clock::time_point lastActivity = Clock::now();
	bool stale                     = false;

	bool update(bool received, std::chrono::microseconds packetInterval, Clock::time_point now) {
		if (received) {
			lastActivity = now;
		}
		// Allow long configured packet intervals and late timer callbacks.
		stale = now - lastActivity >= std::max(std::chrono::microseconds{500'000}, 2 * packetInterval);
		return stale;
	}
};

template<class Statistics>
diagnostic_msgs::msg::DiagnosticStatus queueStatus(
	const Statistics &current, const Statistics &previous, const bool running, const bool imuStale = false) {
	using Status = diagnostic_msgs::msg::DiagnosticStatus;
	Status status;
	status.values.reserve(9);
	const auto add = [&](const char *key, const uint64_t value) {
		auto &entry = status.values.emplace_back();
		entry.key   = key;
		entry.value = std::to_string(value);
	};
	add("queued_packets", current.queuedPackets);
	add("capacity_packets", current.capacity);
	add("peak_packets", current.peakPackets);
	add("received_packets", current.receivedPackets);
	add("received_samples", current.receivedSamples);
	add("new_received_samples", current.receivedSamples - previous.receivedSamples);
	add("overwritten_packets", current.overwrittenPackets);
	add("overwritten_samples", current.overwrittenSamples);
	add("new_overwritten_samples", current.overwrittenSamples - previous.overwrittenSamples);
	if (!running) {
		status.level   = Status::ERROR;
		status.message = "Capture stopped";
	}
	else if (imuStale) {
		status.level   = Status::STALE;
		status.message = "No new IMU samples";
	}
	else if (current.overwrittenPackets != previous.overwrittenPackets) {
		status.level   = Status::WARN;
		status.message = "Input queue overflow";
	}
	else {
		status.level   = Status::OK;
		status.message = "No new input queue overflow";
	}
	return status;
}

// Take one consistent snapshot per second. No logging, ROS calls or string
// formatting on the USB producer thread or under the camera's queue lock.
template<class Camera>
rclcpp::TimerBase::SharedPtr startQueueDiagnostics(
	rclcpp::Node &node, Camera &camera, const dv_ros2_node::Params &params, const std::atomic<bool> &running) {
	if constexpr (requires { camera.getBufferStatistics(); }) {
		using Array    = diagnostic_msgs::msg::DiagnosticArray;
		using Snapshot = decltype(camera.getBufferStatistics());
		struct ReportState {
			Snapshot previous{};
			ImuWatchdog imuWatchdog;
		};
		auto publisher = node.create_publisher<Array>("diagnostics", 5);
		return node.create_wall_timer(std::chrono::seconds(1),
			[&node, &camera, &running, publisher, params, state = std::make_shared<ReportState>()] {
				auto &[previous, imuWatchdog] = *state;
				const auto snapshot           = camera.getBufferStatistics();
				Array message;
				message.status.reserve(4);
				message.header.stamp = node.now();
				const auto device    = camera.getCameraName();
				const auto report
					= [&](const char *stream, const auto &current, const auto &last, const bool imuStale = false) {
						  auto status        = queueStatus(current, last, running.load(), imuStale);
						  status.hardware_id = device;
						  status.name        = std::string(node.get_fully_qualified_name()) + "/" + stream;
						  if (current.overwrittenPackets != last.overwrittenPackets) {
							  RCLCPP_WARN(node.get_logger(),
								  "%s %s input queue overflow: %lu packets, %lu samples overwritten since last check",
								  device.c_str(), stream,
								  static_cast<unsigned long>(current.overwrittenPackets - last.overwrittenPackets),
								  static_cast<unsigned long>(current.overwrittenSamples - last.overwrittenSamples));
						  }
						  message.status.push_back(std::move(status));
					  };
				if (params.events) {
					report("events", snapshot.events, previous.events);
				}
				if (params.imu) {
					const bool wasStale = imuWatchdog.stale;
					const bool stale = imuWatchdog.update(snapshot.imu.receivedSamples != previous.imu.receivedSamples,
						std::chrono::microseconds{params.timeIncrement}, ImuWatchdog::Clock::now());
					if (running && stale != wasStale) {
						if (stale) {
							RCLCPP_ERROR(node.get_logger(), "%s: no new IMU samples. Check the camera and USB link.",
								device.c_str());
						}
						else {
							RCLCPP_INFO(node.get_logger(), "%s: IMU input resumed.", device.c_str());
						}
					}
					report("imu", snapshot.imu, previous.imu, stale);
				}
				if (params.frames) {
					report("frames", snapshot.frames, previous.frames);
				}
				if (params.triggers) {
					report("triggers", snapshot.triggers, previous.triggers);
				}
				previous = snapshot;
				publisher->publish(message);
			});
	}
	else {
		RCLCPP_WARN(node.get_logger(),
			"Live input queue diagnostics unavailable. Rebuild with dv-processing supporting getBufferStatistics().");
		return {};
	}
}

} // namespace dv_capture_node
