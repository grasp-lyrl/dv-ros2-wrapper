#include <dv_ros2_messaging/messaging.hpp>

#include <gtest/gtest.h>

TEST(DvRosMessagingTests, TimestampConversionTests) {
	int64_t someTime               = 1644507922'623652;
	builtin_interfaces::msg::Time rosTime = dv_ros2_msgs::toRosTime(someTime);
	EXPECT_EQ(rosTime.sec, 1644507922);
	EXPECT_EQ(rosTime.nanosec, 623652000u);
	int64_t dvTime = dv_ros2_msgs::toDvTime(rosTime);
	EXPECT_EQ(dvTime, someTime);
}

TEST(DvRosMessagingTests, GrayImageConversionTests) {
	cv::Mat gray     = cv::Mat::ones(cv::Size(100, 100), CV_8UC1);
	int64_t someTime = 1644507922'623652;
	dv::Frame frame  = dv::Frame(someTime, gray);
	auto rosMsg      = dv_ros2_msgs::frameToRosImageMessage(frame);
	EXPECT_EQ(rosMsg.header.stamp.sec, 1644507922);
	EXPECT_EQ(rosMsg.header.stamp.nanosec, 623652000u);
	EXPECT_EQ(rosMsg.width, 100u);
	EXPECT_EQ(rosMsg.height, 100u);
	EXPECT_EQ(rosMsg.encoding, sensor_msgs::image_encodings::MONO8);
	EXPECT_EQ(rosMsg.data.front(), 1);
}

TEST(DvRosMessagingTests, ColorImageConversionTests) {
	cv::Mat color    = cv::Mat::ones(cv::Size(100, 100), CV_8UC3);
	int64_t someTime = 1644507922'623652;
	dv::Frame frame  = dv::Frame(someTime, color);
	auto rosMsg      = dv_ros2_msgs::frameToRosImageMessage(frame);
	EXPECT_EQ(rosMsg.header.stamp.sec, 1644507922);
	EXPECT_EQ(rosMsg.header.stamp.nanosec, 623652000u);
	EXPECT_EQ(rosMsg.width, 100u);
	EXPECT_EQ(rosMsg.height, 100u);
	EXPECT_EQ(rosMsg.encoding, sensor_msgs::image_encodings::BGR8);
	EXPECT_EQ(rosMsg.data.front(), 1);
}

TEST(DvRosMessagingTests, InvalidImageConversionTests) {
	cv::Mat floatingImage = cv::Mat::ones(cv::Size(100, 100), CV_32FC3);
	int64_t someTime      = 1644507922'623652;
	dv::Frame frame       = dv::Frame(someTime, floatingImage);
	EXPECT_ANY_THROW(dv_ros2_msgs::frameToRosImageMessage(frame));
}

TEST(DvRosMessagingTests, EventStoreConversions) {
	dv::EventStore events;
	int64_t someTime = 1644507922'623652;
	events.emplace_back(someTime, 0, 0, true);
	events.emplace_back(someTime + 1000, 0, 0, true);
	events.emplace_back(someTime + 2000, 0, 0, true);
	events.emplace_back(someTime + 3000, 0, 0, true);

	const auto rosEvents = dv_ros2_msgs::toRosEventsMessage(events, cv::Size(100, 100));

	dv::EventStore eventsBack = dv_ros2_msgs::toEventStore(rosEvents);

	EXPECT_EQ(rosEvents.events.size(), events.size());
	EXPECT_EQ(eventsBack.size(), events.size());
	EXPECT_EQ(eventsBack.getLowestTime(), events.getLowestTime());
	EXPECT_EQ(eventsBack.getHighestTime(), events.getHighestTime());
	for (size_t i = 0; i < eventsBack.size(); i++) {
		EXPECT_EQ(eventsBack.at(i).timestamp(), events.at(i).timestamp());
		EXPECT_EQ(eventsBack.at(i).x(), events.at(i).x());
		EXPECT_EQ(eventsBack.at(i).y(), events.at(i).y());
		EXPECT_EQ(eventsBack.at(i).polarity(), events.at(i).polarity());
	}
}

// Run all the tests that were declared with TEST()
int main(int argc, char **argv) {
	testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}

TEST(DvRosMessagingTests, PackedRoundTrip) {
	dv::EventStore events;
	constexpr int64_t start = 1'700'000'000'999'999;
	for (const auto delta : {0, 0, 1, 2048, 4096, 10000000}) {
		events.emplace_back(start + delta, 1023, delta % 1024, delta != 0);
	}
	size_t index = 0, packets = 0;
	auto check = [&](const dv_ros2_msgs::PackedEventsMessage &msg) {
		++packets;
		EXPECT_EQ(msg.words.front() >> 21, 0u);
		for (const auto &event : dv_ros2_msgs::toEventStore(msg)) {
			const auto &original = events.at(index++);
			EXPECT_EQ(event.timestamp(), original.timestamp());
			EXPECT_EQ(event.x(), original.x());
			EXPECT_EQ(event.y(), original.y());
			EXPECT_EQ(event.polarity(), original.polarity());
		}
	};
	dv_ros2_msgs::packEvents({}, {640, 480}, check);
	dv_ros2_msgs::packEvents(events, {1024, 1024}, check);
	EXPECT_EQ(packets, 3u);
	EXPECT_EQ(index, events.size());
	EXPECT_THROW(dv_ros2_msgs::packEvents(events, cv::Size(1025, 1024), check), std::invalid_argument);
	EXPECT_THROW(dv_ros2_msgs::packEvents(events, cv::Size(640, 480), check), std::invalid_argument);
}

TEST(DvRosMessagingTests, ImuTimeOffsetAndRepeatedStamps) {
	dv::IMU sample{};
	sample.timestamp = 10;
	for (const auto offset : {-50, 0, 20}) {
		const auto msg = dv_ros2_msgs::toRosImuMessage(sample, offset);
		EXPECT_EQ(msg.orientation_covariance[0], -1.);
		EXPECT_LT(msg.header.stamp.nanosec, 1000000000u);
		EXPECT_EQ(dv_ros2_msgs::toDvTime(msg.header.stamp), 10 - offset);
	}
	std::vector<int64_t> times;
	auto append = [&](const auto &imu) { times.push_back(imu.timestamp); };
	std::vector<dv::IMU> run(3, sample);
	dv_ros2_msgs::emitImuRun(run, 4010, append);
	EXPECT_TRUE(run.empty());
	EXPECT_EQ(times, (std::vector<int64_t>{10, 1343, 2676}));
	for (const auto next : {0, 10, 11, 30000}) {
		times.clear();
		run.assign(3, sample);
		dv_ros2_msgs::emitImuRun(run, next, append);
		EXPECT_EQ(times, (std::vector<int64_t>{10, 10, 10}));
	}
}

TEST(DvRosMessagingTests, LivePacketMatchesStoreAcrossTimestampBoundaries) {
	dv::EventStore store;
	std::vector<dv::Event> raw;
	for (int i = 0; i < 12000; ++i) {
		const auto time = 1'700'000'000'999'999LL + i / 4 + (i > 8000 ? 2048 : 0);
		store.emplace_back(time, i % 640, i % 480, i % 2);
		raw.emplace_back(time, i % 640, i % 480, i % 2);
	}
	std::vector<dv_ros2_msgs::PackedEventsMessage> expected, actual;
	dv_ros2_msgs::packEvents(store, {640, 480}, [&](auto &&m) {
		expected.push_back(std::move(m));
	});
	dv_ros2_msgs::packEvents(raw, {640, 480}, [&](auto &&m) {
		actual.push_back(std::move(m));
	});
	ASSERT_EQ(actual.size(), 2u);
	EXPECT_EQ(actual, expected);
	raw.front() = dv::Event(123, -1, 5, true);
	EXPECT_THROW(dv_ros2_msgs::packEvents(raw, cv::Size(640, 480),
					 [](auto &&) {
					 }),
		std::invalid_argument);
}

TEST(DvRosMessagingTests, RemapSkipsPixelsBeforeComputingDelta) {
	const std::vector<dv::Event> raw{{100, 0, 0, true}, {200, 1, 1, false}, {1200, 0, 2, true}, {2248, 2, 3, true},
		{2300, 0, 0, true}, {2310, 3, 2, false}, {10, 1, 1, true}};
	auto mirror = [](int x, int y, uint16_t &outX, uint16_t &outY) {
		outX = 3 - x;
		outY = y;
		return x != 0;
	};
	std::vector<dv_ros2_msgs::PackedEventsMessage> packets;
	dv_ros2_msgs::packEvents(
		raw, {4, 4},
		[&](auto &&msg) {
			packets.push_back(std::move(msg));
		},
		mirror);
	ASSERT_EQ(packets.size(), 3u);
	EXPECT_EQ(dv_ros2_msgs::toDvTime(packets[0].header.stamp), 200);
	EXPECT_EQ(dv_ros2_msgs::toDvTime(packets[1].header.stamp), 2248);
	EXPECT_EQ(dv_ros2_msgs::toDvTime(packets[2].header.stamp), 10);
	const auto keep = dv_ros2_msgs::toEventStore(packets[1]);
	ASSERT_EQ(keep.size(), 2u);
	EXPECT_EQ(keep.at(0), dv::Event(2248, 1, 3, true));
	EXPECT_EQ(keep.at(1), dv::Event(2310, 0, 2, false));
	dv_ros2_msgs::packEvents(
		raw, {4, 4},
		[](auto &&) {
			FAIL() << "Emitted an empty packet";
		},
		[](int, int, uint16_t &, uint16_t &) {
			return false;
		});
}
