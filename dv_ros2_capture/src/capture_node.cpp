#include "../include/dv_ros2_capture/capture_node.hpp"

#include <dv-processing/camera/calibrations/camera_calibration.hpp>
#include <dv-processing/io/camera/discovery.hpp>
#include <dv-processing/kinematics/transformation.hpp>

#include <dv_ros2_capture/queue_diagnostics.hpp>

#include <fmt/chrono.h>
#include <fmt/core.h>
#include <opencv2/opencv.hpp>

#include <chrono>
#include <filesystem>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/distortion_models.hpp>
#include <sensor_msgs/image_encodings.hpp>

using namespace dv_capture_node;
using namespace dv_ros2_msgs;
using namespace std::chrono_literals;

namespace {

template<class Camera>
constexpr bool independentImuTiming = requires { requires Camera::IMU_TIMED_ON_RECEIPT; };

// Older versions of dv-processing only provide nonblocking reads.
template<class Camera>
std::function<void(std::string_view)> streamWaiter(Camera *camera) {
	if constexpr (requires { camera->waitForStream("events", 20ms); }) {
		return [camera](std::string_view stream) {
			(void) camera->waitForStream(stream, 20ms);
		};
	}
	return {};
}

// Older forks can timestamp each report but still hold it for a packet boundary.
template<class Camera>
std::function<void(std::string_view)> immediateImuWaiter(Camera *camera) {
	if constexpr (requires {
					  camera->setImmediateImuDelivery(true);
					  camera->waitForStream("imu", 20ms);
				  }) {
		camera->setImmediateImuDelivery(true);
		return streamWaiter(camera);
	}
	return {};
}

dv::io::camera::imu::BoschBMI160AccelDataRate parseAccelDataRate(const std::string &s) {
	using R = dv::io::camera::imu::BoschBMI160AccelDataRate;
	if (s == "12.5Hz") return R::RATE_12_5HZ;
	if (s == "25Hz")   return R::RATE_25HZ;
	if (s == "50Hz")   return R::RATE_50HZ;
	if (s == "100Hz")  return R::RATE_100HZ;
	if (s == "200Hz")  return R::RATE_200HZ;
	if (s == "400Hz")  return R::RATE_400HZ;
	if (s == "800Hz")  return R::RATE_800HZ;
	if (s == "1600Hz") return R::RATE_1600HZ;
	throw std::invalid_argument(fmt::format(
		"imuAccelDataRate '{}' invalid. Use one of: 12.5Hz, 25Hz, 50Hz, 100Hz, 200Hz, 400Hz, 800Hz, 1600Hz", s));
}

dv::io::camera::imu::BoschBMI160GyroDataRate parseGyroDataRate(const std::string &s) {
	using R = dv::io::camera::imu::BoschBMI160GyroDataRate;
	if (s == "25Hz")   return R::RATE_25HZ;
	if (s == "50Hz")   return R::RATE_50HZ;
	if (s == "100Hz")  return R::RATE_100HZ;
	if (s == "200Hz")  return R::RATE_200HZ;
	if (s == "400Hz")  return R::RATE_400HZ;
	if (s == "800Hz")  return R::RATE_800HZ;
	if (s == "1600Hz") return R::RATE_1600HZ;
	if (s == "3200Hz") return R::RATE_3200HZ;
	throw std::invalid_argument(fmt::format(
		"imuGyroDataRate '{}' invalid. Use one of: 25Hz, 50Hz, 100Hz, 200Hz, 400Hz, 800Hz, 1600Hz, 3200Hz", s));
}

dv::io::camera::imu::BoschBMI160AccelFilter parseAccelFilter(const std::string &s) {
	using F = dv::io::camera::imu::BoschBMI160AccelFilter;
	if (s == "normal") return F::FILTER_NORMAL;
	if (s == "osr2")   return F::FILTER_OSR2;
	if (s == "osr4")   return F::FILTER_OSR4;
	throw std::invalid_argument(fmt::format(
		"imuAccelFilter '{}' invalid. Use one of: normal, osr2, osr4", s));
}

dv::io::camera::imu::BoschBMI160GyroFilter parseGyroFilter(const std::string &s) {
	using F = dv::io::camera::imu::BoschBMI160GyroFilter;
	if (s == "normal") return F::FILTER_NORMAL;
	if (s == "osr2")   return F::FILTER_OSR2;
	if (s == "osr4")   return F::FILTER_OSR4;
	throw std::invalid_argument(fmt::format(
		"imuGyroFilter '{}' invalid. Use one of: normal, osr2, osr4", s));
}

} // namespace

CaptureNode::CaptureNode(const rclcpp::NodeOptions &options) :
	rclcpp::Node("capture_node", options) {
	auto loadParams = dv_ros2_node::ParametersLoader(*this);
	loadParams.printConfiguration();
	mParams = loadParams.getParams();
	rcl_interfaces::msg::ParameterDescriptor descriptor;
	descriptor.read_only = true;
	mEstimateImu = declare_parameter<bool>("estimateRepeatedImuTimes", false, descriptor);

	mSpinThread = true;
	if (mParams.aedat4FilePath.empty()) {
		mReader = dv::io::camera::open(mParams.cameraName);
		// Acquisition starts in the camera constructor. Shorten the initial
		// parser stalls before calibration I/O or other hardware writes.
		if (auto *micro = dynamic_cast<dv::io::camera::DVXplorerM *>(mReader.get())) {
			micro->setTimeInterval(std::chrono::microseconds{mParams.timeIncrement});
			if (mParams.imu && mParams.lowLatencyImu) {
				mWaitForStream = immediateImuWaiter(micro);
				if (mWaitForStream) {
					RCLCPP_INFO(get_logger(), "Immediate Micro IMU delivery enabled.");
				}
				else {
					RCLCPP_WARN(get_logger(), "lowLatencyImu requires updated dv-processing headers. "
											  "Using batched IMU delivery.");
				}
			}
			micro->setMIPITimeoutValue(std::chrono::microseconds{mParams.mipiTimeoutUs});
			micro->setMIPITimeoutEnable(true);
		}
	}
	else {
		mReader = std::make_unique<dv::io::MonoCameraRecording>(mParams.aedat4FilePath, mParams.cameraName);
	}
	startupTime = this->now();
	if (mParams.frames && !mReader->isFrameStreamAvailable()) {
		mParams.frames = false;
		RCLCPP_WARN(this->get_logger(), "Frame stream is not available!");
	}
	if (mParams.events && !mReader->isEventStreamAvailable()) {
		mParams.events = false;
		RCLCPP_WARN(this->get_logger(), "Event stream is not available!");
	}
	if (mParams.imu && !mReader->isImuStreamAvailable()) {
		mParams.imu = false;
		RCLCPP_WARN(this->get_logger(), "Imu data stream is not available!");
	}
	if (mParams.triggers && !mReader->isTriggerStreamAvailable()) {
		mParams.triggers = false;
		RCLCPP_WARN(this->get_logger(), "Trigger data stream is not available!");
	}

	if (mParams.frames) {
		mFramePublisher = this->create_publisher<ImageMessage>("camera/image", 10);
	}

	if (mParams.imu) {
		if (dynamic_cast<dv::io::camera::DVXplorerM *>(mReader.get())) {
			if constexpr (independentImuTiming<dv::io::camera::DVXplorerM>) {
				RCLCPP_INFO(get_logger(), "DVXplorerM IMU uses USB report times mapped to the camera clock.");
				if (mEstimateImu) {
					RCLCPP_WARN(get_logger(), "Ignoring estimateRepeatedImuTimes with independent IMU timing.");
					mEstimateImu = false;
				}
			}
			else {
				RCLCPP_WARN(get_logger(), "This dv-processing build ties IMU delivery to event frames. "
										  "Rebuild with the updated fork for reliable IMU delivery in quiet scenes.");
			}
		}
		else if (mEstimateImu) {
			throw std::invalid_argument("estimateRepeatedImuTimes requires a live DVXplorer Micro");
		}
		mImuPublisher = this->create_publisher<ImuMessage>("imu", 1000);
	}

	if (mParams.events) {
		const auto size = mReader->getEventResolution().value();
		if (size.width > 1024 || size.height > 1024) {
			throw std::invalid_argument("PackedEvents supports at most 1024 pixels per axis");
		}
		mPackedPublisher = create_publisher<dv_ros2_msgs::PackedEventsMessage>("events", 1000);
	}

	if (mParams.triggers) {
		mTriggerPublisher = this->create_publisher<TriggerMessage>("triggers", 10);
	}

	mCameraInfoPublisher = this->create_publisher<CameraInfoMessage>("camera_info", 10);
	mCameraService = this->create_service<sensor_msgs::srv::SetCameraInfo>(
		"set_camera_info",
		std::bind(&CaptureNode::setCameraInfo, this, std::placeholders::_1, std::placeholders::_2));
	mImuInfoService = this->create_service<dv_ros2_capture::srv::SetImuInfo>(
		"set_imu_info",
		std::bind(&CaptureNode::setImuInfo, this, std::placeholders::_1, std::placeholders::_2));
	mImuBiasesService = this->create_service<dv_ros2_capture::srv::SetImuBiases>(
		"set_imu_biases",
		std::bind(&CaptureNode::setImuBiases, this, std::placeholders::_1, std::placeholders::_2));

	fs::path calibrationPath = getActiveCalibrationPath();
	if (!mParams.cameraCalibrationFilePath.empty()) {
		RCLCPP_INFO(this->get_logger(), "Loading user supplied calibration at path [%s]", mParams.cameraCalibrationFilePath.c_str());
		if (!fs::exists(mParams.cameraCalibrationFilePath)) {
			throw dv::exceptions::InvalidArgument<std::string>(
				"User supplied calibration file does not exist!", mParams.cameraCalibrationFilePath);
		}
		RCLCPP_INFO(this->get_logger(), "Loading calibration data from %s...", mParams.cameraCalibrationFilePath.c_str());
		calibrationPath = mParams.cameraCalibrationFilePath; // load file directly instead of copying to active calibration path
	}

	if (fs::exists(calibrationPath)) {
		RCLCPP_INFO(this->get_logger(), "Loading calibration file [%s]", calibrationPath.c_str());
		mCalibration                 = dv::camera::CalibrationSet::LoadFromFile(calibrationPath);
		const std::string cameraName = mReader->getCameraName();
		auto cameraCalibration       = mCalibration.getCameraCalibrationByName(cameraName);
		if (const auto &imuCalib = mCalibration.getImuCalibrationByName(cameraName); imuCalib.has_value()) {
			mImuTimeOffset = imuCalib->timeOffsetMicros;
			updateImuTransform(imuCalib->transformationToC0);
			mAccBiases = Eigen::Vector3f(imuCalib->accOffsetAvg.x, imuCalib->accOffsetAvg.y, imuCalib->accOffsetAvg.z);
			mGyroBiases
				= Eigen::Vector3f(imuCalib->omegaOffsetAvg.x, imuCalib->omegaOffsetAvg.y, imuCalib->omegaOffsetAvg.z);
		}
		if (cameraCalibration.has_value()) {
			populateInfoMsg(cameraCalibration->getCameraGeometry());
		}
		else {
			RCLCPP_ERROR(this->get_logger(), "Calibration in [%s] does not contain calibration for camera [%s]",
				calibrationPath.c_str(), cameraName.c_str());
			std::vector<std::string> names;
			for (const auto &calib : mCalibration.getCameraCalibrations()) {
				names.push_back(calib.second.name);
			}
			const std::string nameString = fmt::format("{}", fmt::join(names, "; "));
			RCLCPP_ERROR(this->get_logger(), "The file only contains calibrations for these cameras: [%s]", nameString.c_str());
			throw std::runtime_error("Calibration is not available!");
		}
	}
	else {
		RCLCPP_WARN(this->get_logger(), "[%s] No calibration was found, assuming ideal pinhole (no distortion).", mReader->getCameraName().c_str());
		std::optional<cv::Size> resolution;
		if (mReader->isFrameStreamAvailable()) {
			resolution = mReader->getFrameResolution();
		}
		else if (mReader->isEventStreamAvailable()) {
			resolution = mReader->getEventResolution();
		}
		if (resolution.has_value()) {
			const auto width = static_cast<float>(resolution->width);
			populateInfoMsg(dv::camera::CameraGeometry(
				width, width, width * 0.5f, static_cast<float>(resolution->height) * 0.5f, *resolution));
			generateActiveCalibrationFile();
		}
		else {
			throw std::runtime_error("Sensor resolution not available.");
		}
	}

	// IMPORTANT: User-supplied static IMU biases override anything
	// loaded from the camera calibration file.
	if (mParams.accelerometerBias.size() == 3) {
		mAccBiases.x() = static_cast<float>(mParams.accelerometerBias[0]);
		mAccBiases.y() = static_cast<float>(mParams.accelerometerBias[1]);
		mAccBiases.z() = static_cast<float>(mParams.accelerometerBias[2]);
		RCLCPP_INFO(this->get_logger(), "Applied accelerometer bias from yaml: [%+.4f, %+.4f, %+.4f]",
			mAccBiases.x(), mAccBiases.y(), mAccBiases.z());
	}
	if (mParams.gyroscopeBias.size() == 3) {
		mGyroBiases.x() = static_cast<float>(mParams.gyroscopeBias[0]);
		mGyroBiases.y() = static_cast<float>(mParams.gyroscopeBias[1]);
		mGyroBiases.z() = static_cast<float>(mParams.gyroscopeBias[2]);
		RCLCPP_INFO(this->get_logger(), "Applied gyroscope bias from yaml:     [%+.6f, %+.6f, %+.6f]",
			mGyroBiases.x(), mGyroBiases.y(), mGyroBiases.z());
	}

	// Configure camera-specific hardware settings and register dynamic parameter callback
	configureCameraHardware();

	updateNoiseFilter(mParams.noiseFiltering, mParams.noiseBATime);

	startCapture();
}

void CaptureNode::populateInfoMsg(const dv::camera::CameraGeometry &cameraGeometry) {
	mCameraInfoMsg.width  = cameraGeometry.getResolution().width;
	mCameraInfoMsg.height = cameraGeometry.getResolution().height;

	const auto distortion = cameraGeometry.getDistortion();

	switch (cameraGeometry.getDistortionModel()) {
		case dv::camera::DistortionModel::EQUIDISTANT: {
			mCameraInfoMsg.distortion_model = sensor_msgs::distortion_models::EQUIDISTANT;
			mCameraInfoMsg.d.assign(distortion.begin(), distortion.end());
			break;
		}

		case dv::camera::DistortionModel::RADIAL_TANGENTIAL: {
			mCameraInfoMsg.distortion_model = sensor_msgs::distortion_models::PLUMB_BOB;
			mCameraInfoMsg.d.assign(distortion.begin(), distortion.end());
			if (mCameraInfoMsg.d.size() < 5) {
				mCameraInfoMsg.d.resize(5, 0.0);
			}
			break;
		}

		case dv::camera::DistortionModel::NONE: {
			mCameraInfoMsg.distortion_model = sensor_msgs::distortion_models::PLUMB_BOB;
			mCameraInfoMsg.d                = {0.0, 0.0, 0.0, 0.0, 0.0};
			break;
		}

		default:
			throw dv::exceptions::InvalidArgument<dv::camera::DistortionModel>(
				"Unsupported camera distortion model.", cameraGeometry.getDistortionModel());
	}

	auto cx = cameraGeometry.getCentralPoint().x;
	auto cy = cameraGeometry.getCentralPoint().y;
	auto fx = cameraGeometry.getFocalLength().x;
	auto fy = cameraGeometry.getFocalLength().y;

	mCameraInfoMsg.k = {fx, 0, cx, 0, fy, cy, 0, 0, 1};
	mCameraInfoMsg.r = {1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0};
	mCameraInfoMsg.p = {fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1.0, 0};
	mRawCameraInfoMsg = mCameraInfoMsg;
	updateEventUndistortionParams();
}

void CaptureNode::updateEventUndistortionParams() {
	std::lock_guard lock(mFilterMutex);
	mCameraInfoMsg = mRawCameraInfoMsg;
	mUndistortMap.reset();

	if (!mParams.undistortEvents) {
		return;
	}

	if (mRawCameraInfoMsg.width == 0 || mRawCameraInfoMsg.height == 0 || mRawCameraInfoMsg.k.size() < 9) {
		return;
	}

	const int width  = static_cast<int>(mRawCameraInfoMsg.width);
	const int height = static_cast<int>(mRawCameraInfoMsg.height);

	cv::Mat Kdist = (cv::Mat_<double>(3, 3) <<
		mRawCameraInfoMsg.k[0], mRawCameraInfoMsg.k[1], mRawCameraInfoMsg.k[2],
		mRawCameraInfoMsg.k[3], mRawCameraInfoMsg.k[4], mRawCameraInfoMsg.k[5],
		mRawCameraInfoMsg.k[6], mRawCameraInfoMsg.k[7], mRawCameraInfoMsg.k[8]);

	if (mRawCameraInfoMsg.d.empty()) {
		return;
	}

	cv::Mat distCoeffs(1, static_cast<int>(mRawCameraInfoMsg.d.size()), CV_64F);
	for (int index = 0; index < static_cast<int>(mRawCameraInfoMsg.d.size()); ++index) {
		distCoeffs.at<double>(0, index) = mRawCameraInfoMsg.d[static_cast<size_t>(index)];
	}

	const cv::Size size(width, height);
	if (mParams.events && mReader->getEventResolution() != size) {
		throw std::invalid_argument("Calibration resolution does not match the event stream");
	}
	auto map = buildUndistortionMap(
		Kdist, distCoeffs, size, mRawCameraInfoMsg.distortion_model == sensor_msgs::distortion_models::EQUIDISTANT);
	mUndistortMap    = std::make_shared<PixelRemap>(std::move(map.remap));
	const auto &Knew = map.newCameraMatrix;

	const double fxNew = Knew.at<double>(0, 0);
	const double fyNew = Knew.at<double>(1, 1);
	const double cxNew = Knew.at<double>(0, 2);
	const double cyNew = Knew.at<double>(1, 2);

	mCameraInfoMsg.distortion_model = sensor_msgs::distortion_models::PLUMB_BOB;
	mCameraInfoMsg.d                = {0.0, 0.0, 0.0, 0.0, 0.0};
	mCameraInfoMsg.k                = {fxNew, 0.0, cxNew, 0.0, fyNew, cyNew, 0.0, 0.0, 1.0};
	mCameraInfoMsg.r                = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
	mCameraInfoMsg.p                = {fxNew, 0.0, cxNew, 0.0, 0.0, fyNew, cyNew, 0.0, 0.0, 0.0, 1.0, 0.0};
}

void CaptureNode::advanceSeek(const int64_t timestamp) {
	// Different streams can finish the same tick out of order.
	auto latest = mCurrentSeek.load(std::memory_order_relaxed);
	while (timestamp > latest && !mCurrentSeek.compare_exchange_weak(latest, timestamp, std::memory_order_relaxed)) {
	}
}

void CaptureNode::setCameraInfo(
	const std::shared_ptr<sensor_msgs::srv::SetCameraInfo::Request> req,
	std::shared_ptr<sensor_msgs::srv::SetCameraInfo::Response> rsp) {
	std::lock_guard lock(mFilterMutex);
	const auto previousInfo = mCameraInfoMsg;
	const auto previousRaw  = mRawCameraInfoMsg;
	const auto previousMap  = mUndistortMap;
	try {
		const auto &info = req->camera_info;
		if (info.width != previousRaw.width || info.height != previousRaw.height) {
			throw std::invalid_argument("Calibration resolution does not match the sensor");
		}
		mRawCameraInfoMsg = info;
		updateEventUndistortionParams();
		const auto calibPath = saveCalibration();
		rsp->success         = true;
		rsp->status_message  = fmt::format("Calibration stored successfully in {}.", calibPath);
	}
	catch (const std::exception &e) {
		mRawCameraInfoMsg   = previousRaw;
		mCameraInfoMsg      = previousInfo;
		mUndistortMap       = previousMap;
		rsp->success        = false;
		rsp->status_message = e.what();
	}
}

void CaptureNode::setImuBiases(
	const std::shared_ptr<dv_ros2_capture::srv::SetImuBiases::Request> req,
	std::shared_ptr<dv_ros2_capture::srv::SetImuBiases::Response> rsp) {
	std::lock_guard imuLock(mImuMutex);
	if (mParams.unbiasedImuData && (!mAccBiases.isZero() || !mGyroBiases.isZero())) {
		RCLCPP_ERROR(this->get_logger(), "Trying to set IMU biases on a camera capture node which publishes IMU data with biases subtracted.");
		RCLCPP_ERROR(this->get_logger(), "The received biases will be ignored");
		rsp->success        = false;
		rsp->status_message = "Failed to apply IMU biases since biases are already applied.";
		return;
	}

	RCLCPP_INFO(this->get_logger(), "Setting IMU biases...");
	const auto previousAcc  = mAccBiases;
	const auto previousGyro = mGyroBiases;
	mAccBiases  = Eigen::Vector3f(req->acc_biases.x, req->acc_biases.y, req->acc_biases.z);
	mGyroBiases = Eigen::Vector3f(req->gyro_biases.x, req->gyro_biases.y, req->gyro_biases.z);

	try {
		(void) saveCalibration();
		rsp->success        = true;
		rsp->status_message = "IMU biases stored in calibration file.";
		RCLCPP_INFO(this->get_logger(), "Unbiasing output IMU messages.");
		mParams.unbiasedImuData = true;
	}
	catch (const std::exception &e) {
		rsp->success        = false;
		mAccBiases          = previousAcc;
		mGyroBiases         = previousGyro;
		rsp->status_message = e.what();
	}
}

void CaptureNode::synchronizeCamera(
	const std::shared_ptr<dv_ros2_capture::srv::SynchronizeCamera::Request> req,
	std::shared_ptr<dv_ros2_capture::srv::SynchronizeCamera::Response> rsp) {
	RCLCPP_INFO(this->get_logger(), "Received synchronization request from [%s]", req->master_camera_name.c_str());

	// Assume failure case
	rsp->success = false;

	auto *liveCapture = dynamic_cast<dv::io::camera::SyncCameraInputBase *>(mReader.get());
	if (!liveCapture) {
		RCLCPP_WARN(this->get_logger(), "Received synchronization request on a non-live/synchronizable camera!");
		return;
	}
	if (liveCapture->isRunning() && !liveCapture->isMaster()) {
		// Update the timestamp offset
		liveCapture->setTimestampOffset(std::chrono::microseconds{req->timestamp_offset});
		RCLCPP_INFO(this->get_logger(), "Camera [%s] synchronized: timestamp offset updated.", liveCapture->getCameraName().c_str());
		rsp->camera_name = liveCapture->getCameraName();
		rsp->success     = true;
		mSynchronized    = true;
		mTick.notify_all();
	}
	else {
		RCLCPP_WARN(this->get_logger(), "Received synchronization request on a master camera, please check synchronization cable!");
	}
}

void CaptureNode::updateImuTransform(const dv::kinematics::Transformationf &transform) {
	// T_camera_imu maps IMU points into the parent camera frame.
	mImuToCamTransform = transform;
	TransformMessage msg;
	msg.header.frame_id         = mParams.cameraFrameName;
	msg.child_frame_id          = mParams.imuFrameName;
	const auto t                = transform.getTranslation<Eigen::Vector3d>();
	msg.transform.translation.x = t.x();
	msg.transform.translation.y = t.y();
	msg.transform.translation.z = t.z();
	const auto q                = transform.getQuaternion();
	msg.transform.rotation.x    = q.x();
	msg.transform.rotation.y    = q.y();
	msg.transform.rotation.z    = q.z();
	msg.transform.rotation.w    = q.w();
	if (!mImuToCamTransforms) {
		mTransformPublisher = create_publisher<TransformsMessage>("/tf", 100);
		mImuToCamTransforms.emplace();
	}
	mImuToCamTransforms->transforms.assign(1, msg);
}

void CaptureNode::setImuInfo(const std::shared_ptr<dv_ros2_capture::srv::SetImuInfo::Request> req,
	std::shared_ptr<dv_ros2_capture::srv::SetImuInfo::Response> rsp) {
	const auto &rotation    = req->imu_info.t_sc.rotation;
	const auto &translation = req->imu_info.t_sc.translation;
	const Eigen::Quaternionf q(rotation.w, rotation.x, rotation.y, rotation.z);
	const Eigen::Vector3f t(translation.x, translation.y, translation.z);
	if (!t.allFinite() || !std::isfinite(q.squaredNorm()) || q.squaredNorm() < 1e-12f) {
		rsp->success        = false;
		rsp->status_message = "Invalid IMU translation or quaternion.";
		return;
	}
	std::lock_guard imuLock(mImuMutex);
	const auto previousOffset    = mImuTimeOffset;
	const auto previousTransform = mImuToCamTransform;
	const auto previousTf        = mImuToCamTransforms;
	try {
		mImuTimeOffset = req->imu_info.time_offset_micros;
		updateImuTransform(dv::kinematics::Transformationf(0, t, q.normalized()));
		const auto calibPath = saveCalibration();
		rsp->success         = true;
		rsp->status_message  = fmt::format("Calibration stored successfully in {}.", calibPath);
	}
	catch (const std::exception &e) {
		mImuTimeOffset      = previousOffset;
		mImuToCamTransform  = previousTransform;
		mImuToCamTransforms = previousTf;
		rsp->success        = false;
		rsp->status_message = e.what();
	}
}

fs::path CaptureNode::getCameraCalibrationDirectory(const bool createDirectories) const {
	const fs::path directory
		= fmt::format("{0}/.dv_camera/camera_calibration/{1}", std::getenv("HOME"), mReader->getCameraName());
	if (createDirectories && !fs::exists(directory)) {
		fs::create_directories(directory);
	}
	return directory;
}

fs::path CaptureNode::getActiveCalibrationPath() const {
	return getCameraCalibrationDirectory() / "active_calibration.json";
}

void CaptureNode::generateActiveCalibrationFile() {
	RCLCPP_INFO(this->get_logger(), "Generating active calibration file...");
	updateCalibrationSet();
	mCalibration.writeToFile(getActiveCalibrationPath());
}

fs::path CaptureNode::saveCalibration() {
	const auto now = dv::now();
	auto date      = fmt::format("{:%Y_%m_%d_%H_%M_%S}_{:06}", dv::toTimePoint(now), now % 1'000'000);
	const std::string calibrationFileName
		= fmt::format("calibration_camera_{0}_{1}.json", mReader->getCameraName(), date);
	const fs::path calibPath = getCameraCalibrationDirectory() / calibrationFileName;
	auto previous            = mCalibration;
	try {
		updateCalibrationSet();
		mCalibration.writeToFile(calibPath);
		fs::copy_file(calibPath, getActiveCalibrationPath(), fs::copy_options::overwrite_existing);
	}
	catch (...) {
		mCalibration = std::move(previous);
		throw;
	}
	return calibPath;
}

void CaptureNode::updateCalibrationSet() {
	RCLCPP_INFO(this->get_logger(), "Generating calibration set...");
	const std::string cameraName = mReader->getCameraName();
	dv::camera::calibrations::CameraCalibration calib;
	bool calibrationExists = false;
	if (auto camCalibration = mCalibration.getCameraCalibrationByName(cameraName); camCalibration.has_value()) {
		calib             = *camCalibration;
		calibrationExists = true;
	}
	else {
		calib.name = cameraName;
	}
	calib.resolution = cv::Size(static_cast<int>(mRawCameraInfoMsg.width), static_cast<int>(mRawCameraInfoMsg.height));
	calib.distortion.clear();
	calib.distortion.assign(mRawCameraInfoMsg.d.begin(), mRawCameraInfoMsg.d.end());
	if (mRawCameraInfoMsg.distortion_model == sensor_msgs::distortion_models::PLUMB_BOB) {
		calib.distortionModel = dv::camera::DistortionModel::RADIAL_TANGENTIAL;
	}
	else if (mRawCameraInfoMsg.distortion_model == sensor_msgs::distortion_models::EQUIDISTANT) {
		calib.distortionModel = dv::camera::DistortionModel::EQUIDISTANT;
	}
	else {
		throw dv::exceptions::InvalidArgument<std::string>("Unknown camera model.", mRawCameraInfoMsg.distortion_model);
	}
	calib.focalLength
		= cv::Point2f(static_cast<float>(mRawCameraInfoMsg.k[0]), static_cast<float>(mRawCameraInfoMsg.k[4]));
	calib.principalPoint
		= cv::Point2f(static_cast<float>(mRawCameraInfoMsg.k[2]), static_cast<float>(mRawCameraInfoMsg.k[5]));

	if (calibrationExists) {
		mCalibration.updateCameraCalibration(calib);
	}
	else {
		mCalibration.addCameraCalibration(calib);
	}

	dv::camera::calibrations::IMUCalibration imuCalibration;
	bool imuCalibrationExists = false;
	if (auto imuCalib = mCalibration.getImuCalibrationByName(cameraName); imuCalib.has_value()) {
		imuCalibration       = *imuCalib;
		imuCalibrationExists = true;
	}
	else {
		imuCalibration.name = cameraName;
	}
	bool imuHasValues = false;
	if ((mImuToCamTransforms.has_value() && !mImuToCamTransforms->transforms.empty())) {
		imuCalibration.transformationToC0 = mImuToCamTransform;
		imuHasValues                      = true;
	}

	// Zero is also a valid update when clearing an earlier bias.
	imuCalibration.accOffsetAvg   = cv::Point3f(mAccBiases.x(), mAccBiases.y(), mAccBiases.z());
	imuCalibration.omegaOffsetAvg = cv::Point3f(mGyroBiases.x(), mGyroBiases.y(), mGyroBiases.z());
	imuHasValues                  = imuHasValues || !mAccBiases.isZero() || !mGyroBiases.isZero();

	// dv-processing defaults to -1. Explicitly save zero even for a new calibration.
	imuCalibration.timeOffsetMicros = mImuTimeOffset;
	imuHasValues = imuHasValues || mImuTimeOffset != 0;

	if (imuCalibrationExists) {
		mCalibration.updateImuCalibration(imuCalibration);
	}
	else if (imuHasValues) {
		mCalibration.addImuCalibration(imuCalibration);
	}
}

void CaptureNode::startCapture() {
	RCLCPP_INFO(this->get_logger(), "Spinning capture node.");

	auto *liveCapture = dynamic_cast<dv::io::camera::CameraInputBase *>(mReader.get());
	// If the pointer is valid - the reader is handling a live camera
	if (liveCapture) {
		mQueueDiagnosticsTimer = startQueueDiagnostics(*this, *liveCapture, mParams, mSpinThread);
		if (mParams.useQueueNotifications) {
			mWaitForStream = streamWaiter(liveCapture);
			if (!mWaitForStream) {
				throw std::invalid_argument("useQueueNotifications requires dv-processing with waitForStream support");
			}
		}
		mSynchronized = false;
		mSyncThread   = std::thread(&CaptureNode::synchronizationThread, this);
	}
	else {
		mSynchronized = true;
	}

	auto *fileCapture = dynamic_cast<dv::io::MonoCameraRecording *>(mReader.get());
	if (fileCapture) {
		const auto times = fileCapture->getTimeRange();
		mClock           = std::thread(&CaptureNode::clock, this, times.first, times.second, mParams.timeIncrement);
	}
	else {
		mClock = std::thread(&CaptureNode::clock, this, -1, -1, mParams.timeIncrement);
	}
	if (mParams.frames) {
		mFrameThread = std::thread(&CaptureNode::framePublisher, this);
	}
	if (mParams.imu) {
		mImuThread = std::thread(&CaptureNode::imuPublisher, this);
	}
	if (mParams.events) {
		mEventsThread = std::thread(&CaptureNode::eventsPublisher, this);
	}
	if (mParams.triggers) {
		mTriggerThread = std::thread(&CaptureNode::triggerPublisher, this);
	}

	if (mParams.events || mParams.frames) {
		mCameraInfoThread = std::make_unique<std::thread>([this] {
			while (mSpinThread.load(std::memory_order_relaxed)) {
				const auto seek = mCurrentSeek.load(std::memory_order_relaxed);
				if (seek < 0) {
					std::this_thread::sleep_for(40ms);
					continue;
				}
				const auto currentTime = dv_ros2_msgs::toRosTime(seek);
				if (mCameraInfoPublisher->get_subscription_count() > 0) {
					std::lock_guard lock(mFilterMutex);
					mCameraInfoMsg.header.stamp = currentTime;
					mCameraInfoMsg.header.frame_id = mParams.cameraFrameName;
					mCameraInfoPublisher->publish(mCameraInfoMsg);
				}
				std::unique_lock imuLock(mImuMutex);
				if (mImuToCamTransforms.has_value() && !mImuToCamTransforms->transforms.empty()) {
					mImuToCamTransforms->transforms.back().header.stamp = currentTime;
					mTransformPublisher->publish(*mImuToCamTransforms);
				}
				imuLock.unlock();
				std::this_thread::sleep_for(40ms);
			}
		});
	}
}

void CaptureNode::updateNoiseFilter(const bool enable, const int64_t backgroundActivityTime) {
	std::lock_guard lock(mFilterMutex);
	if (enable) {
		// Create the filter and return
		if (mNoiseFilter == nullptr) {
			mNoiseFilter = std::make_unique<dv::noise::BackgroundActivityNoiseFilter<>>(
				mReader->getEventResolution().value(), dv::Duration(backgroundActivityTime));
			return;
		}

		// Noise filter is instantiated, just update the period
		mNoiseFilter->setBackgroundActivityDuration(dv::Duration(backgroundActivityTime));
	}
	else {
		// Destroy the filter
		mNoiseFilter = nullptr;
	}
}

// Consumers drain all sensor data through the latest cutoff. A slow
// publisher can skip redundant wakeups without skipping sensor packets.
bool CaptureNode::waitForTick(std::string_view stream, uint64_t &seen, int64_t &timestamp) {
	if (mWaitForStream && (mParams.useQueueNotifications || stream == "imu") && mSynchronized) {
		if (!mSpinThread) {
			return false;
		}
		// On timeout, also give IMU interpolation a chance to flush a pending run.
		mWaitForStream(stream);
		timestamp = std::numeric_limits<int64_t>::max();
		return mSpinThread;
	}
	std::unique_lock lock(mTickMutex);
	mTick.wait(lock, [&] { return seen != mGeneration || !mSpinThread; });
	if (seen == mGeneration) {
		return false;
	}
	seen = mGeneration;
	timestamp = mCutoff;
	return true;
}

void CaptureNode::clock(int64_t start, int64_t end, int64_t timeIncrement) {
	RCLCPP_INFO(this->get_logger(), "Spinning clock.");

	// An immediate IMU queue leaves the event, frame and trigger ticks intact.
	const bool allStreamsNotify
		= mWaitForStream
		  && (mParams.useQueueNotifications || (!mParams.events && !mParams.frames && !mParams.triggers));
	const auto period = std::chrono::microseconds(timeIncrement);
	auto deadline = std::chrono::steady_clock::now();
	if (start == -1) {
		start         = std::numeric_limits<int64_t>::max() - 1;
		end           = std::numeric_limits<int64_t>::max();
		timeIncrement = 0;
		RCLCPP_INFO(this->get_logger(), "Reading from camera [%s]...", mReader->getCameraName().c_str());
		if (mParams.useQueueNotifications) {
			RCLCPP_INFO(get_logger(), "Using live camera queue notifications.");
		}
	}

	while (mSpinThread) {
		if (mSynchronized.load(std::memory_order_relaxed)) {
			{
				std::lock_guard lock(mTickMutex);
				mCutoff = std::min(start, end);
				++mGeneration;
			}
			mTick.notify_all();
			if (allStreamsNotify) {
				// Once synchronized, the queues wake publishers directly.
				std::unique_lock lock(mTickMutex);
				while (mSpinThread && rclcpp::ok() && mReader->isRunning()) {
					mTick.wait_for(lock, 20ms, [this] {
						return !mSpinThread;
					});
				}
				break;
			}
			if (start >= end) {
				break;
			}
			start += timeIncrement;
		}
		deadline += period;
		const auto now = std::chrono::steady_clock::now();
		if (deadline + period < now) {
			deadline = now;
		}
		std::unique_lock lock(mTickMutex);
		mTick.wait_until(lock, deadline, [this] { return !mSpinThread; });
		if (!rclcpp::ok() || (timeIncrement == 0 && !mReader->isRunning())) {
			break;
		}
	}
	{
		std::lock_guard lock(mTickMutex);
		mSpinThread = false;
	}
	mTick.notify_all();
}

void CaptureNode::stop() {
	if (!mClock.joinable()) {
		return;
	}
	RCLCPP_INFO(this->get_logger(), "Stopping the capture node.");

	{
		std::lock_guard lock(mTickMutex);
		mSpinThread = false;
	}
	mTick.notify_all();
	mClock.join();
	if (mParams.frames) {
		mFrameThread.join();
	}
	if (mParams.imu) {
		mImuThread.join();
	}
	if (mParams.events) {
		mEventsThread.join();
	}
	if (mParams.triggers) {
		mTriggerThread.join();
	}
	if (mSyncThread.joinable()) {
		mSyncThread.join();
	}
	if (mCameraInfoThread != nullptr) {
		mCameraInfoThread->join();
	}
	if (mDiscoveryThread != nullptr) {
		mDiscoveryThread->join();
	}
}

void CaptureNode::framePublisher() {
	RCLCPP_INFO(this->get_logger(), "Spinning framePublisher");

	std::optional<dv::Frame> frame = std::nullopt;

	uint64_t seen = 0;
	int64_t timestamp;
	while (waitForTick("frames", seen, timestamp)) {
		if (!frame.has_value()) {
			std::lock_guard<std::recursive_mutex> lockGuard(mReaderMutex);
			frame = mReader->getNextFrame();
		}
		while (frame.has_value() && timestamp >= frame->timestamp) {
			if (mFramePublisher->get_subscription_count() > 0) {
				auto msg             = std::make_unique<ImageMessage>(dv_ros2_msgs::frameToRosImageMessage(*frame));
				msg->header.frame_id = mParams.cameraFrameName;
				mFramePublisher->publish(std::move(msg));
			}

			advanceSeek(frame->timestamp);

			std::lock_guard<std::recursive_mutex> lockGuard(mReaderMutex);
			frame = mReader->getNextFrame();
		}
	}
}

void CaptureNode::imuPublisher() {
	RCLCPP_INFO(this->get_logger(), "Spinning imuPublisher");

	std::optional<std::vector<dv::IMU>> imuData;
	std::optional<int64_t> previous;
	std::vector<dv::IMU> run;
	auto deadline = std::chrono::steady_clock::now();
	const bool estimate = mEstimateImu;
	if (estimate) {
		RCLCPP_WARN(get_logger(), "Estimating repeated IMU times between event parser timestamps");
	}
	auto publish = [this](const dv::IMU &imu) {
		auto msg = transformImuFrame(dv_ros2_msgs::toRosImuMessage(imu, mImuTimeOffset));
		msg.header.frame_id = mParams.transformImuToCameraFrame ? mParams.cameraFrameName : mParams.imuFrameName;
		mImuPublisher->publish(std::make_unique<ImuMessage>(std::move(msg)));
	};

	uint64_t seen = 0;
	int64_t timestamp;
	while (waitForTick("imu", seen, timestamp)) {
		if (!imuData.has_value()) {
			std::lock_guard<std::recursive_mutex> lockGuard(mReaderMutex);
			imuData = mReader->getNextImuBatch();
		}
		while (imuData.has_value() && !imuData->empty() && timestamp >= imuData->back().timestamp) {
			{
				std::lock_guard lock(mImuMutex);
				if (mImuPublisher->get_subscription_count() > 0) {
					for (const auto &imu : *imuData) {
						if (previous && imu.timestamp <= *previous) {
							RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
								"Repeated or decreasing IMU timestamps from dv-processing");
						}
						previous = imu.timestamp;
						if (!estimate) {
							publish(imu);
							continue;
						}
						if (!run.empty() && run.front().timestamp != imu.timestamp) {
							dv_ros2_msgs::emitImuRun(run, imu.timestamp, publish);
						}
						if (run.empty()) {
							deadline = std::chrono::steady_clock::now() + 20ms;
						}
						run.push_back(imu);
						if (run.size() > 64) {
							dv_ros2_msgs::emitImuRun(run, imu.timestamp, publish);
						}
					}
				}
				else {
					run.clear();
					previous.reset();
				}
			}

			advanceSeek(imuData->back().timestamp);

			std::lock_guard<std::recursive_mutex> lockGuard(mReaderMutex);
			imuData = mReader->getNextImuBatch();
		}

		// If value present but empty, we don't want to keep it for later spins.
		if (imuData.has_value() && imuData->empty()) {
			imuData = std::nullopt;
		}
		if (!run.empty() && std::chrono::steady_clock::now() >= deadline) {
			std::lock_guard lock(mImuMutex);
			dv_ros2_msgs::emitImuRun(run, run.front().timestamp, publish);
		}
	}
	if (!run.empty() && rclcpp::ok()) {
		std::lock_guard lock(mImuMutex);
		dv_ros2_msgs::emitImuRun(run, run.front().timestamp, publish);
	}
}

void CaptureNode::triggerPublisher() {
	RCLCPP_INFO(this->get_logger(), "Spinning triggerPublisher");

	std::optional<std::vector<dv::Trigger>> triggerData = std::nullopt;

	uint64_t seen = 0;
	int64_t timestamp;
	while (waitForTick("triggers", seen, timestamp)) {
		if (!triggerData.has_value()) {
			std::lock_guard<std::recursive_mutex> lockGuard(mReaderMutex);
			triggerData = mReader->getNextTriggerBatch();
		}
		while (triggerData.has_value() && !triggerData->empty() && timestamp >= triggerData->back().timestamp) {
			if (mTriggerPublisher->get_subscription_count() > 0) {
				for (const auto &trigger : *triggerData) {
					mTriggerPublisher->publish(
						std::make_unique<TriggerMessage>(dv_ros2_msgs::toRosTriggerMessage(trigger)));
				}
			}

			advanceSeek(triggerData->back().timestamp);

			std::lock_guard<std::recursive_mutex> lockGuard(mReaderMutex);
			triggerData = mReader->getNextTriggerBatch();
		}

		// If value present but empty, we don't want to keep it for later spins.
		if (triggerData.has_value() && triggerData->empty()) {
			triggerData = std::nullopt;
		}
	}
}

void CaptureNode::eventsPublisher() {
	RCLCPP_INFO(this->get_logger(), "Spinning eventsPublisher");

	auto *live            = dynamic_cast<dv::io::camera::CameraInputBase *>(mReader.get());
	const auto resolution = mReader->getEventResolution().value();
	const auto publish    = [this](dv_ros2_msgs::PackedEventsMessage &&msg) {
        msg.header.frame_id = mParams.cameraFrameName;
        mPackedPublisher->publish(std::make_unique<dv_ros2_msgs::PackedEventsMessage>(std::move(msg)));
	};

	// The live camera queues contiguous packets. Wrap them in an EventStore
	// only when the noise filter requires it. Playback already returns stores.
	auto process = [&](auto &batch) {
		constexpr bool rawPacket = std::is_same_v<std::decay_t<decltype(batch)>, dv::EventPacket>;
		const bool subscribed    = mPackedPublisher->get_subscription_count() > 0;
		std::optional<dv::EventStore> filtered;
		std::shared_ptr<const PixelRemap> remap;
		{
			std::lock_guard lock(mFilterMutex);
			if (mNoiseFilter) {
				// Always maintain the history, including between recordings.
				if constexpr (rawPacket) {
					mNoiseFilter->accept(dv::EventStore(std::make_shared<dv::EventPacket>(std::move(batch))));
				}
				else {
					mNoiseFilter->accept(batch);
				}
				filtered = mNoiseFilter->generateEvents();
			}
			remap = mUndistortMap;
		}
		if (!subscribed) {
			return;
		}
		const auto pack = [&](const auto &events) {
			if (remap) {
				dv_ros2_msgs::packEvents(events, resolution, publish, *remap);
			}
			else {
				dv_ros2_msgs::packEvents(events, resolution, publish);
			}
		};
		try {
			if (filtered) {
				pack(*filtered);
			}
			else if constexpr (rawPacket) {
				pack(batch.elements);
			}
			else {
				pack(batch);
			}
		}
		catch (const std::invalid_argument &error) {
			RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Invalid event data: %s", error.what());
		}
	};

	uint64_t seen = 0;
	int64_t timestamp;
	std::optional<dv::EventStore> pending;
	while (waitForTick("events", seen, timestamp)) {
		if (live) {
			// CameraInputBase synchronizes its own queues. Live ticks have no cutoff.
			while (auto packet = live->getNextEventPacket()) {
				if (!packet->elements.empty()) {
					const auto last = packet->elements.back().timestamp();
					process(*packet);
					advanceSeek(last);
				}
				if (!mSpinThread) {
					return;
				}
			}
			continue;
		}
		for (;;) {
			if (!pending) {
				std::lock_guard lock(mReaderMutex);
				pending = mReader->getNextEventBatch();
			}
			if (!pending) {
				break;
			}
			if (!pending->isEmpty()) {
				const auto last = pending->getHighestTime();
				if (last > timestamp) {
					break;
				}
				process(*pending);
				advanceSeek(last);
			}
			pending.reset();
		}
	}
}

CaptureNode::~CaptureNode() {
	stop();
}

bool CaptureNode::isRunning() const {
	return mSpinThread.load(std::memory_order_relaxed);
}

void CaptureNode::runDiscovery(const std::string &syncServiceName) {
	auto *liveCapture = dynamic_cast<dv::io::camera::CameraInputBase *>(mReader.get());

	if (!liveCapture) {
		return;
	}

	auto *syncCamera = dynamic_cast<dv::io::camera::SyncCameraInputBase *>(mReader.get());

	mDiscoveryPublisher = this->create_publisher<DiscoveryMessage>("/dvs/discovery", 10);
	mDiscoveryThread    = std::make_unique<std::thread>([this, liveCapture, syncCamera, syncServiceName] {
        DiscoveryMessage message;
        message.header.frame_id     = mParams.cameraFrameName;
        message.is_master           = (syncCamera) ? (syncCamera->isMaster()) : (true);
		message.name               = liveCapture->getCameraName();
		message.startup_time       = rclcpp::Time(startupTime);
		message.publishing_events   = mParams.events;
		message.publishing_frames   = mParams.frames;
		message.publishing_imu      = mParams.imu;
		message.publishing_triggers = mParams.triggers;
		message.sync_service_topic  = syncServiceName;
		// 5 Hz is enough
		while (mSpinThread) {
			if (mDiscoveryPublisher->get_subscription_count() > 0) {
				message.header.stamp = this->now();
				mDiscoveryPublisher->publish(message);
			}
			std::this_thread::sleep_for(200ms);
		}
    });
}

std::map<std::string, std::string> CaptureNode::discoverSyncDevices() {
	if (mParams.syncDeviceList.empty()) {
		return {};
	}

	RCLCPP_INFO(this->get_logger(), "Waiting for devices [%s] to be online",
		fmt::format("{}", fmt::join(mParams.syncDeviceList, ", ")).c_str());

	// List info about each sync device
	struct DiscoveryContext {
		std::map<std::string, std::string> serviceNames;
		std::mutex mutex;
		std::condition_variable changed;
		std::vector<std::string> deviceList;

		void handleMessage(const DiscoveryMessage::SharedPtr &message) {
			std::lock_guard lock(mutex);
			if (std::find(deviceList.begin(), deviceList.end(), message->name) != deviceList.end()) {
				serviceNames.emplace(message->name, message->sync_service_topic);
				changed.notify_one();
			}
		}
	};

	// An executor callback already in flight can outlive the subscription.
	auto context        = std::make_shared<DiscoveryContext>();
	context->deviceList = mParams.syncDeviceList;
	auto subscriber     = this->create_subscription<DiscoveryMessage>(
        "/dvs/discovery", 10, [context](const DiscoveryMessage::SharedPtr msg) {
            context->handleMessage(msg);
        });

	std::unique_lock lock(context->mutex);
	while (context->serviceNames.size() != context->deviceList.size()) {
		if (!mSpinThread || !rclcpp::ok()) {
			return {};
		}
		context->changed.wait_for(lock, 100ms);
	}

	RCLCPP_INFO(this->get_logger(), "All sync devices are online.");
	return context->serviceNames;
}

void CaptureNode::sendSyncCalls(const std::map<std::string, std::string> &serviceNames) {
	if (serviceNames.empty()) {
		return;
	}

	auto *liveCapture = dynamic_cast<dv::io::camera::SyncCameraInputBase *>(mReader.get());

	if (!liveCapture) {
		return;
	}

	for (const auto &[cameraName, serviceName] : serviceNames) {
		if (serviceName.empty()) {
			RCLCPP_ERROR(this->get_logger(), "Camera [%s] can't be synchronized, synchronization service is unavailable, please check synchronization cable!", cameraName.c_str());
			continue;
		}

		auto client = this->create_client<dv_ros2_capture::srv::SynchronizeCamera>(serviceName);
		const auto deadline = std::chrono::steady_clock::now() + 5s;
		while (mSpinThread && rclcpp::ok() && std::chrono::steady_clock::now() < deadline
			   && !client->wait_for_service(100ms)) {
		}
		if (!mSpinThread || !rclcpp::ok()) {
			return;
		}
		if (!client->service_is_ready()) {
			RCLCPP_ERROR(get_logger(), "Synchronization service %s unavailable", serviceName.c_str());
			continue;
		}
		auto request = std::make_shared<dv_ros2_capture::srv::SynchronizeCamera::Request>();
		request->timestamp_offset  = liveCapture->getTimestampOffset().count();
		request->master_camera_name = liveCapture->getCameraName();
		auto future = client->async_send_request(request);
		if (future.wait_for(5s) == std::future_status::ready) {
			auto response = future.get();
			if (response->success) {
				RCLCPP_INFO(this->get_logger(), "Successfully synchronized device [%s]", response->camera_name.c_str());
			}
			else {
				RCLCPP_ERROR(this->get_logger(), "Failed to synchronize device available on service [%s]", serviceName.c_str());
			}
		}
		else {
			RCLCPP_ERROR(this->get_logger(), "Timeout synchronizing device on service [%s]", serviceName.c_str());
		}
	}
}

void CaptureNode::synchronizationThread() {
	std::string serviceName;
	auto *liveCapture = dynamic_cast<dv::io::camera::SyncCameraInputBase *>(mReader.get());

	if (!liveCapture) {
		// Cameras without synchronization support can just be considered done immediately.
		if (dynamic_cast<dv::io::camera::CameraInputBase *>(mReader.get())) {
			mSynchronized = true;
		}
		return;
	}

	if (liveCapture->isMaster()) {
		// Wait for all cameras to show up
		const auto syncServiceList = discoverSyncDevices();
		if (!mSpinThread || !rclcpp::ok()) {
			return;
		}
		runDiscovery(serviceName);
		sendSyncCalls(syncServiceList);
		mSynchronized = true;
	}
	else {
		mSyncServerService = this->create_service<dv_ros2_capture::srv::SynchronizeCamera>(
			fmt::format("{}/sync", liveCapture->getCameraName()),
			std::bind(&CaptureNode::synchronizeCamera, this, std::placeholders::_1, std::placeholders::_2));

		// Discovery is shared across namespaces. A relative service name would
		// be resolved in the master's namespace instead of this camera's.
		serviceName = mSyncServerService->get_service_name();
		runDiscovery(serviceName);

		// Wait for synchronization only if explicitly requested
		if (!mParams.waitForSync) {
			mSynchronized = true;
		}

		while (mSpinThread && !mSynchronized) {
			std::unique_lock lock(mTickMutex);
			if (!mTick.wait_for(lock, 2s, [this] {
					return !mSpinThread || mSynchronized;
				})) {
				RCLCPP_WARN(get_logger(), "[%s] Waiting for synchronization service call...",
					liveCapture->getCameraName().c_str());
			}
		}
	}
}

dv_ros2_msgs::ImuMessage CaptureNode::transformImuFrame(dv_ros2_msgs::ImuMessage &&imu) {
	if (mParams.unbiasedImuData) {
		imu.linear_acceleration.x -= mAccBiases.x();
		imu.linear_acceleration.y -= mAccBiases.y();
		imu.linear_acceleration.z -= mAccBiases.z();

		imu.angular_velocity.x -= mGyroBiases.x();
		imu.angular_velocity.y -= mGyroBiases.y();
		imu.angular_velocity.z -= mGyroBiases.z();
	}
	if (mParams.transformImuToCameraFrame) {
		const Eigen::Vector3<double> resW
			= mImuToCamTransform.rotatePoint<Eigen::Vector3<double>>(imu.angular_velocity);
		imu.angular_velocity.x = resW.x();
		imu.angular_velocity.y = resW.y();
		imu.angular_velocity.z = resW.z();

		const Eigen::Vector3<double> resV
			= mImuToCamTransform.rotatePoint<Eigen::Vector3<double>>(imu.linear_acceleration);
		imu.linear_acceleration.x = resV.x();
		imu.linear_acceleration.y = resV.y();
		imu.linear_acceleration.z = resV.z();
	}
	return imu;
}

void CaptureNode::configureCameraHardware() {
	auto *davis = dynamic_cast<dv::io::camera::DAVIS *>(mReader.get());
	if (davis != nullptr) {
		davis->setColorMode(static_cast<dv::io::camera::parser::DAVIS::ColorMode>(mParams.colorMode));

		if (mParams.readoutMode == 1) {
			davis->setEventsRunning(true);
			davis->setFramesRunning(false);
		}
		else if (mParams.readoutMode == 2) {
			davis->setEventsRunning(false);
			davis->setFramesRunning(true);
		}
		else {
			davis->setEventsRunning(true);
			davis->setFramesRunning(true);
		}

		if (mParams.autoExposure) {
			davis->setAutoExposure(true);
		}
		else {
			davis->setAutoExposure(false);
			davis->setExposureDuration(std::chrono::microseconds{mParams.exposureUs});
		}

		if (davis->isTriggerStreamAvailable()) {
			davis->setDetectorRisingEdges(true);
			davis->setDetectorFallingEdges(false);
			davis->setDetectorRunning(mParams.triggers);
		}

		davis->setTimeInterval(std::chrono::microseconds{mParams.timeIncrement});
		RCLCPP_INFO(this->get_logger(), "DAVIS camera configured.");
	}

	auto *dvxplorer = dynamic_cast<dv::io::camera::DVXplorer *>(mReader.get());
	if (dvxplorer != nullptr) {
		dvxplorer->setGlobalHold(mParams.globalHold);
		dvxplorer->setContrastThresholdOn(static_cast<uint8_t>(mParams.contrastThresholdOn));
		dvxplorer->setContrastThresholdOff(static_cast<uint8_t>(mParams.contrastThresholdOff));

		if (dvxplorer->isTriggerStreamAvailable()) {
			dvxplorer->setDetectorRisingEdges(true);
			dvxplorer->setDetectorFallingEdges(false);
			dvxplorer->setDetectorRunning(mParams.triggers);
		}

		dvxplorer->setImuAccelDataRate(parseAccelDataRate(mParams.imuAccelDataRate));
		dvxplorer->setImuGyroDataRate(parseGyroDataRate(mParams.imuGyroDataRate));
		dvxplorer->setImuAccelFilter(parseAccelFilter(mParams.imuAccelFilter));
		dvxplorer->setImuGyroFilter(parseGyroFilter(mParams.imuGyroFilter));

		dvxplorer->setTimeInterval(std::chrono::microseconds{mParams.timeIncrement});
		RCLCPP_INFO(this->get_logger(), "DVXplorer camera configured.");
	}

	auto *dvxplorerm = dynamic_cast<dv::io::camera::DVXplorerM *>(mReader.get());
	if (dvxplorerm != nullptr) {
		dvxplorerm->setGlobalHold(mParams.globalHold);
		dvxplorerm->setContrastThresholdOn(static_cast<uint8_t>(mParams.contrastThresholdOn));
		dvxplorerm->setContrastThresholdOff(static_cast<uint8_t>(mParams.contrastThresholdOff));

		dvxplorerm->setImuAccelDataRate(parseAccelDataRate(mParams.imuAccelDataRate));
		dvxplorerm->setImuGyroDataRate(parseGyroDataRate(mParams.imuGyroDataRate));
		dvxplorerm->setImuAccelFilter(parseAccelFilter(mParams.imuAccelFilter));
		dvxplorerm->setImuGyroFilter(parseGyroFilter(mParams.imuGyroFilter));

		// Keep the event endpoint's device clock references timely.
		const auto timeout = std::chrono::microseconds{mParams.mipiTimeoutUs};
		const auto actual = dvxplorerm->getMIPITimeoutValue();
		if (!dvxplorerm->getMIPITimeoutEnable() || actual != timeout) {
			throw std::runtime_error(fmt::format(
				"DVXplorerM failed to enable mipiTimeoutUs={} (read back {} us)", timeout.count(), actual.count()));
		}
		RCLCPP_INFO(get_logger(), "DVXplorerM MIPI timeout verified at %ld us", actual.count());
	}

	// Register the parameter change callback for runtime tuning
	mParamCallbackHandle = this->add_on_set_parameters_callback(
		std::bind(&CaptureNode::onParameterChange, this, std::placeholders::_1));
}

rcl_interfaces::msg::SetParametersResult CaptureNode::onParameterChange(
	const std::vector<rclcpp::Parameter> &parameters) {
	rcl_interfaces::msg::SetParametersResult result;
	result.successful = true;

	// Resolve related overrides together. get_parameter() still reports the
	// old values during an atomic parameter update.
	bool filtering = mParams.noiseFiltering;
	auto baTime    = mParams.noiseBATime;
	for (const auto &param : parameters) {
		if (param.get_name() == "noiseFiltering") {
			filtering = param.as_bool();
		}
		else if (param.get_name() == "noiseBackgroundActivityTime") {
			baTime = param.as_int();
		}
	}
	if (baTime < 0 || (filtering && !mReader->getEventResolution())) {
		result.successful = false;
		result.reason     = "Noise filtering requires an event stream and a nonnegative activity time";
		return result;
	}

	for (const auto &param : parameters) {
		const auto &name = param.get_name();
		if (name == "undistortEvents") {
			std::lock_guard lock(mFilterMutex);
			const auto previousMap     = mUndistortMap;
			const auto previousInfo    = mCameraInfoMsg;
			const bool previousSetting = mParams.undistortEvents;
			mParams.undistortEvents = param.as_bool();
			try {
				updateEventUndistortionParams();
			}
			catch (const std::exception &error) {
				mUndistortMap           = previousMap;
				mCameraInfoMsg          = previousInfo;
				mParams.undistortEvents = previousSetting;
				result.successful       = false;
				result.reason           = error.what();
				return result;
			}
			continue;
		}

		auto *davis = dynamic_cast<dv::io::camera::DAVIS *>(mReader.get());
		if (davis != nullptr) {
			if (name == "colorMode") {
				int mode = static_cast<int>(param.as_int());
				davis->setColorMode(static_cast<dv::io::camera::parser::DAVIS::ColorMode>(mode));
				mParams.colorMode = mode;
			}
			else if (name == "readoutMode") {
				int mode = static_cast<int>(param.as_int());
				if (mode == 1) {
					davis->setEventsRunning(true);
					davis->setFramesRunning(false);
				}
				else if (mode == 2) {
					davis->setEventsRunning(false);
					davis->setFramesRunning(true);
				}
				else {
					davis->setEventsRunning(true);
					davis->setFramesRunning(true);
				}
				mParams.readoutMode = mode;
			}
			else if (name == "autoExposure") {
				bool autoExp = param.as_bool();
				if (autoExp) {
					davis->setAutoExposure(true);
				}
				else {
					davis->setAutoExposure(false);
					davis->setExposureDuration(std::chrono::microseconds{mParams.exposureUs});
				}
				mParams.autoExposure = autoExp;
			}
			else if (name == "exposureUs") {
				int exposure = static_cast<int>(param.as_int());
				if (!mParams.autoExposure) {
					davis->setExposureDuration(std::chrono::microseconds{exposure});
				}
				mParams.exposureUs = exposure;
			}
		}

		auto *dvxplorer = dynamic_cast<dv::io::camera::DVXplorer *>(mReader.get());
		if (dvxplorer != nullptr) {
			if (name == "globalHold") {
				dvxplorer->setGlobalHold(param.as_bool());
				mParams.globalHold = param.as_bool();
			}
			else if (name == "contrastThresholdOn") {
				dvxplorer->setContrastThresholdOn(static_cast<uint8_t>(param.as_int()));
				mParams.contrastThresholdOn = static_cast<int>(param.as_int());
			}
			else if (name == "contrastThresholdOff") {
				dvxplorer->setContrastThresholdOff(static_cast<uint8_t>(param.as_int()));
				mParams.contrastThresholdOff = static_cast<int>(param.as_int());
			}
		}

		auto *dvxplorerm = dynamic_cast<dv::io::camera::DVXplorerM *>(mReader.get());
		if (dvxplorerm != nullptr) {
			if (name == "globalHold") {
				dvxplorerm->setGlobalHold(param.as_bool());
				mParams.globalHold = param.as_bool();
			}
			else if (name == "contrastThresholdOn") {
				dvxplorerm->setContrastThresholdOn(static_cast<uint8_t>(param.as_int()));
				mParams.contrastThresholdOn = static_cast<int>(param.as_int());
			}
			else if (name == "contrastThresholdOff") {
				dvxplorerm->setContrastThresholdOff(static_cast<uint8_t>(param.as_int()));
				mParams.contrastThresholdOff = static_cast<int>(param.as_int());
			}
		}
	}

	if (filtering != mParams.noiseFiltering || baTime != mParams.noiseBATime) {
		updateNoiseFilter(filtering, baTime);
		mParams.noiseFiltering = filtering;
		mParams.noiseBATime    = baTime;
	}
	return result;
}

RCLCPP_COMPONENTS_REGISTER_NODE(dv_capture_node::CaptureNode)
