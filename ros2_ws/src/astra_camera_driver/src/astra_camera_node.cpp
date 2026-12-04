#include <OpenNI.h>

#include <camera_info_manager/camera_info_manager.hpp>
#include <builtin_interfaces/msg/time.hpp>
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif
#include <fcntl.h>
#include <linux/videodev2.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <regex>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#ifndef OPENNI2_REDIST_DEFAULT
#define OPENNI2_REDIST_DEFAULT ""
#endif

class AstraCameraNode final : public rclcpp::Node {
 public:
  AstraCameraNode() : Node("astra_camera_node") {
    video_device_ = declare_parameter<std::string>("video_device", "auto");
    width_ = declare_parameter<int>("width", 640);
    height_ = declare_parameter<int>("height", 480);
    fps_ = declare_parameter<double>("fps", 30.0);
    rgb_format_ = declare_parameter<std::string>("rgb_format", "MJPG");
    if (width_ <= 0 || height_ <= 0 || fps_ <= 0.0) {
      throw std::invalid_argument("width, height, and fps must be positive");
    }
    if (rgb_format_.size() != 4) {
      throw std::invalid_argument("rgb_format must be a four-character V4L2 format such as MJPG or YUYV");
    }
    video_device_index_ = resolveVideoDeviceIndex(
        video_device_, width_, height_, rgb_format_);
    if (video_device_ == "auto") {
      RCLCPP_INFO(get_logger(),
                  "Auto-selected RGB /dev/video%d for %s %dx%d",
                  video_device_index_, rgb_format_.c_str(), width_, height_);
    }
    request_registration_ = declare_parameter<bool>("depth_to_color", true);
    depth_mirror_ = declare_parameter<bool>("depth_mirror", false);
    sync_tolerance_ms_ = declare_parameter<double>("sync_tolerance_ms", 20.0);
    color_frame_id_ = declare_parameter<std::string>(
        "color_frame_id", "camera_color_optical_frame");
    depth_frame_id_ = declare_parameter<std::string>(
        "depth_frame_id", "camera_depth_optical_frame");

    const auto color_topic = declare_parameter<std::string>(
        "color_topic", "/camera/color/image_raw");
    const auto color_info_topic = declare_parameter<std::string>(
        "color_info_topic", "/camera/color/camera_info");
    const auto depth_topic = declare_parameter<std::string>(
        "depth_topic", "/camera/depth/image_raw");
    const auto depth_info_topic = declare_parameter<std::string>(
        "depth_info_topic", "/camera/depth/camera_info");
    const auto color_info_url = declare_parameter<std::string>(
        "color_camera_info_url", "");
    const auto depth_info_url = declare_parameter<std::string>(
        "depth_camera_info_url", "");
    color_camera_matrix_ = declare_parameter<std::vector<double>>(
        "color_camera_matrix", std::vector<double>{});
    color_distortion_coefficients_ = declare_parameter<std::vector<double>>(
        "color_distortion_coefficients", std::vector<double>{});
    depth_camera_matrix_ = declare_parameter<std::vector<double>>(
        "depth_camera_matrix", std::vector<double>{});
    depth_distortion_coefficients_ = declare_parameter<std::vector<double>>(
        "depth_distortion_coefficients", std::vector<double>{});
    // Expose the SDK's Depth -> RGB transform for consumers that need to
    // publish/use the corresponding TF. Translation remains in SDK units.
    depth_to_color_rotation_ = declare_parameter<std::vector<double>>(
        "depth_to_color_rotation", std::vector<double>{});
    depth_to_color_translation_sdk_units_ = declare_parameter<std::vector<double>>(
        "depth_to_color_translation_sdk_units", std::vector<double>{});

    if (sync_tolerance_ms_ < 0.0) {
      throw std::invalid_argument("sync_tolerance_ms cannot be negative");
    }
    validateCalibration(color_camera_matrix_, color_distortion_coefficients_, "color");
    validateCalibration(depth_camera_matrix_, depth_distortion_coefficients_, "depth");
    if (!depth_to_color_rotation_.empty() && depth_to_color_rotation_.size() != 9) {
      throw std::invalid_argument("depth_to_color_rotation must contain 9 row-major values");
    }
    if (!depth_to_color_translation_sdk_units_.empty() &&
        depth_to_color_translation_sdk_units_.size() != 3) {
      throw std::invalid_argument("depth_to_color_translation_sdk_units must contain 3 values");
    }

    color_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(
        this, "astra_color");
    depth_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(
        this, "astra_depth");
    if (!color_info_url.empty() && !color_info_manager_->loadCameraInfo(color_info_url)) {
      RCLCPP_WARN(get_logger(), "Could not load color calibration from '%s'", color_info_url.c_str());
    }
    if (!depth_info_url.empty() && !depth_info_manager_->loadCameraInfo(depth_info_url)) {
      RCLCPP_WARN(get_logger(), "Could not load depth calibration from '%s'", depth_info_url.c_str());
    }
    if (!color_info_manager_->isCalibrated() && color_camera_matrix_.empty()) {
      RCLCPP_WARN(get_logger(), "RGB CameraInfo is uncalibrated (K[0] = 0); set color_camera_info_url to a calibration YAML");
    }
    if (!depth_info_manager_->isCalibrated() && depth_camera_matrix_.empty()) {
      RCLCPP_WARN(get_logger(), "Depth CameraInfo is uncalibrated (K[0] = 0); set depth_camera_info_url to a calibration YAML");
    }

    const auto qos = rclcpp::SensorDataQoS();
    color_pub_ = create_publisher<sensor_msgs::msg::Image>(color_topic, qos);
    color_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(color_info_topic, qos);
    depth_pub_ = create_publisher<sensor_msgs::msg::Image>(depth_topic, qos);
    depth_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(depth_info_topic, qos);
    openOpenNI();
    openColorCamera();
    running_.store(true);
    color_capture_thread_ = std::thread(&AstraCameraNode::colorCaptureLoop, this);
    capture_thread_ = std::thread(&AstraCameraNode::captureLoop, this);
  }

  ~AstraCameraNode() override {
    running_.store(false);
    color_frames_cv_.notify_all();
    if (capture_thread_.joinable()) {
      capture_thread_.join();
    }
    if (color_capture_thread_.joinable()) {
      color_capture_thread_.join();
    }
    if (color_capture_.isOpened()) {
      color_capture_.release();
    }
    if (depth_stream_.isValid()) {
      depth_stream_.stop();
      depth_stream_.destroy();
    }
    if (device_.isValid()) {
      device_.close();
    }
    if (openni_initialized_) {
      openni::OpenNI::shutdown();
    }
  }

 private:
  using SteadyClock = std::chrono::steady_clock;

  struct ColorSample {
    cv::Mat image;
    SteadyClock::time_point received_at;
    builtin_interfaces::msg::Time stamp;
  };

  static constexpr std::size_t kColorQueueLimit = 12;

  static bool supportsFrameSize(int fd, uint32_t pixel_format,
                                uint32_t width, uint32_t height) {
    bool enumerated_sizes = false;
    for (uint32_t index = 0;; ++index) {
      v4l2_frmsizeenum frame_size{};
      frame_size.index = index;
      frame_size.pixel_format = pixel_format;
      if (::ioctl(fd, VIDIOC_ENUM_FRAMESIZES, &frame_size) < 0) {
        // Some drivers expose the pixel format without enumerating sizes.
        return !enumerated_sizes;
      }
      enumerated_sizes = true;
      if (frame_size.type == V4L2_FRMSIZE_TYPE_DISCRETE &&
          frame_size.discrete.width == width &&
          frame_size.discrete.height == height) {
        return true;
      }
      if (frame_size.type == V4L2_FRMSIZE_TYPE_STEPWISE ||
          frame_size.type == V4L2_FRMSIZE_TYPE_CONTINUOUS) {
        const auto& range = frame_size.stepwise;
        const bool in_range = width >= range.min_width && width <= range.max_width &&
            height >= range.min_height && height <= range.max_height;
        const bool on_step = frame_size.type == V4L2_FRMSIZE_TYPE_CONTINUOUS ||
            (range.step_width > 0 && range.step_height > 0 &&
             (width - range.min_width) % range.step_width == 0 &&
             (height - range.min_height) % range.step_height == 0);
        if (in_range && on_step) {
          return true;
        }
      }
    }
  }

  static bool supportsCaptureFormat(const std::filesystem::path& device_path,
                                    uint32_t pixel_format,
                                    uint32_t width, uint32_t height) {
    const int fd = ::open(device_path.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) {
      return false;
    }

    bool supported = false;
    v4l2_capability capabilities{};
    if (::ioctl(fd, VIDIOC_QUERYCAP, &capabilities) == 0) {
      const uint32_t device_caps = capabilities.device_caps != 0
          ? capabilities.device_caps : capabilities.capabilities;
      if ((device_caps & V4L2_CAP_VIDEO_CAPTURE) != 0) {
        for (uint32_t index = 0;; ++index) {
          v4l2_fmtdesc format{};
          format.index = index;
          format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
          if (::ioctl(fd, VIDIOC_ENUM_FMT, &format) < 0) {
            break;
          }
          if (format.pixelformat == pixel_format &&
              supportsFrameSize(fd, pixel_format, width, height)) {
            supported = true;
            break;
          }
        }
      }
    }
    ::close(fd);
    return supported;
  }

  static int autoDetectVideoDevice(int width, int height,
                                  const std::string& rgb_format) {
    if (rgb_format.size() != 4) {
      throw std::invalid_argument("rgb_format must be a four-character V4L2 format");
    }
    const uint32_t pixel_format = v4l2_fourcc(
        rgb_format[0], rgb_format[1], rgb_format[2], rgb_format[3]);
    static const std::regex node_pattern(R"(video([0-9]+))");
    std::vector<int> candidates;
    std::error_code error;
    for (const auto& entry : std::filesystem::directory_iterator("/dev", error)) {
      std::smatch match;
      const auto filename = entry.path().filename().string();
      if (std::regex_match(filename, match, node_pattern)) {
        candidates.push_back(std::stoi(match[1].str()));
      }
    }
    std::sort(candidates.begin(), candidates.end());
    candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());

    for (const int index : candidates) {
      const auto path = std::filesystem::path("/dev") /
          ("video" + std::to_string(index));
      if (supportsCaptureFormat(path, pixel_format,
                                static_cast<uint32_t>(width),
                                static_cast<uint32_t>(height))) {
        return index;
      }
    }

    throw std::runtime_error(
        "Could not auto-detect an RGB V4L2 device supporting " + rgb_format + " " +
        std::to_string(width) + "x" + std::to_string(height) +
        ". Check `v4l2-ctl --list-formats-ext` and camera permissions, or set "
        "video_device to a specific /dev/videoN or /dev/v4l/by-id path.");
  }

  static int resolveVideoDeviceIndex(const std::string& configured_device,
                                     int width, int height,
                                     const std::string& rgb_format) {
    if (configured_device == "auto") {
      return autoDetectVideoDevice(width, height, rgb_format);
    }

    static const std::regex index_pattern(R"((?:/dev/video)?([0-9]+))");
    static const std::regex node_pattern(R"(video([0-9]+))");
    std::smatch match;
    if (std::regex_match(configured_device, match, index_pattern)) {
      return std::stoi(match[1].str());
    }

    // Resolve stable /dev/v4l/by-id and /dev/v4l/by-path symlinks to the
    // current /dev/videoN node before passing its index to OpenCV.
    std::error_code error;
    const auto resolved = std::filesystem::canonical(configured_device, error);
    const auto resolved_name = error ? std::string{} : resolved.filename().string();
    if (!error && std::regex_match(resolved_name, match, node_pattern)) {
      return std::stoi(match[1].str());
    }

    throw std::invalid_argument(
        "video_device must be 'auto', a V4L2 index (for example 1 or /dev/video1), "
        "or a symlink resolving to /dev/videoN; got '" + configured_device + "'");
  }

  void openOpenNI() {
    if (OPENNI2_REDIST_DEFAULT[0] != '\0') {
      if (setenv("OPENNI2_REDIST", OPENNI2_REDIST_DEFAULT, 1) != 0) {
        throw std::runtime_error("Could not set OPENNI2_REDIST to the SDK used at build time");
      }
      RCLCPP_INFO(get_logger(), "Using OpenNI2 drivers from %s",
                  OPENNI2_REDIST_DEFAULT);
    }
    const auto status = openni::OpenNI::initialize();
    if (status != openni::STATUS_OK) {
      throw std::runtime_error(std::string("OpenNI initialize failed: ") +
                               openni::OpenNI::getExtendedError());
    }
    openni_initialized_ = true;

    if (device_.open(openni::ANY_DEVICE) != openni::STATUS_OK) {
      throw std::runtime_error(std::string("Could not open Astra/OpenNI device: ") +
                               openni::OpenNI::getExtendedError());
    }
    if (!device_.getSensorInfo(openni::SENSOR_DEPTH)) {
      throw std::runtime_error("OpenNI device does not expose a depth sensor");
    }

    if (request_registration_ && device_.isImageRegistrationModeSupported(
                                     openni::IMAGE_REGISTRATION_DEPTH_TO_COLOR)) {
      const auto registration_status = device_.setImageRegistrationMode(
          openni::IMAGE_REGISTRATION_DEPTH_TO_COLOR);
      registration_active_ = registration_status == openni::STATUS_OK &&
          device_.getImageRegistrationMode() == openni::IMAGE_REGISTRATION_DEPTH_TO_COLOR;
    }
    if (registration_active_) {
      RCLCPP_INFO(get_logger(), "Depth-to-color registration enabled");
    } else if (!request_registration_) {
      RCLCPP_WARN(get_logger(),
                  "Depth-to-color registration disabled; publishing native depth coordinates");
    }

    if (depth_stream_.create(device_, openni::SENSOR_DEPTH) != openni::STATUS_OK) {
      throw std::runtime_error(std::string("Could not create OpenNI depth stream: ") +
                               openni::OpenNI::getExtendedError());
    }
    if (depth_stream_.setMirroringEnabled(depth_mirror_) != openni::STATUS_OK) {
      throw std::runtime_error(std::string("Could not set OpenNI depth mirroring: ") +
                               openni::OpenNI::getExtendedError());
    }
    if (depth_stream_.start() != openni::STATUS_OK) {
      throw std::runtime_error(std::string("Could not start OpenNI depth stream: ") +
                               openni::OpenNI::getExtendedError());
    }
    if (request_registration_ && !registration_active_) {
      const auto mode = depth_stream_.getVideoMode();
      prepareSoftwareRegistration(mode.getResolutionX(), mode.getResolutionY());
      software_registration_active_ = true;
      RCLCPP_INFO(get_logger(),
                  "OpenNI hardware registration unavailable; software depth-to-color registration enabled");
    }
  }

  void prepareSoftwareRegistration(int depth_width, int depth_height) {
    if (color_camera_matrix_.size() != 9 ||
        depth_camera_matrix_.size() != 9 ||
        depth_to_color_rotation_.size() != 9 ||
        depth_to_color_translation_sdk_units_.size() != 3) {
      throw std::runtime_error(
          "Software depth registration requires color/depth intrinsics and depth-to-color extrinsics");
    }
    if (depth_width != width_ || depth_height != height_) {
      throw std::runtime_error(
          "Software depth registration requires RGB and depth calibration resolution to match; "
          "received depth " + std::to_string(depth_width) + "x" +
          std::to_string(depth_height) + " but configured RGB " +
          std::to_string(width_) + "x" + std::to_string(height_));
    }

    cv::Mat depth_matrix(3, 3, CV_64F);
    cv::Mat color_matrix(3, 3, CV_64F);
    std::copy(depth_camera_matrix_.begin(), depth_camera_matrix_.end(),
              depth_matrix.ptr<double>());
    std::copy(color_camera_matrix_.begin(), color_camera_matrix_.end(),
              color_matrix.ptr<double>());
    cv::Mat depth_distortion(1, static_cast<int>(depth_distortion_coefficients_.size()),
                             CV_64F);
    std::copy(depth_distortion_coefficients_.begin(),
              depth_distortion_coefficients_.end(), depth_distortion.ptr<double>());

    depth_to_color_rotation_matrix_ = cv::Matx33d(
        depth_to_color_rotation_[0], depth_to_color_rotation_[1],
        depth_to_color_rotation_[2], depth_to_color_rotation_[3],
        depth_to_color_rotation_[4], depth_to_color_rotation_[5],
        depth_to_color_rotation_[6], depth_to_color_rotation_[7],
        depth_to_color_rotation_[8]);
    depth_to_color_translation_m_ = cv::Vec3d(
        depth_to_color_translation_sdk_units_[0] * 0.001,
        depth_to_color_translation_sdk_units_[1] * 0.001,
        depth_to_color_translation_sdk_units_[2] * 0.001);
    color_fx_ = color_matrix.at<double>(0, 0);
    color_fy_ = color_matrix.at<double>(1, 1);
    color_cx_ = color_matrix.at<double>(0, 2);
    color_cy_ = color_matrix.at<double>(1, 2);
    if (color_fx_ <= 0.0 || color_fy_ <= 0.0) {
      throw std::runtime_error("Color camera focal lengths must be positive for depth registration");
    }
    color_distortion_ = color_distortion_coefficients_;

    std::vector<cv::Point2f> depth_pixels;
    depth_pixels.reserve(static_cast<std::size_t>(depth_width) * depth_height);
    for (int y = 0; y < depth_height; ++y) {
      for (int x = 0; x < depth_width; ++x) {
        depth_pixels.emplace_back(static_cast<float>(x), static_cast<float>(y));
      }
    }
    cv::undistortPoints(depth_pixels, depth_rays_, depth_matrix,
                        depth_distortion);
  }

  cv::Mat registerDepthToColor(const cv::Mat& depth_mm,
                               int color_width, int color_height) const {
    cv::Mat registered = cv::Mat::zeros(color_height, color_width, CV_16UC1);
    const double k1 = color_distortion_.size() > 0 ? color_distortion_[0] : 0.0;
    const double k2 = color_distortion_.size() > 1 ? color_distortion_[1] : 0.0;
    const double p1 = color_distortion_.size() > 2 ? color_distortion_[2] : 0.0;
    const double p2 = color_distortion_.size() > 3 ? color_distortion_[3] : 0.0;
    const double k3 = color_distortion_.size() > 4 ? color_distortion_[4] : 0.0;
    std::size_t ray_index = 0;

    for (int y = 0; y < depth_mm.rows; ++y) {
      const auto* source = depth_mm.ptr<std::uint16_t>(y);
      for (int x = 0; x < depth_mm.cols; ++x, ++ray_index) {
        const std::uint16_t depth_value = source[x];
        if (depth_value == 0) {
          continue;
        }

        const double depth_z = static_cast<double>(depth_value) * 0.001;
        const auto& ray = depth_rays_[ray_index];
        const cv::Vec3d point_depth(ray.x * depth_z, ray.y * depth_z, depth_z);
        const cv::Vec3d point_color =
            depth_to_color_rotation_matrix_ * point_depth +
            depth_to_color_translation_m_;
        if (point_color[2] <= 0.0) {
          continue;
        }

        const double x_normalized = point_color[0] / point_color[2];
        const double y_normalized = point_color[1] / point_color[2];
        const double radius2 = x_normalized * x_normalized +
            y_normalized * y_normalized;
        const double radius4 = radius2 * radius2;
        const double radial = 1.0 + k1 * radius2 + k2 * radius4 +
            k3 * radius4 * radius2;
        const double x_distorted = x_normalized * radial +
            2.0 * p1 * x_normalized * y_normalized +
            p2 * (radius2 + 2.0 * x_normalized * x_normalized);
        const double y_distorted = y_normalized * radial +
            p1 * (radius2 + 2.0 * y_normalized * y_normalized) +
            2.0 * p2 * x_normalized * y_normalized;
        const int u = cvRound(color_fx_ * x_distorted + color_cx_);
        const int v = cvRound(color_fy_ * y_distorted + color_cy_);
        if (u < 0 || u >= color_width || v < 0 || v >= color_height) {
          continue;
        }

        const auto color_depth_mm = static_cast<std::uint16_t>(std::clamp(
            std::lround(point_color[2] * 1000.0), 1L,
            static_cast<long>(std::numeric_limits<std::uint16_t>::max())));
        auto& destination = registered.ptr<std::uint16_t>(v)[u];
        if (destination == 0 || color_depth_mm < destination) {
          destination = color_depth_mm;
        }
      }
    }
    return registered;
  }

  void openColorCamera() {
    // The V4L2 backend expects an integer index. Passing a path string selects
    // OpenCV's filename overload, which this backend cannot open on Linux.
    color_capture_.open(video_device_index_, cv::CAP_V4L2);
    if (!color_capture_.isOpened()) {
      throw std::runtime_error("Could not open RGB device " + video_device_ +
                               " (V4L2 index " +
                               std::to_string(video_device_index_) + ")");
    }
    color_capture_.set(cv::CAP_PROP_FOURCC,
                       cv::VideoWriter::fourcc(rgb_format_[0], rgb_format_[1],
                                               rgb_format_[2], rgb_format_[3]));
    color_capture_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
    color_capture_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
    color_capture_.set(cv::CAP_PROP_FPS, fps_);
    color_capture_.set(cv::CAP_PROP_BUFFERSIZE, 1);
    RCLCPP_INFO(get_logger(),
                "Opened RGB /dev/video%d (configured device '%s') at requested %dx%d %.1f FPS (%s)",
                video_device_index_, video_device_.c_str(), width_, height_, fps_,
                rgb_format_.c_str());
  }

  static void validateCalibration(const std::vector<double>& matrix,
                                  const std::vector<double>& distortion,
                                  const char* stream_name) {
    if (matrix.empty() != distortion.empty()) {
      throw std::invalid_argument(std::string(stream_name) +
                                  " camera matrix and distortion coefficients must both be set");
    }
    if (!matrix.empty() && matrix.size() != 9) {
      throw std::invalid_argument(std::string(stream_name) +
                                  " camera matrix must contain 9 row-major values");
    }
    if (!distortion.empty() && distortion.size() != 5) {
      throw std::invalid_argument(std::string(stream_name) +
                                  " distortion coefficients must contain 5 values [k1,k2,p1,p2,k3]");
    }
  }

  sensor_msgs::msg::CameraInfo cameraInfo(
      camera_info_manager::CameraInfoManager& manager,
      const std_msgs::msg::Header& header, int width, int height,
      bool color_calibration) {
    auto info = manager.getCameraInfo();
    const auto& matrix = color_calibration ? color_camera_matrix_ : depth_camera_matrix_;
    const auto& distortion = color_calibration
        ? color_distortion_coefficients_ : depth_distortion_coefficients_;
    if (!matrix.empty()) {
      info.width = static_cast<std::uint32_t>(width);
      info.height = static_cast<std::uint32_t>(height);
      info.distortion_model = "plumb_bob";
      std::copy(matrix.begin(), matrix.end(), info.k.begin());
      info.d = distortion;
      info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
      info.p.fill(0.0);
      info.p[0] = matrix[0];
      info.p[2] = matrix[2];
      info.p[5] = matrix[4];
      info.p[6] = matrix[5];
      info.p[10] = 1.0;
    } else if (!manager.isCalibrated()) {
      info.width = static_cast<std::uint32_t>(width);
      info.height = static_cast<std::uint32_t>(height);
      info.distortion_model = "plumb_bob";
      info.k.fill(0.0);
      info.d.clear();
      info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
      info.p.fill(0.0);
    } else if (info.width != static_cast<std::uint32_t>(width) ||
               info.height != static_cast<std::uint32_t>(height)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "CameraInfo calibration resolution differs from image resolution; verify calibration YAML");
    }
    info.header = header;
    return info;
  }

  bool readDepth(cv::Mat& depth_mm, SteadyClock::time_point& received_at,
                 builtin_interfaces::msg::Time& stamp) {
    openni::VideoStream* streams[] = {&depth_stream_};
    int ready_index = -1;
    const auto status = openni::OpenNI::waitForAnyStream(
        streams, 1, &ready_index, 1000);
    if (status != openni::STATUS_OK) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Waiting for OpenNI depth frame failed: %s",
                           openni::OpenNI::getExtendedError());
      return false;
    }

    openni::VideoFrameRef frame;
    if (depth_stream_.readFrame(&frame) != openni::STATUS_OK || !frame.isValid()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Reading OpenNI depth frame failed: %s",
                           openni::OpenNI::getExtendedError());
      return false;
    }
    received_at = SteadyClock::now();
    stamp = now().to_msg();
    const int width = frame.getWidth();
    const int height = frame.getHeight();
    const int stride = frame.getStrideInBytes();
    const int data_size = frame.getDataSize();
    if (width <= 0 || height <= 0 || stride < width * 2) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "OpenNI returned invalid depth dimensions or stride");
      return false;
    }
    const auto required_size = static_cast<std::int64_t>(height - 1) * stride +
        static_cast<std::int64_t>(width) * sizeof(uint16_t);
    if (data_size < required_size) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "OpenNI depth frame data is shorter than its dimensions and stride");
      return false;
    }

    const auto pixel_format = frame.getVideoMode().getPixelFormat();
    if (pixel_format != openni::PIXEL_FORMAT_DEPTH_1_MM &&
        pixel_format != openni::PIXEL_FORMAT_DEPTH_100_UM) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "Unsupported OpenNI depth pixel format: %d",
                            static_cast<int>(pixel_format));
      return false;
    }

    depth_mm.create(height, width, CV_16UC1);
    const auto* bytes = static_cast<const std::uint8_t*>(frame.getData());
    for (int y = 0; y < height; ++y) {
      const auto* source = reinterpret_cast<const uint16_t*>(bytes + y * stride);
      auto* destination = depth_mm.ptr<uint16_t>(y);
      if (pixel_format == openni::PIXEL_FORMAT_DEPTH_1_MM) {
        std::copy(source, source + width, destination);
      } else {
        for (int x = 0; x < width; ++x) {
          destination[x] = static_cast<uint16_t>(std::lround(source[x] * 0.1));
        }
      }
    }
    return true;
  }

  void colorCaptureLoop() {
    while (running_.load() && rclcpp::ok()) {
      cv::Mat color_bgr;
      if (!color_capture_.read(color_bgr) || color_bgr.empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "No RGB frame received from %s", video_device_.c_str());
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        continue;
      }

      ColorSample sample;
      sample.image = std::move(color_bgr);
      sample.received_at = SteadyClock::now();
      sample.stamp = now().to_msg();
      bool dropped_oldest = false;
      std::uint64_t queue_drops = 0;
      {
        std::lock_guard<std::mutex> lock(color_frames_mutex_);
        if (color_frames_.size() >= kColorQueueLimit) {
          color_frames_.pop_front();
          ++color_queue_drops_;
          dropped_oldest = true;
          queue_drops = color_queue_drops_;
        }
        color_frames_.push_back(std::move(sample));
      }
      if (dropped_oldest) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "RGB matching queue is full; dropping oldest frame "
            "(total queue drops=%lu, queue limit=%zu)",
            static_cast<unsigned long>(queue_drops), kColorQueueLimit);
      }
      color_frames_cv_.notify_one();
    }
  }

  bool takeNearestColorFrame(SteadyClock::time_point target,
                             cv::Mat& color_bgr,
                             SteadyClock::time_point& color_received_at,
                             builtin_interfaces::msg::Time& color_stamp,
                             double& skew_ms) {
    std::unique_lock<std::mutex> lock(color_frames_mutex_);
    const auto tolerance = std::chrono::duration_cast<SteadyClock::duration>(
        std::chrono::duration<double, std::milli>(sync_tolerance_ms_));
    const auto earliest_candidate_at = target - tolerance;
    const auto latest_candidate_at = target + tolerance;
    const bool matching_window_complete = color_frames_cv_.wait_for(
        lock, std::chrono::milliseconds(75), [this, latest_candidate_at]() {
          return !running_.load() ||
              (!color_frames_.empty() &&
               color_frames_.back().received_at >= latest_candidate_at);
        });
    if (!running_.load() || color_frames_.empty()) {
      return false;
    }
    if (!matching_window_complete) {
      while (!color_frames_.empty() &&
             color_frames_.front().received_at < earliest_candidate_at) {
        color_frames_.pop_front();
      }
      return false;
    }
    while (!color_frames_.empty() &&
           color_frames_.front().received_at < earliest_candidate_at) {
      color_frames_.pop_front();
    }
    if (color_frames_.empty() ||
        color_frames_.front().received_at > latest_candidate_at) {
      return false;
    }

    std::size_t best_index = 0;
    auto best_delta = color_frames_.front().received_at - target;
    auto best_abs_delta = best_delta < SteadyClock::duration::zero()
        ? -best_delta : best_delta;
    for (std::size_t index = 1; index < color_frames_.size(); ++index) {
      const auto delta = color_frames_[index].received_at - target;
      const auto abs_delta = delta < SteadyClock::duration::zero()
          ? -delta : delta;
      if (abs_delta < best_abs_delta) {
        best_index = index;
        best_delta = delta;
        best_abs_delta = abs_delta;
      }
    }
    if (best_abs_delta > tolerance) {
      return false;
    }

    color_received_at = color_frames_[best_index].received_at;
    color_stamp = color_frames_[best_index].stamp;
    color_bgr = std::move(color_frames_[best_index].image);
    skew_ms = std::chrono::duration<double, std::milli>(best_delta).count();
    for (std::size_t index = 0; index <= best_index; ++index) {
      color_frames_.pop_front();
    }
    return true;
  }

  void captureLoop() {
    auto stats_window_start = SteadyClock::now();
    std::uint64_t matched_pairs = 0;
    std::uint64_t unmatched_depth_frames = 0;
    double absolute_skew_sum_ms = 0.0;
    double maximum_absolute_skew_ms = 0.0;
    const auto logSyncStats = [&]() {
      const auto elapsed = std::chrono::duration<double>(
          SteadyClock::now() - stats_window_start).count();
      if (elapsed < 5.0) {
        return;
      }
      if (matched_pairs == 0) {
        RCLCPP_WARN(get_logger(),
                    "RGB/depth sync over %.1f s: no matched pairs, "
                    "unmatched depth frames=%lu (limit=%.1f ms)",
                    elapsed, static_cast<unsigned long>(unmatched_depth_frames),
                    sync_tolerance_ms_);
      } else {
        RCLCPP_INFO(get_logger(),
                    "RGB/depth sync over %.1f s: matched=%lu, "
                    "unmatched depth frames=%lu, avg receive-time skew=%.2f ms, "
                    "max=%.2f ms (limit=%.1f ms)",
                    elapsed, static_cast<unsigned long>(matched_pairs),
                    static_cast<unsigned long>(unmatched_depth_frames),
                    absolute_skew_sum_ms / static_cast<double>(matched_pairs),
                    maximum_absolute_skew_ms, sync_tolerance_ms_);
      }
      stats_window_start = SteadyClock::now();
      matched_pairs = 0;
      unmatched_depth_frames = 0;
      absolute_skew_sum_ms = 0.0;
      maximum_absolute_skew_ms = 0.0;
    };

    while (running_.load() && rclcpp::ok()) {
      cv::Mat depth_mm;
      SteadyClock::time_point depth_received_at;
      builtin_interfaces::msg::Time depth_stamp;
      if (!readDepth(depth_mm, depth_received_at, depth_stamp)) {
        continue;
      }

      cv::Mat color_bgr;
      SteadyClock::time_point color_received_at;
      builtin_interfaces::msg::Time color_stamp;
      double skew_ms = 0.0;
      if (!takeNearestColorFrame(depth_received_at, color_bgr,
                                 color_received_at, color_stamp, skew_ms)) {
        ++unmatched_depth_frames;
        logSyncStats();
        continue;
      }
      const double absolute_skew_ms = std::abs(skew_ms);
      ++matched_pairs;
      absolute_skew_sum_ms += absolute_skew_ms;
      maximum_absolute_skew_ms =
          std::max(maximum_absolute_skew_ms, absolute_skew_ms);
      logSyncStats();
      if (std::abs(skew_ms) > sync_tolerance_ms_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "Dropping RGB/depth pair with %.1f ms receive-time skew (limit %.1f ms)",
                             std::abs(skew_ms), sync_tolerance_ms_);
        continue;
      }

      if (color_bgr.cols != width_ || color_bgr.rows != height_) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                              "RGB frame resolution %dx%d differs from calibrated resolution %dx%d; dropping pair",
                              color_bgr.cols, color_bgr.rows, width_, height_);
        continue;
      }
      if (software_registration_active_ &&
          (depth_mm.cols != width_ || depth_mm.rows != height_)) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                              "Depth frame resolution %dx%d differs from calibrated resolution %dx%d; dropping pair",
                              depth_mm.cols, depth_mm.rows, width_, height_);
        continue;
      }

      if (registration_active_ && depth_mm.cols != color_bgr.cols) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "Depth-to-color mode is active but RGB/depth widths differ (%d vs %d)",
                             color_bgr.cols, depth_mm.cols);
      }
      if (registration_active_ &&
          (depth_mm.cols != color_bgr.cols || depth_mm.rows != color_bgr.rows)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "Registered depth dimensions differ from RGB; dropping pair");
        continue;
      }
      const bool aligned = registration_active_ || software_registration_active_;
      const cv::Mat depth_for_publish = software_registration_active_
          ? registerDepthToColor(depth_mm, color_bgr.cols, color_bgr.rows)
          : depth_mm;
      std_msgs::msg::Header color_header;
      color_header.stamp = color_stamp;
      color_header.frame_id = color_frame_id_;
      std_msgs::msg::Header depth_header;
      depth_header.stamp = depth_stamp;
      depth_header.frame_id = aligned ? color_frame_id_ : depth_frame_id_;

      const auto color_message = cv_bridge::CvImage(
          color_header, sensor_msgs::image_encodings::BGR8, color_bgr).toImageMsg();
      const auto depth_message = cv_bridge::CvImage(
          depth_header, sensor_msgs::image_encodings::TYPE_16UC1,
          depth_for_publish).toImageMsg();
      auto color_info = cameraInfo(*color_info_manager_, color_header,
                                   color_bgr.cols, color_bgr.rows, true);
      auto depth_info = aligned
          ? cameraInfo(*color_info_manager_, depth_header, depth_for_publish.cols,
                       depth_for_publish.rows, true)
          : cameraInfo(*depth_info_manager_, depth_header, depth_for_publish.cols,
                       depth_for_publish.rows, false);

      color_pub_->publish(*color_message);
      color_info_pub_->publish(color_info);
      depth_pub_->publish(*depth_message);
      depth_info_pub_->publish(depth_info);
    }
  }

  std::string video_device_;
  int video_device_index_{-1};
  std::string rgb_format_;
  std::string color_frame_id_;
  std::string depth_frame_id_;
  std::vector<double> color_camera_matrix_;
  std::vector<double> color_distortion_coefficients_;
  std::vector<double> depth_camera_matrix_;
  std::vector<double> depth_distortion_coefficients_;
  std::vector<double> depth_to_color_rotation_;
  std::vector<double> depth_to_color_translation_sdk_units_;
  int width_{640};
  int height_{480};
  double fps_{30.0};
  double sync_tolerance_ms_{20.0};
  bool request_registration_{true};
  bool registration_active_{false};
  bool software_registration_active_{false};
  bool depth_mirror_{false};
  bool openni_initialized_{false};
  cv::Matx33d depth_to_color_rotation_matrix_{cv::Matx33d::eye()};
  cv::Vec3d depth_to_color_translation_m_{0.0, 0.0, 0.0};
  std::vector<cv::Point2f> depth_rays_;
  std::vector<double> color_distortion_;
  double color_fx_{0.0};
  double color_fy_{0.0};
  double color_cx_{0.0};
  double color_cy_{0.0};

  openni::Device device_;
  openni::VideoStream depth_stream_;
  cv::VideoCapture color_capture_;
  std::unique_ptr<camera_info_manager::CameraInfoManager> color_info_manager_;
  std::unique_ptr<camera_info_manager::CameraInfoManager> depth_info_manager_;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr color_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr color_info_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_pub_;
  std::atomic<bool> running_{false};
  std::thread capture_thread_;
  std::thread color_capture_thread_;
  std::mutex color_frames_mutex_;
  std::condition_variable color_frames_cv_;
  std::deque<ColorSample> color_frames_;
  std::uint64_t color_queue_drops_{0};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<AstraCameraNode>();
    rclcpp::spin(node);
  } catch (const std::exception& error) {
    std::cerr << "astra_camera_node failed: " << error.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
