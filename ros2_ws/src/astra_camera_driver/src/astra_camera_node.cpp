#include <OpenNI.h>

#include <camera_info_manager/camera_info_manager.hpp>
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif
#include <fcntl.h>
#include <linux/videodev2.h>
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
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <memory>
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
    sync_tolerance_ms_ = declare_parameter<double>("sync_tolerance_ms", 60.0);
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
    capture_thread_ = std::thread(&AstraCameraNode::captureLoop, this);
  }

  ~AstraCameraNode() override {
    running_.store(false);
    if (capture_thread_.joinable()) {
      capture_thread_.join();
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
    if (request_registration_ && !registration_active_) {
      RCLCPP_WARN(get_logger(), "Depth-to-color registration is unsupported; publishing native depth coordinates");
    } else if (registration_active_) {
      RCLCPP_INFO(get_logger(), "Depth-to-color registration enabled");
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

  bool readDepth(cv::Mat& depth_mm, SteadyClock::time_point& received_at) {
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

  void captureLoop() {
    while (running_.load() && rclcpp::ok()) {
      cv::Mat depth_mm;
      SteadyClock::time_point depth_received_at;
      if (!readDepth(depth_mm, depth_received_at)) {
        continue;
      }

      cv::Mat color_bgr;
      if (!color_capture_.read(color_bgr) || color_bgr.empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "No RGB frame received from %s", video_device_.c_str());
        continue;
      }
      const auto color_received_at = SteadyClock::now();
      const auto skew = std::chrono::duration<double, std::milli>(
          color_received_at - depth_received_at).count();
      if (skew > sync_tolerance_ms_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "Dropping RGB/depth pair with %.1f ms receive-time skew (limit %.1f ms)",
                             skew, sync_tolerance_ms_);
        continue;
      }

      if (registration_active_ && depth_mm.cols != color_bgr.cols) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "Depth-to-color mode is active but RGB/depth widths differ (%d vs %d)",
                             color_bgr.cols, depth_mm.cols);
      }
      const bool aligned = registration_active_ &&
          depth_mm.cols == color_bgr.cols && depth_mm.rows == color_bgr.rows;
      const auto stamp = now();
      std_msgs::msg::Header color_header;
      color_header.stamp = stamp;
      color_header.frame_id = color_frame_id_;
      std_msgs::msg::Header depth_header;
      depth_header.stamp = stamp;
      depth_header.frame_id = aligned ? color_frame_id_ : depth_frame_id_;

      const auto color_message = cv_bridge::CvImage(
          color_header, sensor_msgs::image_encodings::BGR8, color_bgr).toImageMsg();
      const auto depth_message = cv_bridge::CvImage(
          depth_header, sensor_msgs::image_encodings::TYPE_16UC1, depth_mm).toImageMsg();
      auto color_info = cameraInfo(*color_info_manager_, color_header,
                                   color_bgr.cols, color_bgr.rows, true);
      auto depth_info = aligned
          ? cameraInfo(*color_info_manager_, depth_header, depth_mm.cols,
                       depth_mm.rows, true)
          : cameraInfo(*depth_info_manager_, depth_header, depth_mm.cols,
                       depth_mm.rows, false);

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
  double sync_tolerance_ms_{60.0};
  bool request_registration_{true};
  bool registration_active_{false};
  bool depth_mirror_{false};
  bool openni_initialized_{false};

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
