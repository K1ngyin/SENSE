#include <OpenNI.h>

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>

#ifndef OPENNI2_REDIST_DEFAULT
#define OPENNI2_REDIST_DEFAULT ""
#endif

namespace {

void writeLittleEndian(std::uint64_t value, int byte_count) {
    for (int i = 0; i < byte_count; ++i) {
        const char byte = static_cast<char>((value >> (8 * i)) & 0xff);
        std::cout.write(&byte, 1);
    }
}

bool writeStreamFrame(const openni::VideoFrameRef& frame, bool aligned) {
    const int width = frame.getWidth();
    const int height = frame.getHeight();
    const int stride = frame.getStrideInBytes();
    const int data_size = frame.getDataSize();
    if (width <= 0 || height <= 0 || stride < width * 2 ||
        data_size < static_cast<std::int64_t>(height - 1) * stride +
                        static_cast<std::int64_t>(width) * 2) {
        std::cerr << "OpenNI returned an invalid depth frame.\n";
        return false;
    }

    const auto pixel_format = frame.getVideoMode().getPixelFormat();
    std::uint8_t units = 2;  // Unknown/raw depth units.
    if (pixel_format == openni::PIXEL_FORMAT_DEPTH_1_MM) {
        units = 0;
    } else if (pixel_format == openni::PIXEL_FORMAT_DEPTH_100_UM) {
        units = 1;
    } else {
        std::cerr << "Unsupported OpenNI depth pixel format: "
                  << static_cast<int>(pixel_format) << "\n";
        return false;
    }

    const auto host_time = std::chrono::steady_clock::now().time_since_epoch();
    const auto host_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                             host_time).count();
    constexpr char magic[] = {'A', 'S', 'D', 'E', 'P', '0', '0', '1'};
    std::cout.write(magic, sizeof(magic));
    writeLittleEndian(static_cast<std::uint64_t>(host_ns), 8);
    writeLittleEndian(frame.getTimestamp(), 8);  // OpenNI device timestamp, us.
    writeLittleEndian(static_cast<std::uint32_t>(width), 4);
    writeLittleEndian(static_cast<std::uint32_t>(height), 4);
    writeLittleEndian(static_cast<std::uint32_t>(width * height * 2), 4);
    std::cout.put(static_cast<char>(units));
    std::cout.put(static_cast<char>(aligned ? 1 : 0));

    const auto* bytes = static_cast<const std::uint8_t*>(frame.getData());
    for (int row = 0; row < height; ++row) {
        std::cout.write(reinterpret_cast<const char*>(bytes + row * stride),
                        width * 2);
    }
    std::cout.flush();
    return static_cast<bool>(std::cout);
}

}  // namespace

int main(int argc, char** argv) {
    const bool stream_mode = argc == 2 && std::string(argv[1]) == "--stream";
    if (!stream_mode && argc < 3) {
        std::cerr << "Usage: openni_depth_capture <output.raw> <timeout_seconds>\n"
                     "       openni_depth_capture --stream\n";
        return 2;
    }

    const std::string output_path = stream_mode ? std::string() : argv[1];
    const int timeout_ms = stream_mode
        ? 1000
        : static_cast<int>(std::stod(argv[2]) * 1000.0);
    if (!stream_mode && timeout_ms <= 0) {
        std::cerr << "Timeout must be greater than zero.\n";
        return 2;
    }

    if (OPENNI2_REDIST_DEFAULT[0] != '\0') {
        if (setenv("OPENNI2_REDIST", OPENNI2_REDIST_DEFAULT, 1) != 0) {
            std::cerr << "Could not set OPENNI2_REDIST to the SDK used at build time.\n";
            return 1;
        }
        std::cerr << "Using OpenNI2 drivers from " << OPENNI2_REDIST_DEFAULT << "\n";
    }
    openni::Status status = openni::OpenNI::initialize();
    if (status != openni::STATUS_OK) {
        std::cerr << "OpenNI initialize failed: "
                  << openni::OpenNI::getExtendedError() << "\n";
        return 1;
    }

    int exit_code = 0;
    {
        openni::Device device;
        openni::VideoStream depth_stream;
        if (device.open(openni::ANY_DEVICE) != openni::STATUS_OK) {
            std::cerr << "Could not open an OpenNI device: "
                      << openni::OpenNI::getExtendedError() << "\n";
            exit_code = 1;
        } else if (!device.getSensorInfo(openni::SENSOR_DEPTH)) {
            std::cerr << "The OpenNI device does not expose a depth sensor.\n";
            exit_code = 1;
        } else {
            bool depth_to_color_enabled = false;
            if (device.isImageRegistrationModeSupported(
                    openni::IMAGE_REGISTRATION_DEPTH_TO_COLOR)) {
                status = device.setImageRegistrationMode(
                    openni::IMAGE_REGISTRATION_DEPTH_TO_COLOR);
                depth_to_color_enabled =
                    status == openni::STATUS_OK &&
                    device.getImageRegistrationMode() ==
                        openni::IMAGE_REGISTRATION_DEPTH_TO_COLOR;
            }
            if (!depth_to_color_enabled) {
                std::cerr << "Warning: this device/firmware does not expose "
                             "depth-to-color registration; returning native depth coordinates.\n";
            }

            if (depth_stream.create(device, openni::SENSOR_DEPTH) !=
                openni::STATUS_OK) {
                std::cerr << "Could not create depth stream: "
                          << openni::OpenNI::getExtendedError() << "\n";
                exit_code = 1;
            } else if (depth_stream.setMirroringEnabled(false) !=
                       openni::STATUS_OK) {
                std::cerr << "Could not disable depth stream mirroring: "
                          << openni::OpenNI::getExtendedError() << "\n";
                exit_code = 1;
            } else if (depth_stream.start() != openni::STATUS_OK) {
                std::cerr << "Could not start depth stream: "
                          << openni::OpenNI::getExtendedError() << "\n";
                exit_code = 1;
            } else {
                openni::VideoStream* streams[] = {&depth_stream};
                int ready_index = -1;
                bool keep_streaming = true;
                while (keep_streaming) {
                    status = openni::OpenNI::waitForAnyStream(
                        streams, 1, &ready_index, timeout_ms);
                    if (status != openni::STATUS_OK) {
                        if (stream_mode) {
                            continue;
                        }
                        std::cerr << "Timed out waiting for depth frame: "
                                  << openni::OpenNI::getExtendedError() << "\n";
                        exit_code = 1;
                        break;
                    }

                    openni::VideoFrameRef frame;
                    status = depth_stream.readFrame(&frame);
                    if (status != openni::STATUS_OK || !frame.isValid()) {
                        std::cerr << "Could not read depth frame: "
                                  << openni::OpenNI::getExtendedError() << "\n";
                        if (!stream_mode) {
                            exit_code = 1;
                            break;
                        }
                        continue;
                    }

                    if (stream_mode) {
                        if (!writeStreamFrame(frame, depth_to_color_enabled)) {
                            exit_code = 1;
                            break;
                        }
                        continue;
                    }

                    {
                        const int width = frame.getWidth();
                        const int height = frame.getHeight();
                        const int stride = frame.getStrideInBytes();
                        const int data_size = frame.getDataSize();
                        if (width <= 0 || height <= 0 ||
                            stride < width * static_cast<int>(sizeof(std::uint16_t))) {
                            std::cerr << "Invalid depth frame dimensions or stride.\n";
                            exit_code = 1;
                        } else if (data_size <
                                   static_cast<std::int64_t>(height - 1) * stride +
                                       static_cast<std::int64_t>(width) *
                                           static_cast<std::int64_t>(
                                               sizeof(std::uint16_t))) {
                            std::cerr << "OpenNI depth frame data is shorter than its dimensions and stride.\n";
                            exit_code = 1;
                        } else {
                            std::ofstream output(output_path.c_str(),
                                                 std::ios::binary | std::ios::trunc);
                            if (!output) {
                                std::cerr << "Could not create output file: "
                                          << output_path << "\n";
                                exit_code = 1;
                            } else {
                                const auto* data = static_cast<const std::uint8_t*>(
                                    frame.getData());
                                for (int row = 0; row < height; ++row) {
                                    output.write(
                                        reinterpret_cast<const char*>(
                                            data + row * stride),
                                        width * static_cast<int>(sizeof(std::uint16_t)));
                                }
                                if (!output) {
                                    std::cerr << "Error writing depth frame.\n";
                                    exit_code = 1;
                                } else {
                                    const openni::PixelFormat pixel_format =
                                        frame.getVideoMode().getPixelFormat();
                                    const char* units = "RAW";
                                    if (pixel_format == openni::PIXEL_FORMAT_DEPTH_1_MM) {
                                        units = "MM";
                                    } else if (pixel_format ==
                                               openni::PIXEL_FORMAT_DEPTH_100_UM) {
                                        units = "100UM";
                                    }
                                    std::cout << "FRAME " << width << " " << height
                                              << " " << units << " "
                                              << (depth_to_color_enabled ? 1 : 0)
                                              << "\n";
                                    keep_streaming = false;
                                }
                            }
                        }
                    }
                    if (!stream_mode) {
                        keep_streaming = false;
                    }
                }
            }
        }

        if (depth_stream.isValid()) {
            depth_stream.stop();
            depth_stream.destroy();
        }
        if (device.isValid()) {
            device.close();
        }
    }
    openni::OpenNI::shutdown();
    return exit_code;
}
