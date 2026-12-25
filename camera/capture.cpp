#include <TYApi.h>
#include <TYCoordinateMapper.h>
#include <TYImageProc.h>

#include <cmath>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using Clock = std::chrono::steady_clock;
long long elapsed_ms(Clock::time_point start) {
    return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - start).count();
}

void check(TY_STATUS status, const char* operation) {
    if (status != TY_STATUS_OK) {
        throw std::runtime_error(std::string(operation) + ": " + TYErrorString(status));
    }
}

// FM811-IX-E2 profile from PercipioViewer. These are device integer values.
constexpr int32_t ir_exposure = 500;
constexpr int32_t ir_digital_gain = 32;
constexpr int32_t ir_analog_gain = 0;

void configure_infrared(TY_DEV_HANDLE device) {
    const struct { TY_COMPONENT_ID id; const char* name; } cameras[] = {
        {TY_COMPONENT_IR_CAM_LEFT, "Left"}, {TY_COMPONENT_IR_CAM_RIGHT, "Right"}
    };
    const struct { TY_FEATURE_ID id; const char* name; int32_t value; } settings[] = {
        {TY_INT_EXPOSURE_TIME, "IntExposureTime", ir_exposure},
        {TY_INT_GAIN, "DigitalGain", ir_digital_gain},
        {TY_INT_ANALOG_GAIN, "AnalogGain", ir_analog_gain}
    };
    for (const auto& camera : cameras) {
        for (const auto& setting : settings) {
            const auto name = std::string(camera.name) + " " + setting.name;
            int32_t current = 0;
            check(TYGetInt(device, camera.id, setting.id, &current), ("read " + name).c_str());
            if (current != setting.value) {
                check(TYSetInt(device, camera.id, setting.id, setting.value), ("set " + name).c_str());
            }
        }
    }
    for (const auto& camera : cameras) {
        for (const auto& setting : settings) {
            const auto name = std::string(camera.name) + " " + setting.name;
            int32_t actual = 0;
            check(TYGetInt(device, camera.id, setting.id, &actual), ("verify " + name).c_str());
            if (actual != setting.value) {
                throw std::runtime_error(name + " readback mismatch: " + std::to_string(actual));
            }
            std::cout << name << " = " << actual << '\n';
        }
    }
}

struct CameraSession {
    std::vector<char> buffers[2];
    TY_INTERFACE_HANDLE interface_handle = nullptr;
    TY_DEV_HANDLE device = nullptr;
    bool capturing = false;
    long long discovery_ms = 0;
    long long open_ms = 0;

    CameraSession() { check(TYInitLib(), "TYInitLib"); }
    ~CameraSession() {
        if (capturing) TYStopCapture(device);
        if (device) TYCloseDevice(device);
        if (interface_handle) TYCloseInterface(interface_handle);
        TYDeinitLib();
    }

    void open(const std::string& serial) {
        const auto discovery_start = Clock::now();
        check(TYUpdateInterfaceList(), "enumerate interfaces");
        uint32_t count = 0;
        check(TYGetInterfaceNumber(&count), "interface count");
        if (!count) throw std::runtime_error("No camera interfaces");
        std::vector<TY_INTERFACE_INFO> interfaces(count);
        check(TYGetInterfaceList(interfaces.data(), count, &count), "interface list");
        for (uint32_t i = 0; i < count; ++i) {
            if (!TYIsNetworkInterface(interfaces[i].type)) continue;
            if (TYOpenInterface(interfaces[i].id, &interface_handle) != TY_STATUS_OK) continue;
            uint32_t devices = 0;
            if (TYUpdateDeviceList(interface_handle) == TY_STATUS_OK &&
                TYGetDeviceNumber(interface_handle, &devices) == TY_STATUS_OK && devices) {
                std::vector<TY_DEVICE_BASE_INFO> list(devices);
                check(TYGetDeviceList(interface_handle, list.data(), devices, &devices), "device list");
                for (uint32_t j = 0; j < devices; ++j) {
                    if (serial != list[j].id) continue;
                    discovery_ms = elapsed_ms(discovery_start);
                    const auto open_start = Clock::now();
                    check(TYOpenDevice(interface_handle, list[j].id, &device), "open camera");
                    open_ms = elapsed_ms(open_start);
                    std::cout << list[j].modelName << " serial " << serial << '\n';
                    return;
                }
            }
            TYCloseInterface(interface_handle);
            interface_handle = nullptr;
        }
        throw std::runtime_error("Camera serial was not discovered");
    }

    void start() {
        TY_COMPONENT_ID components = 0;
        constexpr auto wanted = TY_COMPONENT_RGB_CAM | TY_COMPONENT_DEPTH_CAM;
        check(TYGetComponentIDs(device, &components), "get components");
        if ((components & wanted) != wanted) throw std::runtime_error("RGB and depth are required");
        check(TYDisableComponents(device, components), "disable streams");
        uint32_t mode_count = 0;
        check(TYGetEnumEntryCount(device, TY_COMPONENT_DEPTH_CAM, TY_ENUM_IMAGE_MODE, &mode_count), "count depth modes");
        if (!mode_count) throw std::runtime_error("No depth modes");
        std::vector<TY_ENUM_ENTRY> modes(mode_count);
        check(TYGetEnumEntryInfo(device, TY_COMPONENT_DEPTH_CAM, TY_ENUM_IMAGE_MODE, modes.data(), mode_count, &mode_count), "list depth modes");
        TY_IMAGE_MODE mode = 0;
        for (uint32_t i = 0; i < mode_count; ++i) {
            if (TYPixelFormat(modes[i].value) == TY_PIXEL_FORMAT_DEPTH16) {
                mode = modes[i].value;
                break;
            }
        }
        if (!mode) throw std::runtime_error("No Depth16 mode");
        check(TYSetEnum(device, TY_COMPONENT_DEPTH_CAM, TY_ENUM_IMAGE_MODE, mode), "select Depth16 mode");
        check(TYEnableComponents(device, wanted), "enable RGB and depth");
        bool has_trigger = false;
        check(TYHasFeature(device, TY_COMPONENT_DEVICE, TY_STRUCT_TRIGGER_PARAM_EX, &has_trigger), "trigger capability");
        if (has_trigger) {
            TY_TRIGGER_PARAM_EX trigger{};
            trigger.mode = TY_TRIGGER_MODE_OFF;
            check(TYSetStruct(device, TY_COMPONENT_DEVICE, TY_STRUCT_TRIGGER_PARAM_EX, &trigger, sizeof(trigger)), "set free-running capture");
        }
        configure_infrared(device);
        if (const char* gain = std::getenv("FM811_RGB_GAIN")) {
            int32_t actual = 0;
            check(TYGetInt(device, TY_COMPONENT_RGB_CAM, TY_INT_ANALOG_GAIN, &actual), "read RGB gain");
            std::cout << "Initial RGB gain " << actual << '\n';
            const int requested = std::stoi(gain);
            check(TYSetInt(device, TY_COMPONENT_RGB_CAM, TY_INT_ANALOG_GAIN, requested), "set RGB gain");
            check(TYGetInt(device, TY_COMPONENT_RGB_CAM, TY_INT_ANALOG_GAIN, &actual), "verify RGB gain");
            if (actual != requested) throw std::runtime_error("RGB gain mismatch");
            std::cout << "Verified RGB gain " << actual << '\n';
        }
        uint32_t size = 0;
        check(TYGetFrameBufferSize(device, &size), "frame buffer size");
        for (auto& buffer : buffers) {
            buffer.resize(size);
            check(TYEnqueueBuffer(device, buffer.data(), size), "enqueue frame buffer");
        }
        check(TYStartCapture(device), "start capture");
        capturing = true;
    }
};

TY_CAMERA_CALIB_INFO calibration(TY_DEV_HANDLE device, const TY_IMAGE_DATA& image) {
    TY_CAMERA_CALIB_INFO info{};
    check(TYGetStruct(device, image.componentID, TY_STRUCT_CAM_CALIB_DATA, &info, sizeof(info)), "read camera calibration");
    check(TYGetStruct(device, image.componentID, TY_STRUCT_CAM_INTRINSIC, &info.intrinsic, sizeof(info.intrinsic)), "read current intrinsics");
    info.intrinsicWidth = image.width;
    info.intrinsicHeight = image.height;
    return info;
}

void save_buffer(const std::filesystem::path& path, const TY_IMAGE_DATA& image) {
    std::ofstream out(path, std::ios::binary);
    out.write(static_cast<const char*>(image.buffer), image.size);
    if (!out) throw std::runtime_error("Unable to save " + path.string());
}

void save_rgb_preview(const std::filesystem::path& path, const TY_IMAGE_DATA& image) {
    const TYImageInfo input{static_cast<uint32_t>(image.width), static_cast<uint32_t>(image.height),
                            image.pixelFormat, static_cast<uint32_t>(image.size), image.buffer};
    std::vector<char> decoded(static_cast<size_t>(image.width) * image.height * 3);
    TYDecodeResult result{};
    const auto status = TYDecodeImage(&input, TY_OUTPUT_FORMAT_RGB, decoded.data(),
                                     static_cast<uint32_t>(decoded.size()), &result);
    const char* pixels = decoded.data();
    if (status == TY_DECODE_NO_DECODE_NEEDED &&
        (image.pixelFormat == TYPixelFormatRGB8 || image.pixelFormat == TY_PIXEL_FORMAT_RGB) &&
        static_cast<size_t>(image.size) == decoded.size()) {
        pixels = static_cast<const char*>(image.buffer);
    } else if (status != TY_DECODE_SUCCESS || result.dataSize != decoded.size()) {
        throw std::runtime_error("RGB decode failed with code " + std::to_string(status));
    }
    std::ofstream out(path, std::ios::binary);
    out << "P6\n" << image.width << ' ' << image.height << "\n255\n";
    out.write(pixels, decoded.size());
    if (!out) throw std::runtime_error("Unable to save RGB preview");
}

void write_array(std::ostream& out, const float* values, int count) {
    out << '[';
    for (int i = 0; i < count; ++i) {
        if (i) out << ',';
        out << values[i];
    }
    out << ']';
}

void write_stream(std::ostream& out, const TY_IMAGE_DATA& image, const TY_CAMERA_CALIB_INFO& info) {
    out << "{\"width\":" << image.width << ",\"height\":" << image.height
        << ",\"pixel_format\":" << static_cast<uint32_t>(image.pixelFormat)
        << ",\"bytes\":" << image.size << ",\"image_index\":" << image.imageIndex
        << ",\"timestamp_us\":" << image.timestamp << ",\"intrinsics\":";
    write_array(out, info.intrinsic.data, 9);
    out << ",\"distortion\":";
    write_array(out, info.distortion.data, 12);
    out << ",\"sdk_extrinsic\":";
    write_array(out, info.extrinsic.data, 16);
    out << '}';
}

void save_capture(TY_DEV_HANDLE device, const std::filesystem::path& directory,
                  const TY_IMAGE_DATA& rgb, const TY_IMAGE_DATA& depth, bool full_archive) {
    if ((depth.pixelFormat != TY_PIXEL_FORMAT_DEPTH16 && depth.pixelFormat != TYPixelFormatCoord3D_C16) ||
        depth.size != static_cast<int64_t>(depth.width) * depth.height * sizeof(uint16_t)) {
        throw std::runtime_error("Unexpected depth buffer: format " + std::to_string(depth.pixelFormat) +
            ", dimensions " + std::to_string(depth.width) + "x" + std::to_string(depth.height) +
            ", bytes " + std::to_string(depth.size));
    }

    float scale = 1.0f;
    bool has_scale = false;
    check(TYHasFeature(device, TY_COMPONENT_DEPTH_CAM, TY_FLOAT_SCALE_UNIT, &has_scale), "depth scale capability");
    if (has_scale) check(TYGetFloat(device, TY_COMPONENT_DEPTH_CAM, TY_FLOAT_SCALE_UNIT, &scale), "read depth scale");
    const auto rgb_calib = calibration(device, rgb);
    const auto depth_calib = calibration(device, depth);
    const char* rgb_name = (rgb.pixelFormat == TY_PIXEL_FORMAT_JPEG ||
                            (rgb.size >= 2 && static_cast<const unsigned char*>(rgb.buffer)[0] == 0xff &&
                             static_cast<const unsigned char*>(rgb.buffer)[1] == 0xd8)) ? "rgb.jpg" : "rgb.bin";

    if (!std::filesystem::create_directory(directory)) {
        throw std::runtime_error("Output folder already exists. Choose a new folder.");
    }
    save_buffer(directory / rgb_name, rgb);
    save_rgb_preview(directory / "rgb.ppm", rgb);
    save_buffer(directory / "depth16.raw", depth);

    size_t point_count = 0;
    if (full_archive) {
        const auto* samples = static_cast<const uint16_t*>(depth.buffer);
        std::vector<TY_VECT_3F> points(static_cast<size_t>(depth.width) * depth.height);
        check(TYMapDepthImageToPoint3d(&depth_calib, depth.width, depth.height, samples, points.data(), scale), "build point cloud");
        const auto valid = [&points, samples](size_t i) {
            return samples[i] != 0 && std::isfinite(points[i].x) && std::isfinite(points[i].y) &&
                std::isfinite(points[i].z) && points[i].z > 0;
        };
        for (size_t i = 0; i < points.size(); ++i) if (valid(i)) ++point_count;

        // Register RGB into the native depth pixel grid using the SDK's camera
        // intrinsics and depth-to-color extrinsics. This keeps each XYZ point and
        // its color at the same organized pixel index for downstream segmentation.
        TY_IMAGE_DATA decoded_rgb{};
        decoded_rgb.width = rgb.width;
        decoded_rgb.height = rgb.height;
        decoded_rgb.pixelFormat = TYPixelFormatRGB8;
        std::vector<uint8_t> rgb_pixels(static_cast<size_t>(rgb.width) * rgb.height * 3);
        TYImageInfo rgb_input{static_cast<uint32_t>(rgb.width), static_cast<uint32_t>(rgb.height),
                              rgb.pixelFormat, static_cast<uint32_t>(rgb.size), rgb.buffer};
        TYDecodeResult rgb_result{};
        const auto decode_status = TYDecodeImage(&rgb_input, TY_OUTPUT_FORMAT_RGB, rgb_pixels.data(),
                                                  static_cast<uint32_t>(rgb_pixels.size()), &rgb_result);
        if (decode_status == TY_DECODE_NO_DECODE_NEEDED && rgb.size == static_cast<int64_t>(rgb_pixels.size())) {
            std::memcpy(rgb_pixels.data(), rgb.buffer, rgb_pixels.size());
        } else if (decode_status != TY_DECODE_SUCCESS || rgb_result.dataSize != rgb_pixels.size()) {
            throw std::runtime_error("RGB decode for registration failed");
        }
        std::vector<uint8_t> rgb_on_depth(points.size() * 3);
        check(TYMapRGBImageToDepthCoordinate(&depth_calib, depth.width, depth.height, samples,
                                             &rgb_calib, rgb.width, rgb.height, rgb_pixels.data(),
                                             rgb_on_depth.data(), scale), "register RGB to depth");
        std::ofstream registered_rgb(directory / "rgb_on_depth.ppm", std::ios::binary);
        registered_rgb << "P6\n" << depth.width << ' ' << depth.height << "\n255\n";
        registered_rgb.write(reinterpret_cast<const char*>(rgb_on_depth.data()),
                             static_cast<std::streamsize>(rgb_on_depth.size()));
        if (!registered_rgb) throw std::runtime_error("Unable to save registered RGB image");

        std::ofstream cloud(directory / "depth_points_mm.ply");
        cloud << "ply\nformat ascii 1.0\ncomment depth_camera_coordinates_mm\nelement vertex " << point_count
              << "\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
        for (size_t i = 0; i < points.size(); ++i) {
            if (valid(i)) cloud << points[i].x << ' ' << points[i].y << ' ' << points[i].z << '\n';
        }
        if (!cloud) throw std::runtime_error("Unable to save point cloud");

        std::ofstream colored_cloud(directory / "rgbd_points_mm.ply");
        colored_cloud << "ply\nformat ascii 1.0\ncomment camera_coordinates_mm_rgb_registered_by_camport4\nelement vertex "
                      << point_count << "\nproperty float x\nproperty float y\nproperty float z\n"
                         "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
        for (size_t i = 0; i < points.size(); ++i) {
            if (!valid(i)) continue;
            colored_cloud << points[i].x << ' ' << points[i].y << ' ' << points[i].z << ' '
                          << static_cast<unsigned>(rgb_on_depth[3 * i]) << ' '
                          << static_cast<unsigned>(rgb_on_depth[3 * i + 1]) << ' '
                          << static_cast<unsigned>(rgb_on_depth[3 * i + 2]) << '\n';
        }
        if (!colored_cloud) throw std::runtime_error("Unable to save registered RGB-D point cloud");
    }

    std::ofstream metadata(directory / "capture.json");
    metadata.precision(9);
    metadata << "{\n\"rgb_file\":\"" << rgb_name << "\",\n\"depth_scale_mm\":" << scale
             << ",\n\"valid_points\":" << (full_archive ? std::to_string(point_count) : "null")
             << ",\n\"verified_infrared_settings_both_sides\":{\"IntExposureTime\":" << ir_exposure
             << ",\"DigitalGain\":" << ir_digital_gain << ",\"AnalogGain\":" << ir_analog_gain << "}"
             << ",\n\"rgb\":";
    write_stream(metadata, rgb, rgb_calib);
    metadata << ",\n\"depth\":";
    write_stream(metadata, depth, depth_calib);
    metadata << "\n}\n";
    if (!metadata) throw std::runtime_error("Unable to save capture metadata");
    std::cout << "RGB " << rgb.width << 'x' << rgb.height << ", depth " << depth.width << 'x'
              << depth.height << ", scale " << scale << " mm";
    if (full_archive) std::cout << ", valid points " << point_count << '/' << depth.width * depth.height;
    std::cout << '\n';
}

void capture_one(CameraSession& camera, const std::string& folder, int discard,
                 long long configure_ms, bool first, bool full_archive) {
    const auto fetch_start = Clock::now();
    int received = 0;
    for (int attempt = 0; attempt < 20; ++attempt) {
        TY_FRAME_DATA frame{};
        const auto status = TYFetchFrame(camera.device, &frame, 1000);
        if (status == TY_STATUS_TIMEOUT) continue;
        check(status, "fetch frame");
        const TY_IMAGE_DATA* rgb = nullptr;
        const TY_IMAGE_DATA* depth = nullptr;
        for (int i = 0; i < frame.validCount; ++i) {
            const auto& image = frame.image[i];
            if (image.status != TY_STATUS_OK || !image.buffer || image.size <= 0) continue;
            if (image.componentID == TY_COMPONENT_RGB_CAM) rgb = &image;
            if (image.componentID == TY_COMPONENT_DEPTH_CAM) depth = &image;
        }
        if (received++ >= discard && rgb && depth) {
            const auto host_received_us = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
            const auto fetch_ms = elapsed_ms(fetch_start);
            const auto save_start = Clock::now();
            save_capture(camera.device, folder, *rgb, *depth, full_archive);
            check(TYEnqueueBuffer(camera.device, frame.userBuffer, frame.bufferSize), "recycle frame buffer");
            std::ofstream timing(std::filesystem::path(folder) / "native_timing.json");
            timing << "{\"discovery_ms\":" << (first ? camera.discovery_ms : 0)
                   << ",\"open_ms\":" << (first ? camera.open_ms : 0)
                   << ",\"configure_ms\":" << (first ? configure_ms : 0)
                   << ",\"fetch_ms\":" << fetch_ms
                   << ",\"host_received_unix_us\":" << host_received_us
                   << ",\"save_ms\":" << elapsed_ms(save_start) << "}\n";
            timing.close();
            if (!timing) throw std::runtime_error("Unable to save native timing");
            return;
        }
        check(TYEnqueueBuffer(camera.device, frame.userBuffer, frame.bufferSize), "recycle frame buffer");
    }
    throw std::runtime_error("No frame containing both valid RGB and depth");
}

int main(int argc, char* argv[]) {
    if (argc != 3 && (argc != 4 || std::string(argv[3]) != "--lightweight")) {
        std::cerr << "Usage: fm811_capture <serial> <new-output-folder | --session> [--lightweight]\n";
        return 2;
    }
    try {
        const bool full_archive = argc == 3;
        CameraSession camera;
        camera.open(argv[1]);
        const auto configure_start = Clock::now();
        camera.start();
        const auto configure_ms = elapsed_ms(configure_start);
        if (std::string(argv[2]) != "--session") {
            capture_one(camera, argv[2], 4, configure_ms, true, full_archive);
            return 0;
        }
        std::string folder;
        bool first = true;
        while (std::getline(std::cin, folder) && !folder.empty()) {
            // Drop the two queued buffers that may predate the request.
            capture_one(camera, folder, first ? 4 : 2, configure_ms, first, full_archive);
            first = false;
            std::cout << "FRAME_READY" << std::endl;
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
