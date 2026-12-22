// VLA-DataCenter X3 SDK 采集子进程。只在父进程提供的私有 socket 上发送视频。
// stdin 必须是父进程建立的 Unix socket。直接在终端启动不会连接相机。
#include <camera/camera.h>
#include <camera/device_discovery.h>
#include <camera/photography_settings.h>
#include <stream/stream_delegate.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <mutex>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace sdk = ins_camera;
using namespace std::chrono;

namespace {
constexpr int channel = STDIN_FILENO;

bool transmit(const uint8_t *p, size_t remaining) {
    while (remaining) {
        const auto n = send(channel, p, remaining, MSG_NOSIGNAL);
        if (n <= 0) {
            shutdown(channel, SHUT_RDWR);
            return false;
        }
        p += n;
        remaining -= n;
    }
    return true;
}

class Capture final : public sdk::StreamDelegate {
    std::mutex mutex;
    const uint8_t codec;

public:
    explicit Capture(sdk::VideoEncodeType type)
        : codec(type == sdk::VideoEncodeType::H265 ? 2 : 1) {}

    void OnVideoData(const uint8_t *data, size_t count, int64_t camera_ms,
                     uint8_t, int stream) override {
        if (stream != 0 || !count || count > 8 * 1024 * 1024) return;
        const int64_t host_ns =
            duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
        // 与 x3.py 的 =IBqq 对齐，同一主机字节序，无结构体填充。
        const uint32_t size = static_cast<uint32_t>(count);
        uint8_t header[21];
        std::memcpy(header, &size, 4);
        header[4] = codec;
        std::memcpy(header + 5, &camera_ms, 8);
        std::memcpy(header + 13, &host_ns, 8);
        std::lock_guard<std::mutex> lock(mutex);
        if (transmit(header, sizeof(header))) transmit(data, count);
    }

    void OnAudioData(const uint8_t *, size_t, int64_t) override {}
    void OnGyroData(const std::vector<sdk::GyroData> &) override {}
    void OnExposureData(const sdk::ExposureData &) override {}
};
}  // namespace

int main() try {
    sockaddr_storage peer{};
    socklen_t len = sizeof(peer);
    if (getpeername(channel, reinterpret_cast<sockaddr *>(&peer), &len) != 0 ||
        peer.ss_family != AF_UNIX) return 2;

    sdk::SetLogLevel(sdk::LogLevel::ERR);
    sdk::DeviceDiscovery discovery;
    auto devices = discovery.GetAvailableDevices();
    auto matches = [](const auto &d) {
        return d.camera_type == sdk::CameraType::Insta360X3;
    };
    if (std::count_if(devices.begin(), devices.end(), matches) != 1) {
        discovery.FreeDeviceDescriptors(devices);
        return 3;
    }
    sdk::Camera camera(std::find_if(devices.begin(), devices.end(), matches)->info);
    const bool opened = camera.Open();
    discovery.FreeDeviceDescriptors(devices);
    if (!opened) return 4;

    std::shared_ptr<sdk::StreamDelegate> capture =
        std::make_shared<Capture>(camera.GetVideoEncodeType());
    camera.SetStreamDelegate(capture);
    sdk::LiveStreamParam options{};
    options.video_resolution = sdk::VideoResolution::RES_1440_720P30;
    options.lrv_video_resulution = options.video_resolution;
    options.video_bitrate = 4 * 1024 * 1024;
    options.enable_gyro = options.enable_audio = options.using_lrv = false;
    if (!camera.StartLiveStreaming(options)) {
        camera.Close();
        return 5;
    }
    // 父进程正常关闭或意外退出都会让套接字可读，SDK 只在此进程内使用。
    pollfd parent{channel, POLLIN, 0};
    poll(&parent, 1, -1);
    camera.StopLiveStreaming();
    camera.Close();
    return 0;
} catch (...) {
    return 6;
}
