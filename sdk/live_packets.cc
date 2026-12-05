#include "packets.h"
#include <camera/camera.h>
#include <camera/device_discovery.h>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <memory>

static volatile std::sig_atomic_t stopped = 0;

static void stop(int) { stopped = 1; }

int main(int argc, char** argv) {
    if (argc != 2) return 1;
    char* end = nullptr;
    const long duration = std::strtol(argv[1], &end, 10);
    if (*end || duration < 1 || duration > 120) {
        std::fprintf(stderr, "Duration must be 1 to 120 seconds\n");
        return 1;
    }
    // stdout carries framed binary. SDK log messages go to stderr.
    const int output = dup(STDOUT_FILENO);
    if (output < 0 || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) return 1;
    const int flags = fcntl(output, F_GETFL);
    if (flags < 0 || fcntl(output, F_SETFL, flags | O_NONBLOCK) < 0) return 1;
    std::signal(SIGPIPE, SIG_IGN);
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    ins_camera::SetLogLevel(ins_camera::LogLevel::ERR);
    ins_camera::DeviceDiscovery discovery;
    auto devices = discovery.GetAvailableDevices();
    if (devices.size() != 1) {
        std::fprintf(stderr, "Expected one accessible camera; found %zu\n", devices.size());
        return 2;
    }
    ins_camera::Camera camera(devices.front().info);
    if (!camera.Open()) return 3;
    discovery.FreeDeviceDescriptors(devices);
    auto packets = std::make_shared<Packets>(output);
    std::shared_ptr<ins_camera::StreamDelegate> delegate = packets;
    camera.SetStreamDelegate(delegate);
    ins_camera::LiveStreamParam params;
    params.video_resolution = ins_camera::VideoResolution::RES_1920_960P30;
    params.lrv_video_resulution = params.video_resolution;
    params.video_bitrate = 512 * 1024;
    params.using_lrv = false;
    params.enable_audio = false;
    if (camera.GetVideoEncodeType() != ins_camera::VideoEncodeType::H264) {
        std::fprintf(stderr, "Live bench requires H.264 preview\n");
        camera.Close();
        return 4;
    }
    if (!camera.StartLiveStreaming(params)) {
        camera.Close();
        return 5;
    }
    for (int tick = 0; tick < 10 * duration && !stopped && !packets->failure(); ++tick)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    camera.StopLiveStreaming();
    camera.Close();
    packets->finish();
    if (const char* error = packets->failure()) {
        std::fprintf(stderr, "%s\n", error);
        return 6;
    }
    return 0;
}
