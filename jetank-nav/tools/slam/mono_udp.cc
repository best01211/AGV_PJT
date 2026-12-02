// ORB-SLAM3 front end for jetank-nav. Build it inside ORB_SLAM3/Examples/Monocular.
//
//   mono_udp map <vocabulary> <settings> <video.avi> <frames.csv> <trajectory_out.txt>
//       Builds the map offline from a recording. Timestamps come from frames.csv, so
//       the trajectory lines up with the scan log. Saves the trajectory in TUM format;
//       set System.SaveAtlasToFile in the settings to keep the map.
//
//   mono_udp localize <vocabulary> <settings> <gstreamer pipeline> <port>
//       Tracks live against a saved map (System.LoadAtlasFromFile) without changing
//       it, and sends poses to the relay (run.py relay) on 127.0.0.1:<port>.
//
// NOT COMPILED OR RUN YET: written against the ORB-SLAM3 v1.0 API without ORB-SLAM3
// available. Expect to fix small build errors on the first build.

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/core/core.hpp>
#include <opencv2/videoio.hpp>

#include "System.h"

namespace {

volatile std::sig_atomic_t g_stop = 0;

void HandleSignal(int) { g_stop = 1; }

// CLOCK_MONOTONIC on Linux, the same clock as Python's time.monotonic().
double MonotonicSeconds() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

std::vector<double> LoadFrameTimes(const std::string& path) {
    std::vector<double> times;
    std::ifstream file(path);
    std::string line;
    while (std::getline(file, line)) {
        const std::size_t comma = line.find(',');
        if (comma != std::string::npos) times.push_back(std::stod(line.substr(comma + 1)));
    }
    return times;
}

int RunMap(char** argv) {
    const std::vector<double> times = LoadFrameTimes(argv[5]);
    cv::VideoCapture video(argv[4]);
    if (!video.isOpened() || times.empty()) {
        std::cerr << "cannot read the video or the frame times" << std::endl;
        return 1;
    }
    ORB_SLAM3::System slam(argv[2], argv[3], ORB_SLAM3::System::MONOCULAR, false);
    cv::Mat frame;
    for (std::size_t i = 0; i < times.size() && !g_stop && video.read(frame); ++i) {
        slam.TrackMonocular(frame, times[i]);
    }
    slam.Shutdown();
    // All frames, not only keyframes, so sonar readings have poses nearby.
    slam.SaveTrajectoryTUM(argv[6]);
    return 0;
}

int RunLocalize(char** argv) {
    const int port = std::atoi(argv[5]);
    const int sock = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in target{};
    target.sin_family = AF_INET;
    target.sin_port = htons(static_cast<uint16_t>(port));
    target.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

    cv::VideoCapture camera(argv[4], cv::CAP_GSTREAMER);
    if (sock < 0 || !camera.isOpened()) {
        std::cerr << "cannot open the socket or the camera" << std::endl;
        return 1;
    }
    ORB_SLAM3::System slam(argv[2], argv[3], ORB_SLAM3::System::MONOCULAR, false);
    slam.ActivateLocalizationMode();

    cv::Mat frame;
    char buffer[256];
    while (!g_stop && camera.read(frame)) {
        const double t = MonotonicSeconds();
        const Sophus::SE3f camera_from_world = slam.TrackMonocular(frame, t);
        const int state = slam.GetTrackingState();
        int size;
        if (state == 2) {  // Tracking::OK
            const Sophus::SE3f world_from_camera = camera_from_world.inverse();
            const Eigen::Vector3f p = world_from_camera.translation();
            const Eigen::Vector3f f = world_from_camera.rotationMatrix().col(2);
            size = std::snprintf(buffer, sizeof(buffer),
                                 "{\"t\":%.6f,\"p\":[%.5f,%.5f,%.5f],\"f\":[%.5f,%.5f,%.5f]}",
                                 t, p.x(), p.y(), p.z(), f.x(), f.y(), f.z());
        } else {
            size = std::snprintf(buffer, sizeof(buffer), "{\"t\":%.6f,\"ok\":false}", t);
        }
        sendto(sock, buffer, static_cast<std::size_t>(size), 0,
               reinterpret_cast<const sockaddr*>(&target), sizeof(target));
    }
    slam.Shutdown();
    close(sock);
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, HandleSignal);
    std::signal(SIGTERM, HandleSignal);
    const std::string mode = argc > 1 ? argv[1] : "";
    if (mode == "map" && argc == 7) return RunMap(argv);
    if (mode == "localize" && argc == 6) return RunLocalize(argv);
    std::cerr << "usage:\n"
              << "  mono_udp map <vocabulary> <settings> <video> <frames.csv> <trajectory_out>\n"
              << "  mono_udp localize <vocabulary> <settings> <gstreamer pipeline> <port>\n";
    return 2;
}
