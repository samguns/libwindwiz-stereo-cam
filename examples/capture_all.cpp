// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include <atomic>
#include <chrono>
#include <iostream>
#include <thread>
#include <optional>

int main() {
  try {
    wwc::context ctx;
    auto dev = ctx.open_default();
    const auto info = dev.info();
    std::cout << "rgb=" << info.rgb_node << " stereo=" << info.stereo_node
              << " imu=" << info.imu_node << std::endl;

    auto stereo = dev.stereo();
    stereo.configure(wwc::stream_config{});
    std::optional<wwc::rgb_sensor> rgb;
    if (!info.rgb_node.empty()) {
      rgb.emplace(dev.rgb());
      wwc::rgb_config rgb_cfg;
      rgb_cfg.width = 960;
      rgb_cfg.height = 540;
      rgb->configure(rgb_cfg);
    }
    auto imu = dev.imu();
    imu.configure(wwc::imu_config{});

    std::atomic<int> n_stereo{0};
    std::atomic<int> n_rgb{0};
    std::atomic<int> n_imu{0};

    stereo.start([&](const wwc::video_frame&) { ++n_stereo; });
    if (rgb) rgb->start([&](const wwc::video_frame&) { ++n_rgb; });
    imu.start([&](const wwc::imu_sample&) { ++n_imu; });

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < deadline &&
           (n_stereo.load() < 5 || (rgb && n_rgb.load() < 5) || n_imu.load() < 50)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    const int stereo_before = n_stereo.load();
    const int imu_before = n_imu.load();
    if (rgb) rgb->stop();
    std::this_thread::sleep_for(std::chrono::milliseconds(800));
    const int stereo_after = n_stereo.load();
    const int imu_after = n_imu.load();
    stereo.stop();
    imu.stop();

    std::cout << "stereo=" << stereo_after << " rgb=" << n_rgb.load()
              << " imu=" << imu_after << std::endl;
    std::cout << (rgb ? "after_rgb_stop" : "stereo_imu_only") << " stereo_delta=" << (stereo_after - stereo_before)
              << " imu_delta=" << (imu_after - imu_before) << std::endl;

    const bool ok = stereo_after >= 5 && (!rgb || n_rgb.load() >= 5) && imu_after >= 50 &&
                    stereo_after > stereo_before && imu_after > imu_before;
    std::cout << (ok ? "CONCURRENT_OK" : "CONCURRENT_FAIL") << std::endl;
    return ok ? 0 : 1;
  } catch (const wwc::exception& e) {
    std::cerr << "wwc error (" << wwc::to_string(e.code()) << "): " << e.what() << std::endl;
    return 1;
  }
}
