// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

int main(int argc, char** argv) {
  int target_samples = 200;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--samples" && i + 1 < argc) target_samples = std::stoi(argv[++i]);
    else {
      std::cerr << "Usage: capture_imu [--samples 200]\n";
      return 2;
    }
  }

  try {
    wwc::context ctx;
    auto dev = ctx.open_default();
    const auto info = dev.info();
    std::cout << "Device serial=" << (info.product_serial.empty() ? info.serial : info.product_serial)
              << " rgb=" << info.rgb_node
              << " stereo=" << info.stereo_node
              << " imu=" << info.imu_node << std::endl;

    auto imu = dev.imu();
    imu.configure(wwc::imu_config{});

    std::atomic<int> count{0};
    std::mutex mu;
    double sum_anorm = 0.0;
    double sum_gnorm = 0.0;
    std::uint64_t first_hw_ns = 0;
    std::uint64_t last_hw_ns = 0;
    bool monotonic = true;

    imu.start([&](const wwc::imu_sample& s) {
      std::lock_guard<std::mutex> lk(mu);
      if (count.load() >= target_samples) return;
      if (first_hw_ns == 0) first_hw_ns = s.hw_timestamp_ns;
      if (last_hw_ns != 0 && s.hw_timestamp_ns <= last_hw_ns) monotonic = false;
      last_hw_ns = s.hw_timestamp_ns;

      const double an = std::sqrt(s.accel_mps2[0] * s.accel_mps2[0] +
                                  s.accel_mps2[1] * s.accel_mps2[1] +
                                  s.accel_mps2[2] * s.accel_mps2[2]);
      const double gn = std::sqrt(s.gyro_rads[0] * s.gyro_rads[0] +
                                  s.gyro_rads[1] * s.gyro_rads[1] +
                                  s.gyro_rads[2] * s.gyro_rads[2]);
      sum_anorm += an;
      sum_gnorm += gn;
      ++count;
    });

    for (int i = 0; i < 100 && count.load() < target_samples; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    imu.stop();

    const int n = count.load();
    if (n == 0) {
      std::cerr << "No IMU samples received" << std::endl;
      return 1;
    }
    const double dt_s = (last_hw_ns > first_hw_ns)
                            ? static_cast<double>(last_hw_ns - first_hw_ns) * 1e-9
                            : 0.0;
    const double hz = (dt_s > 0.0 && n > 1) ? static_cast<double>(n - 1) / dt_s : 0.0;
    std::cout << "Captured " << n << " IMU samples"
              << " rate_hz=" << hz
              << " mean_|a|=" << (sum_anorm / n) << " m/s^2"
              << " mean_|g|=" << (sum_gnorm / n) << " rad/s"
              << " monotonic=" << (monotonic ? "yes" : "no") << std::endl;
    return monotonic ? 0 : 1;
  } catch (const wwc::exception& e) {
    std::cerr << "wwc error (" << wwc::to_string(e.code()) << "): " << e.what() << std::endl;
    return 1;
  }
}
