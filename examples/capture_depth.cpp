// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/depth.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>

namespace {

void write_pgm(const std::string& path, const std::uint8_t* data, int w, int h) {
  std::ofstream out(path, std::ios::binary);
  out << "P5\n" << w << " " << h << "\n255\n";
  out.write(reinterpret_cast<const char*>(data), static_cast<std::streamsize>(w) * h);
}

void write_depth_pgm(const std::string& path, const std::vector<float>& depth_m,
                     int w, int h, float max_m = 5.0f) {
  std::vector<std::uint8_t> vis(static_cast<std::size_t>(w) * h, 0);
  for (std::size_t i = 0; i < vis.size(); ++i) {
    const float z = depth_m[i];
    if (z > 0.0f && std::isfinite(z)) {
      const float norm = std::max(0.0f, std::min(1.0f, 1.0f - (z / max_m)));
      vis[i] = static_cast<std::uint8_t>(std::lround(norm * 255.0f));
    }
  }
  write_pgm(path, vis.data(), w, h);
}

void write_ply(const std::string& path, const wwc::pointcloud& pc) {
  std::ofstream out(path);
  out << "ply\nformat ascii 1.0\n"
      << "element vertex " << pc.points.size() << "\n"
      << "property float x\nproperty float y\nproperty float z\n"
      << "end_header\n";
  for (const auto& p : pc.points) {
    out << p.x << " " << p.y << " " << p.z << "\n";
  }
}

}  // namespace

int main(int argc, char** argv) {
  std::string profile_path;
  std::string out_prefix = "./windwiz_depth";
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--profile" && i + 1 < argc) {
      profile_path = argv[++i];
    } else if (arg == "--out-prefix" && i + 1 < argc) {
      out_prefix = argv[++i];
    } else {
      std::cerr << "Usage: capture_depth [--profile <profile.json>] "
                   "[--out-prefix ./windwiz_depth]\n";
      return 2;
    }
  }
  try {
    wwc::context ctx;
    auto dev = ctx.open_default();
    if (!profile_path.empty()) dev.load_profile(profile_path);
    if (!dev.has_calibration()) {
      std::cerr << "Error: calibration could not be read from the camera ROM; pass --profile\n";
      return 2;
    }
    std::cout << "calibration source: " << dev.calibration().source
              << " serial=" << dev.calibration().device_serial << "\n";

    wwc::depth_processor proc(dev.calibration());
    auto stereo = dev.stereo();
    stereo.configure(wwc::stream_config{});

    std::atomic<bool> done{false};
    stereo.start([&](const wwc::video_frame& f) {
      if (done.exchange(true)) return;
      const auto t0 = std::chrono::steady_clock::now();
      auto df = proc.process(f);
      auto pc = proc.compute_pointcloud(df);
      const auto t1 = std::chrono::steady_clock::now();
      const double ms =
          std::chrono::duration<double, std::milli>(t1 - t0).count();

      write_pgm(out_prefix + "_rect.pgm", df.rectified_stacked.data(),
                df.width, df.height * 2);
      write_depth_pgm(out_prefix + "_depth.pgm", df.depth_m, df.width, df.height);
      write_ply(out_prefix + "_cloud.ply", pc);

      std::cout << "Captured seq=" << df.sequence
                << " points=" << pc.points.size()
                << " latency_ms=" << ms << std::endl;
    });

    for (int i = 0; i < 100 && !done.load(); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    stereo.stop();
    return done.load() ? 0 : 1;
  } catch (const wwc::exception& e) {
    std::cerr << "wwc error (" << wwc::to_string(e.code()) << "): " << e.what()
              << std::endl;
    return 1;
  }
}
