// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include <atomic>
#include <chrono>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>

int main(int argc, char** argv) {
  std::string out_path = "/tmp/windwiz_rgb.ppm";
  int width = 960;
  int height = 540;
  int frames = 5;
  wwc::pixel_format format = wwc::pixel_format::rgb24;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--out" && i + 1 < argc) out_path = argv[++i];
    else if (arg == "--width" && i + 1 < argc) width = std::stoi(argv[++i]);
    else if (arg == "--height" && i + 1 < argc) height = std::stoi(argv[++i]);
    else if (arg == "--frames" && i + 1 < argc) frames = std::stoi(argv[++i]);
    else if (arg == "--format" && i + 1 < argc) {
      const std::string fmt = argv[++i];
      if (fmt == "rgb24") format = wwc::pixel_format::rgb24;
      else if (fmt == "bgr24") format = wwc::pixel_format::bgr24;
      else if (fmt == "bayer8") format = wwc::pixel_format::bayer8;
      else {
        std::cerr << "Unknown --format " << fmt << " (rgb24|bgr24|bayer8)\n";
        return 2;
      }
    } else {
      std::cerr << "Usage: capture_rgb [--out /tmp/windwiz_rgb.ppm] [--width 960] [--height 540] [--frames 5] [--format rgb24|bgr24|bayer8]\n";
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

    wwc::rgb_config cfg;
    cfg.width = width;
    cfg.height = height;
    cfg.format = format;

    auto rgb = dev.rgb();
    rgb.configure(cfg);

    std::atomic<int> count{0};
    rgb.start([&](const wwc::video_frame& f) {
      const int n = ++count;
      if (n == frames) {
        std::ofstream out(out_path, std::ios::binary);
        if (format == wwc::pixel_format::bayer8) {
          out << "P5\n" << f.width << " " << f.height << "\n255\n";
        } else {
          out << "P6\n" << f.width << " " << f.height << "\n255\n";
        }
        out.write(reinterpret_cast<const char*>(f.data),
                  static_cast<std::streamsize>(f.bytes));
        std::cout << "Saved " << out_path << " (" << f.width << "x" << f.height
                  << (format == wwc::pixel_format::bayer8 ? " bayer8" : " rgb")
                  << ", seq=" << f.sequence << ")" << std::endl;
      }
    });

    for (int i = 0; i < 200 && count.load() < frames; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    rgb.stop();
    std::cout << "Captured " << count.load() << " RGB frames" << std::endl;
    return count.load() >= frames ? 0 : 1;
  } catch (const wwc::exception& e) {
    std::cerr << "wwc error (" << wwc::to_string(e.code()) << "): " << e.what() << std::endl;
    return 1;
  }
}
