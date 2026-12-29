// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace {

struct options {
  std::string profile;
  std::string out = "/tmp/stereo.raw";
  int frames = 30;
  bool pgm = false;
};

void usage(const char* argv0) {
  std::cerr << "Usage: " << argv0
            << " [--profile PATH] [--out PATH] [--frames N] [--pgm]\n";
}

options parse(int argc, char** argv) {
  options o;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto need = [&](const char* name) -> std::string {
      if (i + 1 >= argc) throw wwc::exception(wwc::error::invalid_argument, std::string("missing ") + name);
      return argv[++i];
    };
    if (a == "--profile") o.profile = need("profile");
    else if (a == "--out") o.out = need("out");
    else if (a == "--frames") o.frames = std::atoi(need("frames").c_str());
    else if (a == "--pgm") o.pgm = true;
    else if (a == "-h" || a == "--help") {
      usage(argv[0]);
      std::exit(0);
    } else {
      throw wwc::exception(wwc::error::invalid_argument, "unknown arg: " + a);
    }
  }
  if (o.frames <= 0) throw wwc::exception(wwc::error::invalid_argument, "frames must be > 0");
  return o;
}

void write_raw(const std::string& path, const wwc::video_frame& f) {
  std::ofstream out(path, std::ios::binary);
  out.write(reinterpret_cast<const char*>(f.data), static_cast<std::streamsize>(f.bytes));
}

void write_pgm(const std::string& path, const wwc::video_frame& f) {
  std::ofstream out(path, std::ios::binary);
  out << "P5\n" << f.width << " " << f.height << "\n255\n";
  out.write(reinterpret_cast<const char*>(f.data), static_cast<std::streamsize>(f.bytes));
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const options opt = parse(argc, argv);
    wwc::context ctx;
    auto devices = ctx.query_devices();
    std::cout << "found " << devices.size() << " stereo device(s)\n";
    for (const auto& d : devices) {
      std::cout << "  " << d.usb_vendor << ":" << d.usb_product << " serial=" << (d.product_serial.empty() ? d.serial : d.product_serial)
                << " usb_serial=" << d.serial
                << " speed=" << d.usb_speed_mbps << "Mbps node=" << d.stereo_node << "\n";
    }

    wwc::device dev = ctx.open_default();
    auto info = dev.info();
    std::cout << "opened " << info.stereo_node << " serial=" << (info.product_serial.empty() ? info.serial : info.product_serial) << "\n";

    if (!opt.profile.empty()) {
      dev.load_profile(opt.profile);
      const auto& cal = dev.calibration();
      std::cout << "profile ok serial=" << cal.device_serial << " " << cal.width << "x" << cal.height
                << "\n";
    }

    auto sensor = dev.stereo();
    wwc::stream_config cfg;
    sensor.configure(cfg);

    std::atomic<int> got{0};
    wwc::video_frame last{};
    std::vector<std::uint8_t> last_bytes;

    sensor.start([&](const wwc::video_frame& f) {
      if (got.load() >= opt.frames) return;
      last = f;
      last_bytes.assign(f.data, f.data + f.bytes);
      last.data = last_bytes.data();
      int n = ++got;
      if (n == 1 || n == opt.frames) {
        std::cout << "frame seq=" << f.sequence << " " << f.width << "x" << f.height
                  << " bytes=" << f.bytes << "\n";
      }
    });

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (got.load() < opt.frames && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    sensor.stop();

    if (got.load() == 0) {
      std::cerr << "no frames received\n";
      return 2;
    }

    last.data = last_bytes.data();
    last.bytes = last_bytes.size();
    if (last.width != 640 || last.height != 800 || last.bytes != 512000) {
      std::cerr << "unexpected frame contract: " << last.width << "x" << last.height << " bytes="
                << last.bytes << " (expected 640x800 / 512000)\n";
      return 3;
    }

    if (opt.pgm) write_pgm(opt.out, last);
    else write_raw(opt.out, last);
    std::cout << "wrote " << opt.out << " (" << last.bytes << " bytes)\n";
    return 0;
  } catch (const wwc::exception& e) {
    std::cerr << "wwc error [" << wwc::to_string(e.code()) << "]: " << e.what() << "\n";
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
