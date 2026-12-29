// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include <iostream>

int main() {
  wwc::context ctx;
  const auto devices = ctx.query_devices();
  if (devices.empty()) {
    std::cerr << "No WindWiz device available for the ROM check\n";
    return 1;
  }
  for (const auto& info : devices) {
    std::cout << info.usb_vendor << ":" << info.usb_product << " USB=" << info.serial
              << " model=" << info.device_model << " factory=" << info.product_serial
              << " firmware=" << info.firmware_version << std::endl;
    if (info.product_serial.empty() || info.device_model.empty()) {
      std::cerr << "Factory identity unavailable\n";
      return 1;
    }
    auto device = ctx.open(info);
    if (!device.has_calibration()) {
      std::cerr << "Factory calibration unavailable\n";
      return 1;
    }
    const auto& cal = device.calibration();
    if (cal.source != "rom" || cal.device_serial != info.product_serial ||
        cal.eyes.size() != 2 || cal.width <= 0 || cal.height <= 0) {
      std::cerr << "Missing or mismatched stereo ROM calibration\n";
      return 1;
    }
    std::cout << "ROM stereo " << cal.width << "x" << cal.height
              << " fx=" << cal.eyes[0].K[0] << "," << cal.eyes[1].K[0] << std::endl;
  }
}
