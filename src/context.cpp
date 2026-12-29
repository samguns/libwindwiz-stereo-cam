// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include "backend/usb_control.hpp"
#include "backend/uvc_capture.hpp"

#include <algorithm>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>

namespace wwc {
namespace {

constexpr std::uint16_t k_vid = 0x0403;
constexpr double k_min_usb_mbps = 5000.0;

std::string hex4(std::uint16_t v) {
  char buf[8];
  std::snprintf(buf, sizeof(buf), "%04x", v);
  return buf;
}

#ifndef _WIN32
double read_usb_speed_mbps(const std::string& sysfs_hint) {
  // Walk parents for "speed" file (Mbps as decimal, e.g. 5000)
  std::string path = sysfs_hint;
  for (int i = 0; i < 10 && !path.empty(); ++i) {
    std::ifstream in(path + "/speed");
    if (in) {
      double mbps = 0;
      in >> mbps;
      if (mbps > 0) return mbps;
    }
    auto pos = path.find_last_of('/');
    if (pos == std::string::npos || pos == 0) break;
    path = path.substr(0, pos);
  }
  return 0.0;
}

std::string sysfs_for_video(const std::string& video_path) {
  std::string name = video_path;
  auto slash = name.find_last_of('/');
  if (slash != std::string::npos) name = name.substr(slash + 1);
  std::string link = "/sys/class/video4linux/" + name + "/device";
  char resolved[PATH_MAX];
  if (!::realpath(link.c_str(), resolved)) return {};
  return resolved;
}

#endif

device_info to_info(const detail::enumerated_node& n) {
  device_info info;
  info.usb_vendor = hex4(n.vid);
  info.usb_product = hex4(n.pid);
  info.serial = n.serial;
  info.stereo_node = n.path;
  info.port = n.bus_info;
#ifndef _WIN32
  info.usb_speed_mbps = read_usb_speed_mbps(sysfs_for_video(n.path));
#endif
  return info;
}

bool is_stereo_geometry(const detail::enumerated_node& n) {
  if (n.pixelformat != detail::fourcc('G', 'R', 'E', 'Y')) return false;
  if (n.width == 1280 && (n.height == 401 || n.height == 400)) return true;
  if (n.width == 2560 && (n.height == 801 || n.height == 800)) return true;
  return false;
}

bool is_rgb_geometry(const detail::enumerated_node& n) {
  if (n.pixelformat != detail::fourcc('G', 'R', 'E', 'Y')) return false;
  if (n.width == 1920 && (n.height == 1081 || n.height == 1080)) return true;
  if (n.width == 960 && (n.height == 541 || n.height == 540)) return true;
  return false;
}

bool is_imu_geometry(const detail::enumerated_node& n) {
  if (n.pixelformat != detail::fourcc('Y', 'U', 'Y', 'V')) return false;
  return n.width == 10 && n.height == 120;
}

}  // namespace

struct context::impl {};

context::context() : impl_(std::make_unique<impl>()) {}
context::~context() = default;

std::vector<device_info> context::query_devices() const {
  auto nodes = detail::enumerate_uvc_nodes(k_vid);
  // Sort by path so lower videoN index wins deterministically if duplicates appear
  std::sort(nodes.begin(), nodes.end(),
            [](const detail::enumerated_node& a, const detail::enumerated_node& b) {
              return a.path < b.path;
            });

  // Group all UVC channels belonging to the same physical USB device
  std::map<std::string, device_info> grouped;
  for (const auto& n : nodes) {
    const std::string key = !n.usb_device_dir.empty()
                                ? n.usb_device_dir
                                : (!n.serial.empty() ? n.serial : n.bus_info);
    auto& info = grouped[key];
    if (info.usb_vendor.empty()) {
      info = to_info(n);
      info.stereo_node.clear();
      if (!n.usb_device_dir.empty()) {
        const auto slash = n.usb_device_dir.find_last_of('/');
        info.usb_port_id = slash == std::string::npos ? n.usb_device_dir
                                                      : n.usb_device_dir.substr(slash + 1);
      }
    }
    if (is_stereo_geometry(n) && info.stereo_node.empty()) {
      info.stereo_node = n.path;
      info.port = n.bus_info;
    } else if (is_rgb_geometry(n) && info.rgb_node.empty()) {
      info.rgb_node = n.path;
    } else if (is_imu_geometry(n) && info.imu_node.empty()) {
      info.imu_node = n.path;
    }
  }

  std::vector<device_info> devices;
  for (auto& kv : grouped) {
    if (kv.second.stereo_node.empty() && kv.second.rgb_node.empty() &&
        kv.second.imu_node.empty()) {
      continue;
    }
    // Read the factory identity from the ROM of this USB device.
    try {
      detail::usb_control::open_for_device(kv.second).read_module_identity(kv.second);
    } catch (const exception&) {
      // USB iSerial remains available when the factory ROM cannot be read.
    }
    devices.push_back(std::move(kv.second));
  }
  return devices;
}

device context::open(const device_info& info) const {
  const std::string& probe_node = !info.stereo_node.empty()
                                      ? info.stereo_node
                                      : (!info.rgb_node.empty() ? info.rgb_node : info.imu_node);
  if (probe_node.empty()) {
    throw exception(error::invalid_argument, "device_info has no video nodes");
  }
  if (info.usb_speed_mbps > 0.0 && info.usb_speed_mbps < k_min_usb_mbps) {
    throw exception(error::usb_too_slow,
                    "USB speed " + std::to_string(info.usb_speed_mbps) +
                        " Mbps < SuperSpeed; use USB 3.x");
  }
#ifndef _WIN32
  // Re-check speed from sysfs when unknown
  if (info.usb_speed_mbps <= 0.0) {
    double mbps = read_usb_speed_mbps(sysfs_for_video(probe_node));
    if (mbps > 0.0 && mbps < k_min_usb_mbps) {
      throw exception(error::usb_too_slow,
                      "USB speed " + std::to_string(mbps) + " Mbps < SuperSpeed; use USB 3.x");
    }
  }
#endif
  device dev = device::from_info(info);

  // The factory calibration is stored in the ROM of the USB device that owns these video nodes.
  try {
    auto control = detail::usb_control::open_for_device(info);
    auto calibration = calibration_from_rom_words(control.read_rom_words(0, 0x100));
    if (info.product_serial.empty() || calibration.device_serial == info.product_serial) {
      calibration.usb_serial = info.serial;
      dev.set_rom_calibration(std::move(calibration));
    }
  } catch (const exception&) {
    // The device stays usable for streaming. A profile file can still supply calibration.
  }
  return dev;
}

device context::open_default() const {
  auto devices = query_devices();
  if (devices.empty()) throw exception(error::not_found, "no compatible WindWiz UVC device");
  // As with librealsense, the first discovered device is opened when several are connected.
  return open(devices.front());
}

}  // namespace wwc
