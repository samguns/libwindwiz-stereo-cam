// SPDX-License-Identifier: Apache-2.0

#include "usb_control.hpp"

#include "windwiz_cam/windwiz_cam.hpp"

#ifdef _WIN32
#include "windows_usb.hpp"
#include <winusb.h>
#include <cwchar>
#else
#include <charconv>
#include <cstdlib>
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <utility>
#include <vector>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <string>

namespace wwc {
namespace detail {
namespace {

#ifndef _WIN32
std::string read_sysfs_trimmed(const std::string& path) {
  std::ifstream in(path);
  std::string s;
  if (!in || !std::getline(in, s)) return {};
  while (!s.empty() && (s.back() == '\n' || s.back() == '\r' || s.back() == ' ')) {
    s.pop_back();
  }
  return s;
}

std::string usb_dev_path_for_video_node(const std::string& video_node) {
  if (video_node.empty()) return {};
  std::string name = video_node;
  const auto slash = name.find_last_of('/');
  if (slash != std::string::npos) name = name.substr(slash + 1);
  char resolved[4096];
  if (!::realpath(("/sys/class/video4linux/" + name + "/device").c_str(), resolved)) return {};

  std::string path = resolved;
  for (int i = 0; i < 10 && !path.empty() && path != "/"; ++i) {
    const auto product = read_sysfs_trimmed(path + "/idProduct");
    std::uint16_t pid{};
    const auto end = product.data() + product.size();
    const auto parsed = std::from_chars(product.data(), end, pid, 16);
    if (read_sysfs_trimmed(path + "/idVendor") == "0403" &&
        parsed.ec == std::errc{} && parsed.ptr == end && has_vendor_protocol(pid)) {
      const std::string bus_s = read_sysfs_trimmed(path + "/busnum");
      const std::string dev_s = read_sysfs_trimmed(path + "/devnum");
      if (bus_s.empty() || dev_s.empty()) return {};
      char buf[64];
      std::snprintf(buf, sizeof(buf), "/dev/bus/usb/%03d/%03d", std::atoi(bus_s.c_str()),
                    std::atoi(dev_s.c_str()));
      return buf;
    }
    const auto pos = path.find_last_of('/');
    if (pos == std::string::npos || pos == 0) break;
    path = path.substr(0, pos);
  }
  return {};
}

#endif

std::uint32_t bswap32(std::uint32_t v) {
  return ((v & 0x000000FFu) << 24) | ((v & 0x0000FF00u) << 8) | ((v & 0x00FF0000u) >> 8) |
         ((v & 0xFF000000u) >> 24);
}

std::string rom_words_to_text(const std::uint32_t* words, int count) {
  std::string out(static_cast<std::size_t>(count) * 4, '\0');
  for (int i = 0; i < count; ++i) {
    const std::uint32_t rev = bswap32(words[i]);
    std::memcpy(out.data() + static_cast<std::size_t>(i) * 4, &rev, 4);
  }
  const auto end = out.find('\0');
  if (end != std::string::npos) out.resize(end);
  return out;
}

}  // namespace

struct usb_control::connection {
#ifdef _WIN32
  HANDLE file = INVALID_HANDLE_VALUE;
  WINUSB_INTERFACE_HANDLE usb = nullptr;

  ~connection() {
    if (usb) WinUsb_Free(usb);
    if (file != INVALID_HANDLE_VALUE) CloseHandle(file);
  }
#else
  int fd = -1;
  ~connection() { if (fd >= 0) ::close(fd); }
#endif
};

usb_control::usb_control(std::unique_ptr<connection> handle) : handle_(std::move(handle)) {}
usb_control::~usb_control() = default;
usb_control::usb_control(usb_control&&) noexcept = default;
usb_control& usb_control::operator=(usb_control&&) noexcept = default;

usb_control usb_control::open_for_video_node(const std::string& video_node) {
#ifdef _WIN32
  std::uint16_t pid{};
  const auto owner = win_usb::parent(win_usb::wide_path(video_node), &pid);
  if (owner.empty() || !has_vendor_protocol(pid))
    throw exception(error::not_found, "Unknown WindWiz vendor control protocol");

  auto try_bridge = [&](GUID guid) -> std::unique_ptr<connection> {
    ULONG size{};
    if (CM_Get_Device_Interface_List_SizeW(&size, &guid, nullptr, 0) != CR_SUCCESS || !size)
      return {};
    std::vector<wchar_t> paths(size);
    if (CM_Get_Device_Interface_ListW(&guid, nullptr, paths.data(), size, 0) != CR_SUCCESS)
      return {};
    for (const auto* path = paths.data(); *path; path += std::wcslen(path) + 1) {
      if (win_usb::parent(path) != owner) continue;
      auto c = std::make_unique<connection>();
      c->file = CreateFileW(path, GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE,
                            nullptr, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, nullptr);
      if (c->file != INVALID_HANDLE_VALUE && WinUsb_Initialize(c->file, &c->usb)) return c;
    }
    return {};
  };

  // FTDI's bridge registers both the WinUSB and USBDevice interface classes.
  // Match the physical parent for every candidate, including custom driver GUIDs.
  WCHAR guid_text[64]{};
  GUID custom{};
  const auto length = GetEnvironmentVariableW(L"WINDWIZ_WINUSB_GUID", guid_text, 64);
  if (length) {
    if (length >= 64 || FAILED(CLSIDFromString(guid_text, &custom)))
      throw exception(error::invalid_argument, "Invalid WINDWIZ_WINUSB_GUID");
    if (auto handle = try_bridge(custom)) return usb_control(std::move(handle));
  }
  constexpr GUID winusb = {0xdee824ef, 0x729b, 0x4a0e, {0x9c,0x14,0xb7,0x11,0x7d,0x33,0xa8,0x17}};
  constexpr GUID usb_device = {0x88bae032, 0x5a81, 0x49f0, {0xbc,0x3d,0xa4,0xff,0x13,0x82,0x16,0xd6}};
  for (const auto& guid : {winusb, usb_device}) {
    if (auto handle = try_bridge(guid)) return usb_control(std::move(handle));
  }
  throw exception(error::io, "No matching WindWiz WinUSB control interface");
#else
  const std::string path = usb_dev_path_for_video_node(video_node);
  if (path.empty()) {
    throw exception(error::not_found,
                    "WindWiz USB control interface for " + video_node + " not found");
  }
  auto handle = std::make_unique<connection>();
  handle->fd = ::open(path.c_str(), O_RDWR);
  if (handle->fd < 0)
    throw exception(error::io, "Failed to open " + path + ": " + std::strerror(errno));
  return usb_control(std::move(handle));
#endif
}

usb_control usb_control::open_for_device(const device_info& info) {
  const std::string& node = !info.stereo_node.empty()
                                ? info.stereo_node
                                : (!info.rgb_node.empty() ? info.rgb_node : info.imu_node);
  return open_for_video_node(node);
}

// Both ROM reads and FPGA sensor writes use a four-byte I2C bridge transaction.
void usb_control::transfer(std::uint8_t direction, std::uint16_t value, std::uint8_t (&data)[4]) {
  if (!handle_) throw exception(error::io, "USB control handle is not open");
  constexpr std::uint8_t request = 0x05;
  constexpr std::uint16_t index = 0x0475;
#ifdef _WIN32
  WINUSB_SETUP_PACKET setup{direction, request, value, index, sizeof(data)};
  ULONG count{};
  if (!WinUsb_ControlTransfer(handle_->usb, setup, data, sizeof(data), &count, nullptr))
    throw exception(error::io, "WinUSB transfer failed: " + std::to_string(GetLastError()));
#else
  usbdevfs_ctrltransfer ctrl{};
  ctrl.bRequestType = direction;
  ctrl.bRequest = request;
  ctrl.wValue = value;
  ctrl.wIndex = index;
  ctrl.wLength = sizeof(data);
  ctrl.timeout = 1000;
  ctrl.data = data;
  const int count = ::ioctl(handle_->fd, USBDEVFS_CONTROL, &ctrl);
  if (count < 0)
    throw exception(error::io, std::string("USB transfer failed: ") + std::strerror(errno));
#endif
  if (count != 4) throw exception(error::io, "Incomplete USB control transfer");
}

void usb_control::write_sensor_reg(std::uint8_t sensor_id, std::uint16_t reg, std::uint8_t val) {
  std::uint8_t payload[4] = {
      sensor_id,
      static_cast<std::uint8_t>((reg >> 8) & 0xFF),
      static_cast<std::uint8_t>(reg & 0xFF),
      val,
  };
  transfer(0x40, 0x64, payload);
}

void usb_control::set_stereo_exposure(int exposure) {
  const int clamped = std::max(1, std::min(507, exposure));
  const std::uint32_t v = static_cast<std::uint32_t>(clamped) << 4;
  const std::uint8_t r0 = static_cast<std::uint8_t>((v >> 16) & 0x0F);
  const std::uint8_t r1 = static_cast<std::uint8_t>((v >> 8) & 0xFF);
  const std::uint8_t r2 = static_cast<std::uint8_t>(v & 0xF0);
  for (std::uint8_t sid : {std::uint8_t{0xE2}, std::uint8_t{0xE3}}) {
    write_sensor_reg(sid, 0x3500, r0);
    write_sensor_reg(sid, 0x3501, r1);
    write_sensor_reg(sid, 0x3502, r2);
  }
}

void usb_control::set_stereo_gain(int gain) {
  const int clamped = std::max(1, std::min(15, gain));
  const std::uint8_t g = static_cast<std::uint8_t>(clamped << 4);
  for (std::uint8_t sid : {std::uint8_t{0xE2}, std::uint8_t{0xE3}}) {
    write_sensor_reg(sid, 0x3509, g);
  }
}

void usb_control::set_rgb_exposure(int exposure) {
  const int clamped = std::max(8, std::min(2146, exposure));
  const std::uint32_t shr0 = static_cast<std::uint32_t>(2250 - clamped);
  write_sensor_reg(0xE1, 0x3050, static_cast<std::uint8_t>(shr0 & 0xFF));
  write_sensor_reg(0xE1, 0x3051, static_cast<std::uint8_t>((shr0 >> 8) & 0xFF));
  write_sensor_reg(0xE1, 0x3052, static_cast<std::uint8_t>((shr0 >> 16) & 0xFF));
}

void usb_control::set_rgb_gain(int gain) {
  const int clamped = std::max(1, std::min(72, gain));
  const std::uint16_t reg = static_cast<std::uint16_t>((clamped * 10) / 3);
  write_sensor_reg(0xE1, 0x3090, static_cast<std::uint8_t>(reg & 0xFF));
  write_sensor_reg(0xE1, 0x3091, static_cast<std::uint8_t>((reg >> 8) & 0xFF));
}

std::uint32_t usb_control::read_rom_word(std::uint16_t addr) {
  std::uint8_t buf[4] = {};
  transfer(0xC0, addr, buf);
  std::uint32_t word = 0;
  std::memcpy(&word, buf, 4);
  return word;
}

std::vector<std::uint32_t> usb_control::read_rom_words(std::uint16_t first, std::uint16_t count) {
  std::vector<std::uint32_t> words;
  words.reserve(count);
  for (std::uint32_t i = 0; i < count; ++i) {
    words.push_back(read_rom_word(static_cast<std::uint16_t>(first + i)));
  }
  return words;
}

void usb_control::read_module_identity(device_info& info) {
  const std::uint32_t major = read_rom_word(0x80);
  const std::uint32_t minor = read_rom_word(0x81);
  const std::uint32_t patch = read_rom_word(0x82);
  char fw[32];
  std::snprintf(fw, sizeof(fw), "%u.%u.%u", major, minor, patch);

  std::uint32_t model_words[4];
  for (int i = 0; i < 4; ++i) model_words[i] = read_rom_word(static_cast<std::uint16_t>(0x85 + i));
  std::uint32_t serial_words[8];
  for (int i = 0; i < 8; ++i) serial_words[i] = read_rom_word(static_cast<std::uint16_t>(0x89 + i));

  std::string model = rom_words_to_text(model_words, 4);
  std::string product_serial = rom_words_to_text(serial_words, 8);
  const int camera_count = static_cast<int>(read_rom_word(0x91));
  const int imu_count = static_cast<int>(read_rom_word(0x92));
  if (product_serial.empty() || model.empty()) {
    throw exception(error::io, "Device ROM identity was empty");
  }

  info.firmware_version = fw;
  info.device_model = std::move(model);
  info.product_serial = std::move(product_serial);
  info.camera_count = camera_count;
  info.imu_count = imu_count;
}

}  // namespace detail
}  // namespace wwc
