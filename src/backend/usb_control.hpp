// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <memory>
#include <vector>
#include <string>

namespace wwc {
struct device_info;
}

namespace wwc {
namespace detail {

// UVC discovery is format-based. Do not send FPGA commands to unrelated FTDI devices.
constexpr bool has_vendor_protocol(std::uint16_t pid) {
  return pid == 0x6030 || pid == 0x602e;
}

// Open platform USB transport for WindWiz vendor control transfers
// (sensor exposure/gain I2C passthrough and factory ROM identity reads).
class usb_control {
 public:
  // Opens the WindWiz USB device that owns the given UVC interface.
  static usb_control open_for_video_node(const std::string& video_node);

  // Opens the WindWiz USB device that owns one of this device's video nodes.
  static usb_control open_for_device(const device_info& info);

  ~usb_control();
  usb_control(usb_control&& other) noexcept;
  usb_control& operator=(usb_control&& other) noexcept;
  usb_control(const usb_control&) = delete;
  usb_control& operator=(const usb_control&) = delete;

  // Low-level FPGA I2C passthrough write (wValue=0x0064, wIndex=0x0475, 4 bytes).
  void write_sensor_reg(std::uint8_t sensor_id, std::uint16_t reg, std::uint8_t val);

  // Stereo OV9281 exposure (1..507) and gain (1..15) applied to both eyes (0xe2, 0xe3).
  void set_stereo_exposure(int exposure);
  void set_stereo_gain(int gain);

  // Middle RGB Sony IMX exposure (8..2146) and gain (1..72) applied to 0xe1.
  void set_rgb_exposure(int exposure);
  void set_rgb_gain(int gain);

  // Factory ROM identity: firmware, model, product serial, camera count, IMU count.
  // Leaves those fields unchanged when the control read fails.
  void read_module_identity(device_info& info);

  // Read ROM words for addresses [first, first + count).
  std::vector<std::uint32_t> read_rom_words(std::uint16_t first, std::uint16_t count);

 private:
  struct connection;
  explicit usb_control(std::unique_ptr<connection> handle);
  void transfer(std::uint8_t direction, std::uint16_t value, std::uint8_t (&data)[4]);
  std::uint32_t read_rom_word(std::uint16_t addr);
  std::unique_ptr<connection> handle_;
};

}  // namespace detail
}  // namespace wwc
