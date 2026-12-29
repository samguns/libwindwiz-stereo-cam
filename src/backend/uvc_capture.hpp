// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "windwiz_cam/windwiz_cam.hpp"

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace wwc {
namespace detail {

constexpr std::uint32_t fourcc(char a, char b, char c, char d) {
  return a | (b << 8) | (c << 16) | (std::uint32_t(d) << 24);
}

struct enumerated_node {
  std::string path;
  std::string bus_info;
  std::string usb_device_dir;
  std::string card;
  std::uint16_t vid = 0;
  std::uint16_t pid = 0;
  std::string serial;
  int width = 0;
  int height = 0;
  std::uint32_t pixelformat = 0;
};

std::vector<enumerated_node> enumerate_uvc_nodes(std::uint16_t vid);

class uvc_capture {
 public:
  uvc_capture() = default;
  ~uvc_capture();

  uvc_capture(const uvc_capture&) = delete;
  uvc_capture& operator=(const uvc_capture&) = delete;

  void open_node(const std::string& path, int width, int height, std::uint32_t fourcc, int fps);
  void start();
  void stop();
  void close();

  // Output tightly packed GREY or YUYV rows, host time in seconds and sequence.
  void dequeue(std::vector<std::uint8_t>& plane, double& timestamp_s, std::uint64_t& frame_number);

  void set_auto_exposure(bool enable);

  int width() const { return width_; }
  int height() const { return height_; }
  int stride() const { return bytes_per_line_ > 0 ? bytes_per_line_ : width_; }

 private:
#ifdef _WIN32
  friend std::vector<enumerated_node> enumerate_uvc_nodes(std::uint16_t);
  struct state;
  std::shared_ptr<state> win_;
#else
  struct buffer_map {
    void* start = nullptr;
    std::size_t length = 0;
  };
  int fd_ = -1;
  std::size_t source_pitch_ = 0;
  std::vector<buffer_map> maps_;
#endif
  std::atomic<bool> streaming_{false};
  int width_ = 0;
  int height_ = 0;
  int bytes_per_line_ = 0;
};

}  // namespace detail
}  // namespace wwc
