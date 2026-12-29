// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "windwiz_cam/windwiz_cam.hpp"

#include "backend/uvc_capture.hpp"

#include <atomic>
#include <optional>
#include <thread>

namespace wwc {

struct device::impl {
  device_info info;
  std::optional<calibration_view> calibration;
  std::shared_ptr<stereo_sensor::impl> stereo_s;
  std::shared_ptr<rgb_sensor::impl> rgb_s;
  std::shared_ptr<imu_sensor::impl> imu_s;
};

struct stereo_sensor::impl {
  device_info info;
  stream_config cfg{};
  detail::uvc_capture capture;
  std::thread worker;
  std::atomic<bool> stop_flag{false};
  std::atomic<bool> streaming{false};
  frame_callback callback;
  std::vector<std::uint8_t> raw_plane;
  std::vector<std::uint8_t> stack;
  std::weak_ptr<impl> self;
};

struct rgb_sensor::impl {
  device_info info;
  rgb_config cfg{};
  detail::uvc_capture capture;
  std::thread worker;
  std::atomic<bool> stop_flag{false};
  std::atomic<bool> streaming{false};
  frame_callback callback;
  std::vector<std::uint8_t> raw_plane;
  std::vector<std::uint8_t> out_buf;
  std::weak_ptr<impl> self;
};

struct imu_sensor::impl {
  device_info info;
  imu_config cfg{};
  detail::uvc_capture capture;
  std::thread worker;
  std::atomic<bool> stop_flag{false};
  std::atomic<bool> streaming{false};
  imu_callback callback;
  std::vector<std::uint8_t> raw_buf;
  std::uint64_t last_hw_ticks = 0;
  std::weak_ptr<impl> self;
};

}  // namespace wwc
