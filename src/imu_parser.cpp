// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include <algorithm>
#include <cstdint>

namespace wwc {
namespace {

constexpr std::size_t k_imu_record_bytes = 20;
constexpr double k_deg_to_rad = 3.14159265358979323846 / 180.0;

inline std::int16_t read_be_i16(const std::uint8_t* p) {
  const std::uint16_t u =
      (static_cast<std::uint16_t>(p[0]) << 8) | static_cast<std::uint16_t>(p[1]);
  return static_cast<std::int16_t>(u);
}

inline std::uint64_t read_be_u64(const std::uint8_t* p) {
  std::uint64_t v = 0;
  for (int i = 0; i < 8; ++i) {
    v = (v << 8) | static_cast<std::uint64_t>(p[i]);
  }
  return v;
}

}  // namespace

std::vector<imu_sample> parse_imu_uvc_buffer(const std::uint8_t* data, std::size_t bytes,
                                             std::uint64_t host_timestamp_ns,
                                             std::uint64_t& last_hw_ticks,
                                             const imu_config& cfg) {
  if (!data || bytes < k_imu_record_bytes) return {};
  if (cfg.accel_lsb_per_g <= 0.0 || cfg.gyro_lsb_per_dps <= 0.0) {
    throw exception(error::invalid_argument, "imu_config LSB scales must be positive");
  }

  const std::size_t count = bytes / k_imu_record_bytes;
  const double accel_scale = cfg.gravity_mps2 / cfg.accel_lsb_per_g;
  const double gyro_scale = k_deg_to_rad / cfg.gyro_lsb_per_dps;

  // Collect all rows strictly newer than last_hw_ticks, then sort ascending and deduplicate
  // so output is strictly monotonic even across ring-buffer wraps or mid-DMA updates.
  std::vector<imu_sample> samples;
  std::uint64_t newest_ticks = last_hw_ticks;

  for (std::size_t i = 0; i < count; ++i) {
    const std::uint8_t* row = data + i * k_imu_record_bytes;
    const std::uint64_t hw_ticks = read_be_u64(row + 12);
    if (hw_ticks == 0 || hw_ticks <= last_hw_ticks) continue;

    imu_sample s;
    s.timestamp_ns = host_timestamp_ns;
    s.hw_timestamp_ns = hw_ticks * cfg.hw_tick_ns;
    s.accel_mps2 = {
        static_cast<double>(read_be_i16(row + 0)) * accel_scale,
        static_cast<double>(read_be_i16(row + 2)) * accel_scale,
        static_cast<double>(read_be_i16(row + 4)) * accel_scale,
    };
    s.gyro_rads = {
        static_cast<double>(read_be_i16(row + 6)) * gyro_scale,
        static_cast<double>(read_be_i16(row + 8)) * gyro_scale,
        static_cast<double>(read_be_i16(row + 10)) * gyro_scale,
    };
    if (hw_ticks > newest_ticks) newest_ticks = hw_ticks;
    samples.push_back(s);
  }

  if (newest_ticks > last_hw_ticks) {
    last_hw_ticks = newest_ticks;
  }

  std::sort(samples.begin(), samples.end(),
            [](const imu_sample& a, const imu_sample& b) {
              return a.hw_timestamp_ns < b.hw_timestamp_ns;
            });
  samples.erase(std::unique(samples.begin(), samples.end(),
                            [](const imu_sample& a, const imu_sample& b) {
                              return a.hw_timestamp_ns == b.hw_timestamp_ns;
                            }),
                samples.end());
  return samples;
}

}  // namespace wwc
