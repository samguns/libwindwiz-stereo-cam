// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

namespace {

int g_fail = 0;
#define CHECK(cond, msg)                                                 \
  do {                                                                   \
    if (!(cond)) {                                                       \
      std::cerr << "FAIL [" << __LINE__ << "]: " << (msg) << std::endl; \
      ++g_fail;                                                          \
    }                                                                    \
  } while (0)

void write_be_i16(std::uint8_t* p, std::int16_t v) {
  const auto u = static_cast<std::uint16_t>(v);
  p[0] = static_cast<std::uint8_t>((u >> 8) & 0xFF);
  p[1] = static_cast<std::uint8_t>(u & 0xFF);
}

void write_be_u64(std::uint8_t* p, std::uint64_t v) {
  for (int i = 7; i >= 0; --i) {
    p[i] = static_cast<std::uint8_t>(v & 0xFF);
    v >>= 8;
  }
}

void pack_row(std::uint8_t* row, std::int16_t ax, std::int16_t ay, std::int16_t az,
              std::int16_t gx, std::int16_t gy, std::int16_t gz, std::uint64_t ticks) {
  write_be_i16(row + 0, ax);
  write_be_i16(row + 2, ay);
  write_be_i16(row + 4, az);
  write_be_i16(row + 6, gx);
  write_be_i16(row + 8, gy);
  write_be_i16(row + 10, gz);
  write_be_u64(row + 12, ticks);
}

}  // namespace

int main() {
  // Build a 120-row (2400-byte) rolling FIFO matching real Ventuno hardware capture:
  // row 0 = newest (ticks=100300), row 1 = 100200, row 2 = 100100, rest zeroed.
  std::vector<std::uint8_t> buf1(2400, 0);
  pack_row(buf1.data() + 0 * 20, -4, 2048, -50, 0, 16, 0, 100300);
  pack_row(buf1.data() + 1 * 20, 0, 2048, 0, 0, 0, 0, 100200);
  pack_row(buf1.data() + 2 * 20, 0, 2048, 0, 0, 0, 0, 100100);

  std::uint64_t last_ticks = 0;
  auto s1 = wwc::parse_imu_uvc_buffer(buf1.data(), buf1.size(), 9999, last_ticks);
  CHECK(s1.size() == 3, "decoded 3 non-zero samples");
  CHECK(last_ticks == 100300, "last_hw_ticks updated to newest");
  // Chronological order: oldest first
  CHECK(s1[0].hw_timestamp_ns == 100100ULL * 10000ULL, "sample 0 is oldest");
  CHECK(s1[2].hw_timestamp_ns == 100300ULL * 10000ULL, "sample 2 is newest");
  CHECK(std::abs(s1[1].accel_mps2[1] - 9.80665) < 1e-4, "2048 LSB == 1g");

  // Second buffer overlaps by 2 rows and adds 1 new row (ticks=100400)
  std::vector<std::uint8_t> buf2(2400, 0);
  pack_row(buf2.data() + 0 * 20, 0, 2048, 0, 0, 0, 0, 100400);
  pack_row(buf2.data() + 1 * 20, -4, 2048, -50, 0, 16, 0, 100300);
  pack_row(buf2.data() + 2 * 20, 0, 2048, 0, 0, 0, 0, 100200);

  auto s2 = wwc::parse_imu_uvc_buffer(buf2.data(), buf2.size(), 10000, last_ticks);
  CHECK(s2.size() == 1, "overlapping FIFO entries deduplicated");
  CHECK(s2[0].hw_timestamp_ns == 100400ULL * 10000ULL, "only newest sample emitted");
  CHECK(last_ticks == 100400, "last_hw_ticks advanced to 100400");

  if (g_fail == 0) {
    std::cout << "test_imu_parser ok" << std::endl;
    return 0;
  }
  return 1;
}
