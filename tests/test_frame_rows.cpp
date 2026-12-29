// SPDX-License-Identifier: Apache-2.0

#include "backend/frame_rows.hpp"
#include "backend/usb_control.hpp"

#include <array>
#include <limits>

using namespace wwc::detail;

static_assert(has_vendor_protocol(0x602e) && has_vendor_protocol(0x6030));
static_assert(!has_vendor_protocol(0xffff));

int main() {
  const std::uint8_t padded[] = {1, 2, 3, 4, 99, 99, 5, 6, 7, 8};
  const std::array<std::uint8_t, 8> expected{1, 2, 3, 4, 5, 6, 7, 8};
  std::array<std::uint8_t, 8> out{};
  if (!pack_rows(out.data(), out.size(), padded, sizeof(padded), 4, 6, 2) ||
      out != expected) return 1;
  out.fill(0);
  if (!pack_rows(out.data(), out.size(), expected.data(), expected.size(), 4, 4, 2) ||
      out != expected) return 2;
  if (pack_rows(out.data(), out.size(), padded, 9, 4, 6, 2)) return 3;
  if (pack_rows(out.data(), out.size(), padded, 10, 4, 3, 2)) return 4;
  if (pack_rows(out.data(), 7, padded, 10, 4, 6, 2)) return 5;
  if (pack_rows(out.data(), out.size(), padded, 10, 4,
                std::numeric_limits<std::size_t>::max(), 2)) return 6;
  return out == expected ? 0 : 7;
}
