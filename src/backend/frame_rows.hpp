// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace wwc::detail {

// The final row may omit its trailing padding. Check bounds before copying
// anything and avoid overflowing pitch * rows for malformed driver metadata.
inline bool pack_rows(std::uint8_t* dst, std::size_t capacity,
                      const std::uint8_t* src, std::size_t length,
                      std::size_t row, std::size_t pitch, std::size_t rows) {
  if (!dst || !src || !rows || !row || pitch < row || length < row ||
      capacity / row < rows || (length - row) / pitch < rows - 1) return false;
  if (pitch == row) {
    std::memcpy(dst, src, row * rows);
  } else {
    for (std::size_t y = 0; y < rows; ++y)
      std::memcpy(dst + y * row, src + y * pitch, row);
  }
  return true;
}

}  // namespace wwc::detail
