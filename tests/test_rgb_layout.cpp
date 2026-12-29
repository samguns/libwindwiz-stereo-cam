// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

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

}  // namespace

int main() {
  // 1. RGGB constant color synthetic Bayer (8x6 + 1 footer row = 8x7)
  // R=100, G=150, B=200
  const int w = 8, h = 6;
  std::vector<std::uint8_t> raw(static_cast<std::size_t>(w) * (h + 1), 0xAA);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      std::uint8_t val = 150;
      if ((y & 1) == 0 && (x & 1) == 0) val = 100;       // R
      else if ((y & 1) == 1 && (x & 1) == 1) val = 200;  // B
      raw[static_cast<std::size_t>(y) * w + x] = val;
    }
  }

  // RGB24 demosaic strips footer row and recovers (100, 150, 200) at interior pixels
  {
    wwc::rgb_config cfg;
    cfg.width = w;
    cfg.height = h;
    cfg.format = wwc::pixel_format::rgb24;
    cfg.bayer = wwc::bayer_order::rggb;
    std::vector<std::uint8_t> out;
    wwc::layout_bayer_to_rgb(raw.data(), w, h + 1, w, cfg, out);
    CHECK(out.size() == static_cast<std::size_t>(w * h * 3), "rgb24 output size");
    const std::size_t idx = (2u * w + 2u) * 3u;
    CHECK(out[idx] == 100 && out[idx + 1] == 150 && out[idx + 2] == 200,
          "interior RGGB pixel demosaics to (100,150,200)");
  }

  // BGR24 channel swap + white balance gains
  {
    wwc::rgb_config cfg;
    cfg.width = w;
    cfg.height = h;
    cfg.format = wwc::pixel_format::bgr24;
    cfg.bayer = wwc::bayer_order::rggb;
    cfg.wb_r = 2.0f;
    cfg.wb_g = 1.0f;
    cfg.wb_b = 0.5f;
    std::vector<std::uint8_t> out;
    wwc::layout_bayer_to_rgb(raw.data(), w, h + 1, w, cfg, out);
    const std::size_t idx = (2u * w + 3u) * 3u;
    CHECK(out[idx] == 100 && out[idx + 1] == 150 && out[idx + 2] == 200,
          "BGR24 + WB gains yield (B=100, G=150, R=200)");
  }

  // Bayer8 footer strip + 180-deg rotation
  {
    raw[0] = 11;
    raw[static_cast<std::size_t>(h - 1) * w + (w - 1)] = 222;
    wwc::rgb_config cfg;
    cfg.width = w;
    cfg.height = h;
    cfg.format = wwc::pixel_format::bayer8;
    cfg.rotate_180 = true;
    std::vector<std::uint8_t> out;
    wwc::layout_bayer_to_rgb(raw.data(), w, h + 1, w, cfg, out);
    CHECK(out.size() == static_cast<std::size_t>(w * h), "bayer8 output size");
    CHECK(out[0] == 222 && out.back() == 11, "bayer8 rotate_180 swaps corners");
  }

  if (g_fail == 0) {
    std::cout << "test_rgb_layout ok" << std::endl;
    return 0;
  }
  return 1;
}
