// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include <algorithm>
#include <cstdint>
#include <cstring>

namespace wwc {
namespace {

inline std::uint8_t clamp_u8(float v) {
  if (v <= 0.0f) return 0;
  if (v >= 255.0f) return 255;
  return static_cast<std::uint8_t>(v + 0.5f);
}

// Returns 0 = R, 1 = G, 2 = B at (x, y) for the given Bayer order.
inline int bayer_color_at(int x, int y, bayer_order order) {
  const int p = ((y & 1) << 1) | (x & 1);
  switch (order) {
    case bayer_order::rggb: {
      static constexpr int k[4] = {0, 1, 1, 2};
      return k[p];
    }
    case bayer_order::bggr: {
      static constexpr int k[4] = {2, 1, 1, 0};
      return k[p];
    }
    case bayer_order::grbg: {
      static constexpr int k[4] = {1, 0, 2, 1};
      return k[p];
    }
    case bayer_order::gbrg: {
      static constexpr int k[4] = {1, 2, 0, 1};
      return k[p];
    }
  }
  return 1;
}

}  // namespace

void layout_bayer_to_rgb(const std::uint8_t* src, int src_width, int src_height,
                         int src_stride, const rgb_config& cfg,
                         std::vector<std::uint8_t>& out_buf) {
  if (!src) throw exception(error::invalid_argument, "src pointer is null");
  if (cfg.width <= 0 || cfg.height <= 0) {
    throw exception(error::invalid_argument, "rgb_config dimensions must be positive");
  }
  if (src_width < cfg.width || src_height < cfg.height || src_stride < cfg.width) {
    throw exception(error::invalid_argument, "raw RGB buffer smaller than rgb_config");
  }

  const int w = cfg.width;
  const int h = cfg.height;

  if (cfg.format == pixel_format::bayer8) {
    out_buf.resize(static_cast<std::size_t>(w) * h);
    if (!cfg.rotate_180) {
      for (int y = 0; y < h; ++y) {
        std::memcpy(out_buf.data() + static_cast<std::size_t>(y) * w,
                    src + static_cast<std::size_t>(y) * src_stride,
                    static_cast<std::size_t>(w));
      }
    } else {
      for (int y = 0; y < h; ++y) {
        const std::uint8_t* srow = src + static_cast<std::size_t>(h - 1 - y) * src_stride;
        std::uint8_t* drow = out_buf.data() + static_cast<std::size_t>(y) * w;
        for (int x = 0; x < w; ++x) {
          drow[x] = srow[w - 1 - x];
        }
      }
    }
    return;
  }

  // Fast integer-LUT bilinear Bayer demosaic -> RGB24 or BGR24
  const bool bgr = (cfg.format == pixel_format::bgr24);
  const int r_idx = bgr ? 2 : 0;
  const int g_idx = 1;
  const int b_idx = bgr ? 0 : 2;

  std::uint8_t lut_r[256], lut_g[256], lut_b[256];
  for (int i = 0; i < 256; ++i) {
    lut_r[i] = clamp_u8(static_cast<float>(i) * cfg.wb_r);
    lut_g[i] = clamp_u8(static_cast<float>(i) * cfg.wb_g);
    lut_b[i] = clamp_u8(static_cast<float>(i) * cfg.wb_b);
  }

  auto at = [&](int x, int y) -> int {
    const int cx = std::max(0, std::min(w - 1, x));
    const int cy = std::max(0, std::min(h - 1, y));
    return static_cast<int>(src[static_cast<std::size_t>(cy) * src_stride + cx]);
  };

  out_buf.resize(static_cast<std::size_t>(w) * h * 3u);
  for (int y = 0; y < h; ++y) {
    const int dy = cfg.rotate_180 ? (h - 1 - y) : y;
    std::uint8_t* drow = out_buf.data() + static_cast<std::size_t>(dy) * w * 3u;
    const bool interior_y = (y > 0 && y < h - 1);
    const std::uint8_t* rm1 = interior_y ? (src + static_cast<std::size_t>(y - 1) * src_stride) : nullptr;
    const std::uint8_t* r0 = src + static_cast<std::size_t>(y) * src_stride;
    const std::uint8_t* rp1 = interior_y ? (src + static_cast<std::size_t>(y + 1) * src_stride) : nullptr;
    const int c_even = bayer_color_at(0, y, cfg.bayer);
    const int c_odd = bayer_color_at(1, y, cfg.bayer);
    const bool g_even_h_is_r = (c_odd == 0);
    const bool g_odd_h_is_r = (c_even == 0);

    for (int x = 0; x < w; ++x) {
      const int c = (x & 1) ? c_odd : c_even;
      int r = 0, g = 0, b = 0;
      if (interior_y && x > 0 && x < w - 1) {
        if (c == 0) {
          r = r0[x];
          g = (r0[x - 1] + r0[x + 1] + rm1[x] + rp1[x] + 2) >> 2;
          b = (rm1[x - 1] + rm1[x + 1] + rp1[x - 1] + rp1[x + 1] + 2) >> 2;
        } else if (c == 2) {
          b = r0[x];
          g = (r0[x - 1] + r0[x + 1] + rm1[x] + rp1[x] + 2) >> 2;
          r = (rm1[x - 1] + rm1[x + 1] + rp1[x - 1] + rp1[x + 1] + 2) >> 2;
        } else {
          g = r0[x];
          const int h_avg = (r0[x - 1] + r0[x + 1] + 1) >> 1;
          const int v_avg = (rm1[x] + rp1[x] + 1) >> 1;
          const bool h_is_r = (x & 1) ? g_odd_h_is_r : g_even_h_is_r;
          if (h_is_r) { r = h_avg; b = v_avg; }
          else        { b = h_avg; r = v_avg; }
        }
      } else {
        if (c == 0) {
          r = at(x, y);
          g = (at(x - 1, y) + at(x + 1, y) + at(x, y - 1) + at(x, y + 1) + 2) >> 2;
          b = (at(x - 1, y - 1) + at(x + 1, y - 1) + at(x - 1, y + 1) + at(x + 1, y + 1) + 2) >> 2;
        } else if (c == 2) {
          b = at(x, y);
          g = (at(x - 1, y) + at(x + 1, y) + at(x, y - 1) + at(x, y + 1) + 2) >> 2;
          r = (at(x - 1, y - 1) + at(x + 1, y - 1) + at(x - 1, y + 1) + at(x + 1, y + 1) + 2) >> 2;
        } else {
          g = at(x, y);
          const int h_avg = (at(x - 1, y) + at(x + 1, y) + 1) >> 1;
          const int v_avg = (at(x, y - 1) + at(x, y + 1) + 1) >> 1;
          const bool h_is_r = (x & 1) ? g_odd_h_is_r : g_even_h_is_r;
          if (h_is_r) { r = h_avg; b = v_avg; }
          else        { b = h_avg; r = v_avg; }
        }
      }

      const int dx = cfg.rotate_180 ? (w - 1 - x) : x;
      std::uint8_t* px = drow + static_cast<std::size_t>(dx) * 3u;
      px[r_idx] = lut_r[r];
      px[g_idx] = lut_g[g];
      px[b_idx] = lut_b[b];
    }
  }
}

}  // namespace wwc
