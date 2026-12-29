// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include <algorithm>
#include <cstring>

namespace wwc {

static void copy_eye(const std::uint8_t* src_base, int src_stride, int which, int eye_w, int eye_h,
                     bool rotate_180, std::uint8_t* dst) {
  for (int y = 0; y < eye_h; ++y) {
    const std::uint8_t* row = src_base + static_cast<std::size_t>(y) * src_stride + which * eye_w;
    if (!rotate_180) {
      std::memcpy(dst + static_cast<std::size_t>(y) * eye_w, row, static_cast<std::size_t>(eye_w));
    } else {
      std::uint8_t* out = dst + static_cast<std::size_t>(eye_h - 1 - y) * eye_w;
      for (int x = 0; x < eye_w; ++x) out[x] = row[eye_w - 1 - x];
    }
  }
}

void layout_side_by_side_to_stack(const std::uint8_t* src, int src_width, int src_height,
                                  int src_stride, const stream_config& cfg,
                                  std::vector<std::uint8_t>& out_stack) {
  if (!src || cfg.eye_width <= 0 || cfg.eye_height <= 0) {
    throw exception(error::invalid_argument, "layout input invalid");
  }
  if (src_width < cfg.eye_width * 2) {
    throw exception(error::invalid_argument, "raw width too small for two eyes");
  }
  if (src_height < cfg.eye_height) {
    throw exception(error::invalid_argument, "raw height too small");
  }
  if (src_stride < src_width) {
    throw exception(error::invalid_argument, "stride too small");
  }

  const int eye_w = cfg.eye_width;
  const int eye_h = cfg.eye_height;
  out_stack.resize(static_cast<std::size_t>(eye_w) * eye_h * 2);

  int left_half = 0;
  int right_half = 1;
  bool left_rot = cfg.left_rotate_180;
  bool right_rot = cfg.right_rotate_180;
  if (cfg.swap_lr) {
    std::swap(left_half, right_half);
    std::swap(left_rot, right_rot);
  }

  copy_eye(src, src_stride, left_half, eye_w, eye_h, left_rot, out_stack.data());
  copy_eye(src, src_stride, right_half, eye_w, eye_h, right_rot,
           out_stack.data() + static_cast<std::size_t>(eye_w) * eye_h);
}

}  // namespace wwc
