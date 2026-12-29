// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <vector>

#define CHECK(cond)                                                          \
  do {                                                                       \
    if (!(cond)) {                                                           \
      std::cerr << "FAIL [" << __LINE__ << "]: " << #cond << std::endl;      \
      std::exit(1);                                                          \
    }                                                                        \
  } while (0)

static void fill_eye(std::vector<std::uint8_t>& plane, int w, int h, int half, std::uint8_t base) {
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      plane[static_cast<std::size_t>(y) * (w * 2) + half * w + x] =
          static_cast<std::uint8_t>(base + (x + y) % 50);
    }
  }
}

int main() {
  constexpr int eye_w = 8;
  constexpr int eye_h = 6;
  constexpr int raw_w = eye_w * 2;
  constexpr int raw_h = eye_h + 1;  // footer row

  std::vector<std::uint8_t> raw(static_cast<std::size_t>(raw_w) * raw_h, 0);
  fill_eye(raw, eye_w, eye_h, 0, 10);
  fill_eye(raw, eye_w, eye_h, 1, 80);
  for (int x = 0; x < raw_w; ++x) raw[static_cast<std::size_t>(eye_h) * raw_w + x] = 255;

  wwc::stream_config cfg;
  cfg.eye_width = eye_w;
  cfg.eye_height = eye_h;
  cfg.left_rotate_180 = false;
  cfg.right_rotate_180 = true;
  cfg.swap_lr = false;

  std::vector<std::uint8_t> stack;
  wwc::layout_side_by_side_to_stack(raw.data(), raw_w, raw_h, raw_w, cfg, stack);
  CHECK(stack.size() == static_cast<std::size_t>(eye_w) * eye_h * 2);
  CHECK(stack[0] == raw[0]);

  const std::size_t right_off = static_cast<std::size_t>(eye_w) * eye_h;
  const std::uint8_t expected_right_tl =
      raw[static_cast<std::size_t>(eye_h - 1) * raw_w + eye_w + (eye_w - 1)];
  CHECK(stack[right_off] == expected_right_tl);

  for (auto v : stack) CHECK(v != 255);

  cfg.swap_lr = true;
  wwc::layout_side_by_side_to_stack(raw.data(), raw_w, raw_h, raw_w, cfg, stack);
  // swap moves physical-right (+ its rotate flag) into the left stack half
  const std::uint8_t expected_swapped_tl =
      raw[static_cast<std::size_t>(eye_h - 1) * raw_w + eye_w + (eye_w - 1)];
  CHECK(stack[0] == expected_swapped_tl);

  std::cout << "test_stereo_layout ok\n";
  return 0;
}
