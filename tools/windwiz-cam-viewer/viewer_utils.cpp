// SPDX-License-Identifier: Apache-2.0

#include "viewer_utils.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>

namespace wwc_viewer {
namespace {

inline float clamp01(float v) noexcept {
  return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

inline std::uint8_t to_u8(float v) noexcept {
  const float c = clamp01(v) * 255.0f;
  return static_cast<std::uint8_t>(c + 0.5f);
}

std::array<float, 16> mul4(const std::array<float, 16>& a,
                           const std::array<float, 16>& b) noexcept {
  std::array<float, 16> r{};
  for (int col = 0; col < 4; ++col) {
    for (int row = 0; row < 4; ++row) {
      float s = 0.0f;
      for (int k = 0; k < 4; ++k) {
        s += a[k * 4 + row] * b[col * 4 + k];
      }
      r[col * 4 + row] = s;
    }
  }
  return r;
}

}  // namespace

const char* depth_colormap_name(depth_colormap_mode mode) noexcept {
  switch (mode) {
    case depth_colormap_mode::turbo: return "Turbo";
    case depth_colormap_mode::jet: return "Jet";
    case depth_colormap_mode::grayscale: return "Grayscale";
    case depth_colormap_mode::hot: return "Hot";
    case depth_colormap_mode::cold: return "Cold";
  }
  return "Turbo";
}

rgb8 depth_colormap_turbo(float t) noexcept {
  // Smooth 5-stop near(red/yellow) -> mid(green/cyan) -> far(blue) colormap
  const float x = clamp01(t);
  const float r = clamp01(1.5f - std::abs(4.0f * x - 1.0f));
  const float g = clamp01(1.5f - std::abs(4.0f * x - 2.0f));
  const float b = clamp01(1.5f - std::abs(4.0f * x - 3.0f));
  return rgb8{to_u8(r), to_u8(g), to_u8(b)};
}

rgb8 depth_colormap(float t, depth_colormap_mode mode) noexcept {
  const float x = clamp01(t);
  switch (mode) {
    case depth_colormap_mode::turbo:
      return depth_colormap_turbo(x);
    case depth_colormap_mode::jet: {
      // Classic Jet: near = red, mid = green, far = dark blue
      const float inv = 1.0f - x;
      const float r = clamp01(1.5f - std::abs(4.0f * inv - 3.0f));
      const float g = clamp01(1.5f - std::abs(4.0f * inv - 2.0f));
      const float b = clamp01(1.5f - std::abs(4.0f * inv - 1.0f));
      return rgb8{to_u8(r), to_u8(g), to_u8(b)};
    }
    case depth_colormap_mode::grayscale: {
      // White-to-black (near = bright, far = dark, matching RealSense WhiteToBlack)
      const std::uint8_t v = to_u8(1.0f - x);
      return rgb8{v, v, v};
    }
    case depth_colormap_mode::hot: {
      // Near = bright white/yellow, mid = orange/red, far = dark red
      const float inv = 1.0f - x;
      const float r = clamp01(inv * 2.5f + 0.15f);
      const float g = clamp01((inv - 0.35f) * 2.0f);
      const float b = clamp01((inv - 0.70f) * 3.33f);
      return rgb8{to_u8(r), to_u8(g), to_u8(b)};
    }
    case depth_colormap_mode::cold: {
      // Near = bright cyan/white, mid = blue, far = deep navy
      const float inv = 1.0f - x;
      const float r = clamp01((inv - 0.65f) * 2.85f);
      const float g = clamp01((inv - 0.25f) * 1.45f);
      const float b = clamp01(inv * 1.4f + 0.2f);
      return rgb8{to_u8(r), to_u8(g), to_u8(b)};
    }
  }
  return depth_colormap_turbo(x);
}

void colorize_depth_rgb24(const float* depth_m, int width, int height,
                          float min_m, float max_m,
                          std::vector<std::uint8_t>& out_rgb24,
                          depth_colormap_mode mode) {
  const std::size_t n = static_cast<std::size_t>(width) * height;
  out_rgb24.resize(n * 3u);
  if (!depth_m || width <= 0 || height <= 0 || max_m <= min_m) {
    std::fill(out_rgb24.begin(), out_rgb24.end(), static_cast<std::uint8_t>(0));
    return;
  }

  rgb8 lut[256];
  for (int k = 0; k < 256; ++k) {
    lut[k] = depth_colormap(static_cast<float>(k) * (1.0f / 255.0f), mode);
  }
  const float scale = 255.0f / (max_m - min_m);
  std::uint8_t* dst = out_rgb24.data();
  for (std::size_t i = 0; i < n; ++i) {
    const float z = depth_m[i];
    if (z > 0.0f && std::isfinite(z)) {
      const float f = (z - min_m) * scale;
      const int idx = (f <= 0.0f) ? 0 : (f >= 255.0f ? 255 : static_cast<int>(f + 0.5f));
      const rgb8 c = lut[idx];
      dst[i * 3u + 0] = c.r;
      dst[i * 3u + 1] = c.g;
      dst[i * 3u + 2] = c.b;
    } else {
      dst[i * 3u + 0] = 0;
      dst[i * 3u + 1] = 0;
      dst[i * 3u + 2] = 0;
    }
  }
}

void mono8_to_rgb24(const std::uint8_t* mono, int width, int height,
                    std::vector<std::uint8_t>& out_rgb24) {
  const std::size_t n = static_cast<std::size_t>(width) * height;
  out_rgb24.resize(n * 3u);
  if (!mono) return;
  for (std::size_t i = 0; i < n; ++i) {
    const std::uint8_t v = mono[i];
    out_rgb24[i * 3u + 0] = v;
    out_rgb24[i * 3u + 1] = v;
    out_rgb24[i * 3u + 2] = v;
  }
}

void stacked_mono8_to_side_by_side_rgb24(const std::uint8_t* stacked, int eye_w, int eye_h,
                                         std::vector<std::uint8_t>& out_rgb24) {
  if (!stacked || eye_w <= 0 || eye_h <= 0) {
    out_rgb24.clear();
    return;
  }
  const int out_w = eye_w * 2;
  const std::size_t eye_bytes = static_cast<std::size_t>(eye_w) * static_cast<std::size_t>(eye_h);
  const std::uint8_t* left = stacked;
  const std::uint8_t* right = stacked + eye_bytes;
  out_rgb24.resize(static_cast<std::size_t>(out_w) * static_cast<std::size_t>(eye_h) * 3u);
  for (int y = 0; y < eye_h; ++y) {
    const std::uint8_t* lrow = left + static_cast<std::size_t>(y) * eye_w;
    const std::uint8_t* rrow = right + static_cast<std::size_t>(y) * eye_w;
    std::uint8_t* drow = out_rgb24.data() + static_cast<std::size_t>(y) * out_w * 3u;
    for (int x = 0; x < eye_w; ++x) {
      const std::uint8_t lv = lrow[x];
      drow[x * 3 + 0] = lv;
      drow[x * 3 + 1] = lv;
      drow[x * 3 + 2] = lv;
      const std::uint8_t rv = rrow[x];
      const int rx = eye_w + x;
      drow[rx * 3 + 0] = rv;
      drow[rx * 3 + 1] = rv;
      drow[rx * 3 + 2] = rv;
    }
    // Center divider between L and R
    drow[eye_w * 3 + 0] = 220;
    drow[eye_w * 3 + 1] = 60;
    drow[eye_w * 3 + 2] = 60;
  }
}

bool estimate_gray_world_wb(const std::uint8_t* rgb24, int width, int height,
                            float& out_r, float& out_g, float& out_b) noexcept {
  if (!rgb24 || width <= 0 || height <= 0) return false;
  const std::size_t n = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  double sr = 0.0, sg = 0.0, sb = 0.0;
  std::size_t count = 0;
  for (std::size_t i = 0; i < n; ++i) {
    const std::uint8_t r = rgb24[i * 3u + 0];
    const std::uint8_t g = rgb24[i * 3u + 1];
    const std::uint8_t b = rgb24[i * 3u + 2];
    if (r >= 250 && g >= 250 && b >= 250) continue;  // skip clipped highlights
    sr += r;
    sg += g;
    sb += b;
    ++count;
  }
  if (count == 0 || sr < 1.0 || sg < 1.0 || sb < 1.0) return false;
  auto clamp_gain = [](double v) -> float {
    return static_cast<float>(std::max(0.5, std::min(3.0, v)));
  };
  out_r = clamp_gain(sg / sr);
  out_g = 1.0f;
  out_b = clamp_gain(sg / sb);
  return true;
}

bool compute_depth_min_max(const float* depth_m, int width, int height,
                           float& out_min_m, float& out_max_m) noexcept {
  if (!depth_m || width <= 0 || height <= 0) return false;
  const std::size_t n = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  float mn = 1e30f;
  float mx = -1e30f;
  bool any = false;
  for (std::size_t i = 0; i < n; ++i) {
    const float z = depth_m[i];
    if (!std::isfinite(z) || z <= 0.0f || z > 15.0f) continue;
    if (z < mn) mn = z;
    if (z > mx) mx = z;
    any = true;
  }
  if (!any) return false;
  out_min_m = mn;
  out_max_m = mx;
  return true;
}

float sample_depth_at_uv(const float* depth_m, int width, int height,
                         float u, float v, int& out_x, int& out_y) noexcept {
  out_x = -1;
  out_y = -1;
  if (!depth_m || width <= 0 || height <= 0) return 0.0f;
  if (u < 0.0f || u >= 1.0f || v < 0.0f || v >= 1.0f) return 0.0f;
  out_x = std::min(width - 1, std::max(0, static_cast<int>(u * width)));
  out_y = std::min(height - 1, std::max(0, static_cast<int>(v * height)));
  const float z = depth_m[static_cast<std::size_t>(out_y) * width + out_x];
  return (std::isfinite(z) && z > 0.0f) ? z : 0.0f;
}

bool sample_mono_at_uv(const std::uint8_t* mono, int width, int height,
                       float u, float v, int& out_x, int& out_y,
                       std::uint8_t& out_val) noexcept {
  out_x = -1;
  out_y = -1;
  out_val = 0;
  if (!mono || width <= 0 || height <= 0) return false;
  if (u < 0.0f || u >= 1.0f || v < 0.0f || v >= 1.0f) return false;
  out_x = std::min(width - 1, std::max(0, static_cast<int>(u * width)));
  out_y = std::min(height - 1, std::max(0, static_cast<int>(v * height)));
  out_val = mono[static_cast<std::size_t>(out_y) * width + out_x];
  return true;
}

bool sample_rgb_at_uv(const std::uint8_t* rgb24, int width, int height,
                      float u, float v, int& out_x, int& out_y,
                      rgb8& out_val) noexcept {
  out_x = -1;
  out_y = -1;
  out_val = rgb8{};
  if (!rgb24 || width <= 0 || height <= 0) return false;
  if (u < 0.0f || u >= 1.0f || v < 0.0f || v >= 1.0f) return false;
  out_x = std::min(width - 1, std::max(0, static_cast<int>(u * width)));
  out_y = std::min(height - 1, std::max(0, static_cast<int>(v * height)));
  const std::size_t off = (static_cast<std::size_t>(out_y) * width + out_x) * 3u;
  out_val = rgb8{rgb24[off + 0], rgb24[off + 1], rgb24[off + 2]};
  return true;
}

grid_layout compute_grid_layout(int tile_count, float avail_w, float avail_h,
                                float gap) noexcept {
  grid_layout g{};
  const int n = std::max(1, tile_count);
  if (n == 1) {
    g.cols = 1;
    g.rows = 1;
  } else if (n == 2) {
    g.cols = (avail_w >= avail_h) ? 2 : 1;
    g.rows = (g.cols == 2) ? 1 : 2;
  } else if (n <= 4) {
    g.cols = 2;
    g.rows = 2;
  } else {
    g.cols = 3;
    g.rows = (n + 2) / 3;
  }
  const float w = std::max(100.0f, avail_w);
  const float h = std::max(100.0f, avail_h);
  g.tile_w = std::max(120.0f, (w - gap * static_cast<float>(g.cols - 1)) / static_cast<float>(g.cols));
  g.tile_h = std::max(120.0f, (h - gap * static_cast<float>(g.rows - 1)) / static_cast<float>(g.rows));
  return g;
}

void tile_view_state::reset() noexcept {
  zoom = 1.0f;
  pan_u = 0.0f;
  pan_v = 0.0f;
}

void tile_view_state::apply_zoom(float wheel_delta, float anchor_u, float anchor_v) noexcept {
  const float au = clamp01(anchor_u);
  const float av = clamp01(anchor_v);
  const float old_span = 1.0f / std::max(1.0f, zoom);
  const float img_u = pan_u + au * old_span;
  const float img_v = pan_v + av * old_span;

  zoom = std::max(1.0f, std::min(8.0f, zoom * std::pow(1.15f, wheel_delta)));
  const float new_span = 1.0f / zoom;
  pan_u = std::max(0.0f, std::min(1.0f - new_span, img_u - au * new_span));
  pan_v = std::max(0.0f, std::min(1.0f - new_span, img_v - av * new_span));
}

void tile_view_state::apply_pan(float du_screen, float dv_screen) noexcept {
  if (zoom <= 1.0f) {
    pan_u = 0.0f;
    pan_v = 0.0f;
    return;
  }
  const float span = 1.0f / zoom;
  pan_u = std::max(0.0f, std::min(1.0f - span, pan_u - du_screen * span));
  pan_v = std::max(0.0f, std::min(1.0f - span, pan_v - dv_screen * span));
}

void tile_view_state::uv_bounds(float& u0, float& v0, float& u1, float& v1) const noexcept {
  const float z = std::max(1.0f, zoom);
  const float span = 1.0f / z;
  u0 = std::max(0.0f, std::min(1.0f - span, pan_u));
  v0 = std::max(0.0f, std::min(1.0f - span, pan_v));
  u1 = u0 + span;
  v1 = v0 + span;
}

void tile_view_state::screen_to_image_uv(float su, float sv, float& iu, float& iv) const noexcept {
  float u0 = 0.0f, v0 = 0.0f, u1 = 1.0f, v1 = 1.0f;
  uv_bounds(u0, v0, u1, v1);
  iu = u0 + su * (u1 - u0);
  iv = v0 + sv * (v1 - v0);
}

void rate_tracker::record(double now_sec) {
  stamps_.push_back(now_sec);
  const double cutoff = now_sec - window_sec_;
  while (!stamps_.empty() && stamps_.front() < cutoff) {
    stamps_.pop_front();
  }
}

double rate_tracker::hz(double now_sec) const noexcept {
  if (stamps_.size() < 2u) return 0.0;
  const double cutoff = now_sec - window_sec_;
  if (stamps_.back() < cutoff) return 0.0;
  std::size_t count = 0;
  double first = stamps_.back();
  for (double t : stamps_) {
    if (t >= cutoff) {
      if (count == 0) first = t;
      ++count;
    }
  }
  if (count < 2u) return 0.0;
  const double dt = stamps_.back() - first;
  return (dt > 1e-6) ? (static_cast<double>(count - 1u) / dt) : 0.0;
}

std::string format_snapshot_prefix(const std::string& out_dir, std::time_t now) {
  std::tm tm_val{};
#ifdef _WIN32
  localtime_s(&tm_val, &now);
#else
  localtime_r(&now, &tm_val);
#endif
  char buf[80] = {};
  std::snprintf(buf, sizeof(buf), "windwiz_%04d%02d%02d_%02d%02d%02d",
                tm_val.tm_year + 1900, tm_val.tm_mon + 1, tm_val.tm_mday,
                tm_val.tm_hour, tm_val.tm_min, tm_val.tm_sec);
  if (out_dir.empty()) return std::string(buf);
  if (out_dir.back() == '/') return out_dir + buf;
  return out_dir + "/" + buf;
}

void draw_epipolar_lines_rgb24(std::uint8_t* rgb24, int width, int height,
                               int step_px) noexcept {
  if (!rgb24 || width <= 0 || height <= 0 || step_px <= 0) return;
  for (int y = step_px; y < height; y += step_px) {
    std::uint8_t* row = rgb24 + static_cast<std::size_t>(y) * width * 3u;
    for (int x = 0; x < width; ++x) {
      row[x * 3 + 0] = 0;
      row[x * 3 + 1] = 200;
      row[x * 3 + 2] = 60;
    }
  }
}

void orbit_camera::reset() noexcept {
  set_preset(camera_preset::pov);
}

void orbit_camera::set_preset(camera_preset preset) noexcept {
  switch (preset) {
    case camera_preset::pov:
      goal_yaw_rad = 0.0f;
      goal_pitch_rad = -0.18f;
      goal_distance = 2.8f;
      goal_target = {0.0f, 0.0f, 1.8f};
      break;
    case camera_preset::top:
      goal_yaw_rad = 0.0f;
      goal_pitch_rad = -1.42f;
      goal_distance = 4.0f;
      goal_target = {0.0f, 0.0f, 1.8f};
      break;
    case camera_preset::side:
      goal_yaw_rad = 1.5707963f;
      goal_pitch_rad = -0.08f;
      goal_distance = 3.2f;
      goal_target = {0.0f, 0.0f, 1.8f};
      break;
    case camera_preset::three_quarter:
      goal_yaw_rad = 0.55f;
      goal_pitch_rad = -0.40f;
      goal_distance = 3.2f;
      goal_target = {0.0f, 0.0f, 1.6f};
      break;
  }
  animating = true;
}

void orbit_camera::focus_on(const point3f& p) noexcept {
  goal_target = {p.x, p.y, p.z};
  goal_yaw_rad = yaw_rad;
  goal_pitch_rad = pitch_rad;
  goal_distance = std::max(0.5f, std::min(distance, 2.0f));
  animating = true;
}

void orbit_camera::orbit(float dx_px, float dy_px) noexcept {
  animating = false;
  yaw_rad -= dx_px * 0.0055f;
  pitch_rad = std::max(-1.50f, std::min(1.50f, pitch_rad - dy_px * 0.0055f));
  goal_yaw_rad = yaw_rad;
  goal_pitch_rad = pitch_rad;
  goal_distance = distance;
  goal_target = target;
}

void orbit_camera::pan(float dx_px, float dy_px) noexcept {
  animating = false;
  // Compute true camera screen-space Right and Up vectors so dragging moves the
  // 3D scene 1:1 under the cursor from any orbit angle (including top-down).
  const float cp = std::cos(pitch_rad);
  const float sp = std::sin(pitch_rad);
  const float cy = std::cos(yaw_rad);
  const float sy = std::sin(yaw_rad);

  // Forward (eye -> target) = (-cp*sy, -sp, cp*cy)
  const float fx = -cp * sy;
  const float fy = -sp;
  const float fz = cp * cy;

  // Right = normalize(F x (0, -1, 0)) = normalize(fz, 0, -fx)
  float rx = fz;
  float ry = 0.0f;
  float rz = -fx;
  const float rl = std::sqrt(rx * rx + rz * rz) + 1e-9f;
  rx /= rl; rz /= rl;

  // True screen-up = R x F
  const float ux = ry * fz - rz * fy;
  const float uy = rz * fx - rx * fz;
  const float uz = rx * fy - ry * fx;

  const float scale = distance * 0.0018f;
  // Dragging right (+dx) moves camera left => target shifts along -R.
  // Dragging down (+dy) moves camera up => target shifts along +U.
  target[0] += (-dx_px * rx + dy_px * ux) * scale;
  target[1] += (-dx_px * ry + dy_px * uy) * scale;
  target[2] += (-dx_px * rz + dy_px * uz) * scale;
  goal_target = target;
}

void orbit_camera::zoom(float wheel_delta) noexcept {
  const float base = animating ? goal_distance : distance;
  goal_distance = std::max(0.15f, std::min(25.0f, base * std::pow(0.86f, wheel_delta)));
  if (!animating) {
    goal_yaw_rad = yaw_rad;
    goal_pitch_rad = pitch_rad;
    goal_target = target;
  }
  animating = true;
}

bool orbit_camera::update(float dt_sec) noexcept {
  if (!animating) return false;
  const float a = 1.0f - std::exp(-std::max(0.001f, dt_sec) * 14.0f);
  yaw_rad += (goal_yaw_rad - yaw_rad) * a;
  pitch_rad += (goal_pitch_rad - pitch_rad) * a;
  distance += (goal_distance - distance) * a;
  for (int i = 0; i < 3; ++i) {
    target[i] += (goal_target[i] - target[i]) * a;
  }
  const float err = std::fabs(goal_yaw_rad - yaw_rad) +
                    std::fabs(goal_pitch_rad - pitch_rad) +
                    std::fabs(goal_distance - distance) +
                    std::fabs(goal_target[0] - target[0]) +
                    std::fabs(goal_target[1] - target[1]) +
                    std::fabs(goal_target[2] - target[2]);
  if (err < 1e-3f) {
    yaw_rad = goal_yaw_rad;
    pitch_rad = goal_pitch_rad;
    distance = goal_distance;
    target = goal_target;
    animating = false;
  }
  return animating;
}

std::array<float, 16> orbit_camera::view_proj_matrix(float aspect,
                                                     float fov_y_rad,
                                                     float z_near,
                                                     float z_far) const noexcept {
  const float cp = std::cos(pitch_rad);
  const float sp = std::sin(pitch_rad);
  const float cy = std::cos(yaw_rad);
  const float sy = std::sin(yaw_rad);

  const float ex = target[0] + distance * cp * sy;
  const float ey = target[1] + distance * sp;
  const float ez = target[2] - distance * cp * cy;

  // Forward (eye -> target)
  float fx = target[0] - ex;
  float fy = target[1] - ey;
  float fz = target[2] - ez;
  const float fl = std::sqrt(fx * fx + fy * fy + fz * fz) + 1e-9f;
  fx /= fl; fy /= fl; fz /= fl;

  // Camera up in OpenCV camera convention (-Y is up)
  const float ux0 = 0.0f, uy0 = -1.0f, uz0 = 0.0f;
  // Right = normalize(F x U0)
  float rx = fy * uz0 - fz * uy0;
  float ry = fz * ux0 - fx * uz0;
  float rz = fx * uy0 - fy * ux0;
  const float rl = std::sqrt(rx * rx + ry * ry + rz * rz) + 1e-9f;
  rx /= rl; ry /= rl; rz /= rl;

  // True up = R x F
  const float ux = ry * fz - rz * fy;
  const float uy = rz * fx - rx * fz;
  const float uz = rx * fy - ry * fx;

  std::array<float, 16> view = {
      rx,  ux,  -fx, 0.0f,
      ry,  uy,  -fy, 0.0f,
      rz,  uz,  -fz, 0.0f,
      -(rx * ex + ry * ey + rz * ez),
      -(ux * ex + uy * ey + uz * ez),
      (fx * ex + fy * ey + fz * ez),
      1.0f,
  };

  const float f = 1.0f / std::tan(fov_y_rad * 0.5f);
  const float a = std::max(0.1f, aspect);
  const float nf = 1.0f / (z_near - z_far);
  std::array<float, 16> proj = {
      f / a, 0.0f, 0.0f, 0.0f,
      0.0f,  f,    0.0f, 0.0f,
      0.0f,  0.0f, (z_far + z_near) * nf, -1.0f,
      0.0f,  0.0f, 2.0f * z_far * z_near * nf, 0.0f,
  };
  return mul4(proj, view);
}

void build_colored_pointcloud(const std::vector<point3f>& points,
                              cloud_color_mode mode,
                              depth_colormap_mode cmap_mode,
                              float min_m, float max_m,
                              const std::uint8_t* rect_left_mono8,
                              int rect_w, int rect_h,
                              float fx, float fy, float cx, float cy,
                              std::vector<colored_point3f>& out_vertices,
                              const std::uint8_t* aligned_rgb24) {
  out_vertices.resize(points.size());
  const float inv_span = (max_m > min_m) ? (1.0f / (max_m - min_m)) : 1.0f;
  const bool has_mono = (rect_left_mono8 != nullptr && rect_w > 0 && rect_h > 0 &&
                         fx > 1e-3f && fy > 1e-3f);
  const bool has_rgb = (aligned_rgb24 != nullptr && rect_w > 0 && rect_h > 0 &&
                        fx > 1e-3f && fy > 1e-3f);
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto& p = points[i];
    rgb8 c{210, 225, 240};
    if (mode == cloud_color_mode::depth_colormap) {
      c = depth_colormap((p.z - min_m) * inv_span, cmap_mode);
    } else if (mode == cloud_color_mode::left_mono_texture) {
      std::uint8_t g = 140;
      if (has_mono && p.z > 1e-4f) {
        const int u = static_cast<int>(std::lround(fx * (p.x / p.z) + cx));
        const int v = static_cast<int>(std::lround(fy * (p.y / p.z) + cy));
        if (u >= 0 && u < rect_w && v >= 0 && v < rect_h) {
          g = rect_left_mono8[static_cast<std::size_t>(v) * rect_w + u];
        }
      }
      c = rgb8{g, g, g};
    } else if (mode == cloud_color_mode::rgb_texture) {
      c = rgb8{140, 140, 140};
      if (has_rgb && p.z > 1e-4f) {
        const int u = static_cast<int>(std::lround(fx * (p.x / p.z) + cx));
        const int v = static_cast<int>(std::lround(fy * (p.y / p.z) + cy));
        if (u >= 0 && u < rect_w && v >= 0 && v < rect_h) {
          const std::size_t off = (static_cast<std::size_t>(v) * rect_w + u) * 3u;
          c = rgb8{aligned_rgb24[off + 0], aligned_rgb24[off + 1], aligned_rgb24[off + 2]};
          // If voxel averaging shifted centroid onto a 1-px hole, sample nearest valid neighbor.
          if (c.r == 0 && c.g == 0 && c.b == 0) {
            static constexpr int k_du[4] = {-1, 1, 0, 0};
            static constexpr int k_dv[4] = {0, 0, -1, 1};
            for (int nb = 0; nb < 4; ++nb) {
              const int nu = u + k_du[nb];
              const int nv = v + k_dv[nb];
              if (nu >= 0 && nu < rect_w && nv >= 0 && nv < rect_h) {
                const std::size_t noff = (static_cast<std::size_t>(nv) * rect_w + nu) * 3u;
                if (aligned_rgb24[noff] || aligned_rgb24[noff + 1] || aligned_rgb24[noff + 2]) {
                  c = rgb8{aligned_rgb24[noff], aligned_rgb24[noff + 1], aligned_rgb24[noff + 2]};
                  break;
                }
              }
            }
          }
        }
      }
    }
    out_vertices[i] = colored_point3f{p.x, p.y, p.z, c.r, c.g, c.b, 255};
  }
}

void build_depth_mesh(const float* depth_m, int width, int height,
                      cloud_color_mode mode,
                      depth_colormap_mode cmap_mode,
                      float cmap_min_m, float cmap_max_m,
                      float clip_min_m, float clip_max_m,
                      const std::uint8_t* rect_left_mono8,
                      const std::uint8_t* aligned_rgb24,
                      float fx, float fy, float cx, float cy,
                      int step,
                      std::vector<colored_point3f>& out_vertices,
                      std::vector<std::uint32_t>& out_indices) {
  out_vertices.clear();
  out_indices.clear();
  if (!depth_m || width <= 1 || height <= 1 || fx <= 1e-3f || fy <= 1e-3f) return;

  const int s = std::max(1, step);
  const int gw = (width + s - 1) / s;
  const int gh = (height + s - 1) / s;
  if (gw < 2 || gh < 2) return;

  const float inv_fx = 1.0f / fx;
  const float inv_fy = 1.0f / fy;
  const float inv_span = (cmap_max_m > cmap_min_m) ? (1.0f / (cmap_max_m - cmap_min_m)) : 1.0f;
  const float z_lo = std::max(0.05f, clip_min_m);
  const float z_hi = std::max(z_lo + 0.05f, clip_max_m);

  thread_local std::vector<std::int32_t> grid_vid;
  thread_local std::vector<float> grid_z;
  const std::size_t grid_n = static_cast<std::size_t>(gw) * gh;
  grid_vid.assign(grid_n, -1);
  grid_z.assign(grid_n, 0.0f);
  out_vertices.reserve(grid_n / 2u);

  for (int gy = 0; gy < gh; ++gy) {
    const int y = gy * s;
    for (int gx = 0; gx < gw; ++gx) {
      const int x = gx * s;
      const std::size_t idx = static_cast<std::size_t>(y) * width + x;
      const float z = depth_m[idx];
      if (!std::isfinite(z) || z < z_lo || z > z_hi) continue;

      rgb8 c{210, 225, 240};
      if (mode == cloud_color_mode::depth_colormap) {
        c = depth_colormap((z - cmap_min_m) * inv_span, cmap_mode);
      } else if (mode == cloud_color_mode::left_mono_texture) {
        const std::uint8_t g = rect_left_mono8 ? rect_left_mono8[idx] : 140;
        c = rgb8{g, g, g};
      } else if (mode == cloud_color_mode::rgb_texture) {
        if (aligned_rgb24) {
          const std::size_t off = idx * 3u;
          c = rgb8{aligned_rgb24[off + 0], aligned_rgb24[off + 1], aligned_rgb24[off + 2]};
          // Skip uncolored RGB-FOV border pixels so mesh doesn't show black fringes
          if (c.r == 0 && c.g == 0 && c.b == 0) continue;
        } else {
          c = rgb8{140, 140, 140};
        }
      }

      const float px = (static_cast<float>(x) - cx) * z * inv_fx;
      const float py = (static_cast<float>(y) - cy) * z * inv_fy;
      const std::size_t gidx = static_cast<std::size_t>(gy) * gw + gx;
      grid_vid[gidx] = static_cast<std::int32_t>(out_vertices.size());
      grid_z[gidx] = z;
      out_vertices.push_back(colored_point3f{px, py, z, c.r, c.g, c.b, 255});
    }
  }

  out_indices.reserve(out_vertices.size() * 6u);
  auto emit_tri = [&](std::size_t a, std::size_t b, std::size_t c_idx) {
    const std::int32_t va = grid_vid[a];
    const std::int32_t vb = grid_vid[b];
    const std::int32_t vc = grid_vid[c_idx];
    if (va < 0 || vb < 0 || vc < 0) return;
    const float za = grid_z[a], zb = grid_z[b], zc = grid_z[c_idx];
    const float zmin = std::min(za, std::min(zb, zc));
    const float zmax = std::max(za, std::max(zb, zc));
    const float max_dz = std::max(0.045f, 0.045f * zmin * static_cast<float>(s));
    if (zmax - zmin > max_dz) return;
    out_indices.push_back(static_cast<std::uint32_t>(va));
    out_indices.push_back(static_cast<std::uint32_t>(vb));
    out_indices.push_back(static_cast<std::uint32_t>(vc));
  };

  for (int gy = 0; gy + 1 < gh; ++gy) {
    const std::size_t row0 = static_cast<std::size_t>(gy) * gw;
    const std::size_t row1 = static_cast<std::size_t>(gy + 1) * gw;
    for (int gx = 0; gx + 1 < gw; ++gx) {
      const std::size_t tl = row0 + gx;
      const std::size_t tr = row0 + gx + 1;
      const std::size_t bl = row1 + gx;
      const std::size_t br = row1 + gx + 1;
      emit_tri(tl, bl, tr);
      emit_tri(tr, bl, br);
    }
  }
}

void build_floor_grid_lines(float half_extent_m, float step_m,
                            float y_level_m, float z_center_m,
                            std::vector<point3f>& out_lines) {
  out_lines.clear();
  if (half_extent_m <= 0.0f || step_m <= 1e-4f) return;
  const int n = static_cast<int>(std::floor(half_extent_m / step_m));
  const float ext = static_cast<float>(n) * step_m;
  const float z_min = z_center_m - ext;
  const float z_max = z_center_m + ext;
  out_lines.reserve(static_cast<std::size_t>(2 * n + 1) * 4u);
  for (int i = -n; i <= n; ++i) {
    const float offset = static_cast<float>(i) * step_m;
    // Line parallel to Z
    out_lines.push_back(point3f{offset, y_level_m, z_min});
    out_lines.push_back(point3f{offset, y_level_m, z_max});
    // Line parallel to X
    out_lines.push_back(point3f{-ext, y_level_m, z_center_m + offset});
    out_lines.push_back(point3f{ext, y_level_m, z_center_m + offset});
  }
}

void build_frustum_lines(float near_m, float far_m,
                         float hfov_rad, float vfov_rad,
                         std::vector<point3f>& out_lines) {
  out_lines.clear();
  if (far_m <= 0.0f || near_m < 0.0f || far_m <= near_m) return;
  const float tx = std::tan(0.5f * hfov_rad);
  const float ty = std::tan(0.5f * vfov_rad);
  const point3f orig{0.0f, 0.0f, 0.0f};
  const float nx = near_m * tx, ny = near_m * ty;
  const float fx = far_m * tx, fy = far_m * ty;
  const point3f n_tl{-nx, -ny, near_m}, n_tr{nx, -ny, near_m};
  const point3f n_br{nx, ny, near_m}, n_bl{-nx, ny, near_m};
  const point3f f_tl{-fx, -fy, far_m}, f_tr{fx, -fy, far_m};
  const point3f f_br{fx, fy, far_m}, f_bl{-fx, fy, far_m};

  auto seg = [&](const point3f& a, const point3f& b) {
    out_lines.push_back(a);
    out_lines.push_back(b);
  };
  // 4 rays from camera origin to far plane corners
  seg(orig, f_tl); seg(orig, f_tr); seg(orig, f_br); seg(orig, f_bl);
  // Far rectangle
  seg(f_tl, f_tr); seg(f_tr, f_br); seg(f_br, f_bl); seg(f_bl, f_tl);
  // Near rectangle (if near_m > 0)
  if (near_m > 1e-4f) {
    seg(n_tl, n_tr); seg(n_tr, n_br); seg(n_br, n_bl); seg(n_bl, n_tl);
  }
}

bool project_point_to_screen(const point3f& p,
                             const std::array<float, 16>& vp,
                             float vp_x, float vp_y, float vp_w, float vp_h,
                             float& out_sx, float& out_sy, float& out_ndc_z) noexcept {
  if (vp_w <= 0.0f || vp_h <= 0.0f) return false;
  const float cx = vp[0] * p.x + vp[4] * p.y + vp[8] * p.z + vp[12];
  const float cy = vp[1] * p.x + vp[5] * p.y + vp[9] * p.z + vp[13];
  const float cz = vp[2] * p.x + vp[6] * p.y + vp[10] * p.z + vp[14];
  const float cw = vp[3] * p.x + vp[7] * p.y + vp[11] * p.z + vp[15];
  if (cw <= 1e-6f) return false;
  const float inv_w = 1.0f / cw;
  const float ndc_x = cx * inv_w;
  const float ndc_y = cy * inv_w;
  const float ndc_z = cz * inv_w;
  if (ndc_z < -1.0f || ndc_z > 1.0f) return false;
  out_sx = vp_x + (ndc_x * 0.5f + 0.5f) * vp_w;
  out_sy = vp_y + (0.5f - ndc_y * 0.5f) * vp_h;
  out_ndc_z = ndc_z;
  return true;
}

bool pick_nearest_point_3d(const std::vector<point3f>& points,
                           const std::array<float, 16>& vp,
                           float vp_x, float vp_y, float vp_w, float vp_h,
                           float mouse_x, float mouse_y,
                           float max_radius_px,
                           std::size_t& out_index) noexcept {
  if (points.empty() || max_radius_px <= 0.0f) return false;
  const float max_r2 = max_radius_px * max_radius_px;
  bool found = false;
  float best_score = 1e30f;
  std::size_t best_idx = 0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    float sx = 0.0f, sy = 0.0f, ndc_z = 0.0f;
    if (!project_point_to_screen(points[i], vp, vp_x, vp_y, vp_w, vp_h, sx, sy, ndc_z)) {
      continue;
    }
    const float dx = sx - mouse_x;
    const float dy = sy - mouse_y;
    const float d2 = dx * dx + dy * dy;
    if (d2 <= max_r2) {
      // Favor tight screen distance, breaking close ties toward nearer depth
      const float score = d2 + 4.0f * (ndc_z + 1.0f);
      if (!found || score < best_score) {
        found = true;
        best_score = score;
        best_idx = i;
      }
    }
  }
  if (found) out_index = best_idx;
  return found;
}

float distance_3d(const point3f& a, const point3f& b) noexcept {
  const float dx = a.x - b.x;
  const float dy = a.y - b.y;
  const float dz = a.z - b.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

bool write_pgm(const std::string& path, const std::uint8_t* mono, int w, int h) {
  if (!mono || w <= 0 || h <= 0) return false;
  std::ofstream out(path, std::ios::binary);
  if (!out) return false;
  out << "P5\n" << w << " " << h << "\n255\n";
  out.write(reinterpret_cast<const char*>(mono), static_cast<std::streamsize>(w) * h);
  return static_cast<bool>(out);
}

bool write_ppm(const std::string& path, const std::uint8_t* rgb24, int w, int h) {
  if (!rgb24 || w <= 0 || h <= 0) return false;
  std::ofstream out(path, std::ios::binary);
  if (!out) return false;
  out << "P6\n" << w << " " << h << "\n255\n";
  out.write(reinterpret_cast<const char*>(rgb24), static_cast<std::streamsize>(w) * h * 3);
  return static_cast<bool>(out);
}

bool write_ply(const std::string& path, const std::vector<point3f>& points) {
  std::ofstream out(path);
  if (!out) return false;
  out << "ply\nformat ascii 1.0\n"
      << "element vertex " << points.size() << "\n"
      << "property float x\nproperty float y\nproperty float z\n"
      << "end_header\n";
  for (const auto& p : points) {
    out << p.x << " " << p.y << " " << p.z << "\n";
  }
  return static_cast<bool>(out);
}

void generate_demo_stereo(int eye_w, int eye_h, double t_sec,
                          std::vector<std::uint8_t>& out_stacked_mono8) {
  out_stacked_mono8.resize(static_cast<std::size_t>(eye_w) * eye_h * 2u);
  const int phase = static_cast<int>(t_sec * 40.0);
  for (int y = 0; y < eye_h; ++y) {
    for (int x = 0; x < eye_w; ++x) {
      const auto v = static_cast<std::uint8_t>(((x + phase) ^ (y + phase)) & 0xFF);
      out_stacked_mono8[static_cast<std::size_t>(y) * eye_w + x] = v;
      const int xr = (x + 16) % eye_w;
      const auto vr = static_cast<std::uint8_t>(((xr + phase) ^ (y + phase)) & 0xFF);
      out_stacked_mono8[static_cast<std::size_t>(y + eye_h) * eye_w + x] = vr;
    }
  }
}

void generate_demo_rgb(int w, int h, double t_sec,
                       std::vector<std::uint8_t>& out_rgb24) {
  out_rgb24.resize(static_cast<std::size_t>(w) * h * 3u);
  const float p = static_cast<float>(std::sin(t_sec) * 0.5 + 0.5);
  for (int y = 0; y < h; ++y) {
    const float fy = static_cast<float>(y) / static_cast<float>(std::max(1, h - 1));
    for (int x = 0; x < w; ++x) {
      const float fx = static_cast<float>(x) / static_cast<float>(std::max(1, w - 1));
      const std::size_t off = (static_cast<std::size_t>(y) * w + x) * 3u;
      out_rgb24[off + 0] = to_u8(fx);
      out_rgb24[off + 1] = to_u8(fy);
      out_rgb24[off + 2] = to_u8(p);
    }
  }
}

void generate_demo_depth_and_cloud(int w, int h, double t_sec,
                                   std::vector<float>& out_depth_m,
                                   std::vector<point3f>& out_cloud) {
  out_depth_m.resize(static_cast<std::size_t>(w) * h);
  out_cloud.clear();
  out_cloud.reserve(static_cast<std::size_t>(w * h) / 16u);
  const float cx = w * 0.5f;
  const float cy = h * 0.5f;
  const float fx = 320.0f;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const float nx = (x - cx) / fx;
      const float ny = (y - cy) / fx;
      const float z = 1.8f + 0.45f * std::sin(nx * 3.0f + static_cast<float>(t_sec)) *
                                 std::cos(ny * 3.0f);
      out_depth_m[static_cast<std::size_t>(y) * w + x] = z;
      if ((x & 3) == 0 && (y & 3) == 0) {
        out_cloud.push_back(point3f{nx * z, ny * z, z});
      }
    }
  }
}

}  // namespace wwc_viewer
