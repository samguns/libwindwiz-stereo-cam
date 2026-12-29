// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "windwiz_cam/windwiz_cam.hpp"

namespace wwc {

enum class sgbm_mode {
  sgbm_3way = 0,
  sgbm = 1,
  hh4 = 2,
};

struct sgbm_params {
  int min_disparity = 0;
  int num_disparities = 64;   // must be > 0 and divisible by 16 (64 covers 0.29 m..inf on 640x400)
  int block_size = 7;         // odd >= 1
  int p1 = 1176;              // 8 * 3 * 7^2
  int p2 = 4704;              // 32 * 3 * 7^2
  int disp12_max_diff = 4;
  int pre_filter_cap = 51;
  int uniqueness_ratio = 10;
  int speckle_window_size = 100;
  int speckle_range = 1;
  sgbm_mode mode = sgbm_mode::sgbm_3way;
  int downscale = 1;          // 1 = full resolution, 2 = half-res SGBM (4-5x faster)
};

struct wls_params {
  bool enabled = false;
  double lambda = 1000.0;
  double sigma_color = 0.5;
  int discontinuity_radius = 5;
};

struct threshold_filter_params {
  bool enabled = false;
  float min_m = 0.2f;
  float max_m = 10.0f;
};

struct spatial_filter_params {
  bool enabled = false;
  float alpha = 0.5f;     // [0.05, 1.0], lower = stronger smoothing
  float delta_m = 0.10f;  // edge preservation threshold (meters)
  int iterations = 2;     // [1, 5]
};

struct temporal_filter_params {
  bool enabled = false;
  float alpha = 0.4f;     // [0.05, 1.0], weight of current frame
  float delta_m = 0.10f;  // motion/edge snap threshold (meters)
  int persistence = 3;    // [0, 8] frames to hold last valid depth on dropout
};

enum class hole_filling_mode {
  none = 0,
  nearest_left = 1,
  farthest_around = 2,
  nearest_around = 3,
};

struct hole_filling_params {
  bool enabled = false;
  hole_filling_mode mode = hole_filling_mode::farthest_around;
};

struct postprocess_config {
  threshold_filter_params threshold;
  spatial_filter_params spatial;
  temporal_filter_params temporal;
  hole_filling_params hole_filling;
};

struct depth_config {
  sgbm_params sgbm;
  wls_params wls;
  postprocess_config postprocess;
  int num_threads = 0;  // 0 = OpenCV default
};

enum class depth_preset {
  default_preset = 0,
  high_accuracy = 1,
  high_density = 2,
  fast = 3,
};

depth_config make_depth_preset(depth_preset preset) noexcept;
const char* depth_preset_name(depth_preset preset) noexcept;

// Zero-dependency JSON serialization for depth_config presets.
std::string serialize_depth_config_json(const depth_config& cfg);
depth_config parse_depth_config_json(const std::string& json_text);
bool save_depth_config_file(const std::string& path, const depth_config& cfg);
bool load_depth_config_file(const std::string& path, depth_config& out_cfg);

// Standalone metric depth post-processing filters (in-place on width*height float meters).
void apply_threshold_filter(float* depth_m, int width, int height,
                            const threshold_filter_params& p) noexcept;
void apply_spatial_filter(float* depth_m, int width, int height,
                          const spatial_filter_params& p) noexcept;
void apply_temporal_filter(float* depth_m, int width, int height,
                           const temporal_filter_params& p,
                           std::vector<float>& history,
                           std::vector<std::uint8_t>& persist);
void apply_hole_filling_filter(float* depth_m, int width, int height,
                               const hole_filling_params& p);

struct pointcloud_config {
  float closest_dist = 0.3f;
  float farthest_dist = 10.0f;
  float roi = 0.8f;       // centered fraction in (0, 1]
  int skip_point = 1;     // pixel stride >= 1
  bool enable_voxel = true;
  float voxel_size = 0.05f;
  int min_points = 3;
};

struct point3f {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
};

struct pointcloud {
  std::vector<point3f> points;
};

struct depth_frame {
  int width = 0;
  int height = 0;
  std::uint64_t sequence = 0;
  std::uint64_t timestamp_ns = 0;
  std::vector<std::uint8_t> rectified_stacked;  // width * (2 * height) mono8
  std::vector<float> disparity;                 // width * height (pixels, 0 = invalid)
  std::vector<float> depth_m;                   // width * height (meters, 0 = invalid)
};

struct camera_intrinsics {
  int width = 0;
  int height = 0;
  std::array<double, 9> K = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  std::vector<double> D;  // optional radtan distortion [k1, k2, p1, p2[, k3]]
};

struct rigid_transform {
  // Transforms a point from source frame to target frame: p_target = R * p_source + t
  std::array<double, 9> R = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  std::array<double, 3> t = {0, 0, 0};
};

struct aligned_depth {
  int width = 0;
  int height = 0;
  std::vector<float> depth_m;  // width * height (meters, 0 = invalid)
};

struct aligned_image {
  int width = 0;
  int height = 0;
  int channels = 0;
  std::vector<std::uint8_t> data;  // width * height * channels
};

class depth_processor {
 public:
  explicit depth_processor(const calibration_view& calib,
                           const depth_config& cfg = {});
  ~depth_processor();
  depth_processor(depth_processor&&) noexcept;
  depth_processor& operator=(depth_processor&&) noexcept;
  depth_processor(const depth_processor&) = delete;
  depth_processor& operator=(const depth_processor&) = delete;

  static bool has_wls_support() noexcept;

  void set_config(const depth_config& cfg);
  const depth_config& config() const noexcept;
  void reset_temporal_filter() noexcept;

  int eye_width() const noexcept;
  int eye_height() const noexcept;
  double baseline_m() const noexcept;
  double focal_length_px() const noexcept;

  // Process a stacked mono8 stereo frame (width x 2*height, left top, right bottom).
  depth_frame process(const video_frame& stacked_frame) const;
  depth_frame process(const std::uint8_t* stacked_mono8,
                      int width,
                      int stacked_height,
                      std::uint64_t sequence = 0,
                      std::uint64_t timestamp_ns = 0) const;

  // Generate 3D point cloud from a metric depth map (width x height, meters).
  // Optional T_w_cam0 transforms points from rectified cam0 frame to world frame.
  pointcloud compute_pointcloud(const depth_frame& df,
                                const pointcloud_config& cfg = {},
                                const rigid_transform* T_w_cam0 = nullptr) const;
  pointcloud compute_pointcloud(const float* depth_m,
                                int width,
                                int height,
                                const pointcloud_config& cfg = {},
                                const rigid_transform* T_w_cam0 = nullptr) const;

  // Project rectified depth into the target camera pixel grid. Each source pixel fills
  // the target pixels covered by its projected footprint, using nearest-depth z-buffering.
  // T_target_cam0 transforms points from rectified cam0 into target camera frame.
  aligned_depth align_depth_to_camera(const depth_frame& df,
                                      const camera_intrinsics& target,
                                      const rigid_transform& T_target_cam0) const;

  // Sample a target camera image onto the rectified depth pixel grid.
  // T_target_cam0 transforms points from rectified cam0 into target camera frame.
  aligned_image align_image_to_depth(const depth_frame& df,
                                     const std::uint8_t* target_image,
                                     int target_channels,
                                     const camera_intrinsics& target,
                                     const rigid_transform& T_target_cam0) const;

 private:
  struct impl;
  std::unique_ptr<impl> impl_;
};

}  // namespace wwc
