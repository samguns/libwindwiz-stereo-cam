// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "calibration_modal.hpp"
#include "gl_texture.hpp"
#include "stream_controller.hpp"
#include "viewer_utils.hpp"
#include "viewport_2d.hpp"

#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace wwc_viewer {

// One source in the viewer, corresponding to one device panel in RealSense Viewer.
// Each source owns its camera, stream settings, frames, and textures, so several
// WindWiz cameras can stream at the same time.
struct viewer_source {
  int id = 0;
  std::unique_ptr<stream_controller> controller;

  wwc::stream_config stereo_cfg;
  wwc::rgb_config rgb_cfg;
  wwc::imu_config imu_cfg;

#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
  wwc::depth_config depth_cfg;
  wwc::pointcloud_config pc_cfg;
  int depth_preset_idx = 3;
  char preset_path_buf[512] = "./windwiz_depth_preset.json";
  std::string preset_msg;
#endif
  float depth_vis_min = 0.3f;
  float depth_vis_max = 6.0f;
  bool depth_auto_range = false;
  float depth_cur_min = 0.0f;
  float depth_cur_max = 0.0f;
  int cmap_idx = 0;
  bool epipolar_lines = true;
  int stereo_res_idx = 0;
  int rgb_res_idx = 0;
  int cloud_color_idx = 0;
  bool cloud_frozen = false;
  int stereo_exp = 200;
  int stereo_gain = 2;
  int rgb_exp = 500;
  int rgb_gain = 4;
  int maximized_tile = -1;
  bool auto_wb_pending = true;
  rgb_align_params align_params;
  tile_view_state tile_views[k_tile_count];
  char profile_buf[512] = {};
  char session_buf[512] = "./windwiz_session.wwc";
  calib_modal_state calib_modal;
  std::string snap_msg;

  gl_texture stereo_tex, rect_tex, rgb_tex, depth_tex;
  std::vector<std::uint8_t> stereo_mono, stereo_rgb24, rect_mono, rect_rgb24, rgb_rgb24, depth_rgb24;
  std::vector<std::uint8_t> aligned_rgb, frozen_aligned_rgb;
  std::vector<float> depth_m, frozen_depth_m;
  int frozen_dw = 0, frozen_dh = 0;
  std::vector<point3f> cloud, frozen_cloud;
  std::vector<std::uint8_t> frozen_rect_left;
  int frozen_eye_w = 0, frozen_eye_h = 0;
  std::vector<colored_point3f> cloud_vertices;
  std::vector<std::uint32_t> cloud_indices;
  int sw = 0, sh = 0, rect_w = 0, rect_h = 0, rw = 0, rh = 0, dw = 0, dh = 0, aw = 0, ah = 0;

  std::uint64_t gen_stereo = 0, gen_rgb = 0, gen_depth = 0, gen_aligned = 0, gen_rect = 0;
  int last_cmap_idx = -1;
  float last_vis_min = -1.0f, last_vis_max = -1.0f;
  bool last_epipolar = false;
  int last_cloud_color_idx = -1;
  bool last_cloud_frozen = true;
  bool last_render_3d_mesh = false;
  bool stereo_tex_dirty = false;
  bool rgb_tex_dirty = false;
  bool depth_tex_dirty = false;
  bool rect_tex_dirty = false;
  bool vbo_dirty = true;

  imu_history imu_hist;
  stream_metrics st_m;
  stream_metrics rgb_m;
  stream_metrics dp_m;
  double imu_hz = 0.0;

  std::string label() const {
    if (controller->is_playback_open()) return "Recorded Sequence";
    const auto& d = controller->bound_device();
    const std::string serial = d.product_serial.empty() ? d.serial : d.product_serial;
    if (serial.empty()) return "WindWiz Stereo Camera";
    return serial;
  }
};

}  // namespace wwc_viewer
