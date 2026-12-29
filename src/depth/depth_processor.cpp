// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/depth.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <unordered_map>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#ifdef WINDWIZ_CAM_HAVE_OPENCV_XIMGPROC
#include <opencv2/ximgproc/disparity_filter.hpp>
#endif

namespace wwc {

namespace {

int to_cv_sgbm_mode(sgbm_mode mode) {
  switch (mode) {
    case sgbm_mode::sgbm_3way:
      return cv::StereoSGBM::MODE_SGBM_3WAY;
    case sgbm_mode::sgbm:
      return cv::StereoSGBM::MODE_SGBM;
    case sgbm_mode::hh4:
      return cv::StereoSGBM::MODE_HH4;
  }
  return cv::StereoSGBM::MODE_SGBM_3WAY;
}

void validate_calibration(const calibration_view& calib) {
  if (calib.width <= 0 || calib.height <= 0) {
    throw exception(error::profile_mismatch,
                    "calibration_view has non-positive dimensions");
  }
  if (calib.eyes.size() < 2) {
    throw exception(error::profile_mismatch,
                    "calibration_view requires at least 2 eyes for stereo depth");
  }
  for (std::size_t i = 0; i < 2; ++i) {
    const auto& eye = calib.eyes[i];
    if (eye.K.size() != 9 || eye.R.size() != 9 || eye.P.size() != 12) {
      throw exception(error::profile_mismatch,
                      "calibration_view eye missing 3x3 K/R or 3x4 P matrix");
    }
  }
}

void validate_sgbm(const sgbm_params& p) {
  if (p.num_disparities <= 0 || (p.num_disparities % 16) != 0) {
    throw exception(error::invalid_argument,
                    "sgbm.num_disparities must be > 0 and divisible by 16");
  }
  if (p.block_size < 1 || (p.block_size % 2) == 0) {
    throw exception(error::invalid_argument,
                    "sgbm.block_size must be a positive odd integer");
  }
  if (p.p1 < 0 || p.p2 < p.p1) {
    throw exception(error::invalid_argument,
                    "sgbm.p2 must be >= sgbm.p1 >= 0");
  }
}

void validate_target_camera(const camera_intrinsics& target) {
  if (target.width <= 0 || target.height <= 0) {
    throw exception(error::invalid_argument,
                    "target camera dimensions must be positive");
  }
  if (target.K[0] <= 0.0 || target.K[4] <= 0.0) {
    throw exception(error::invalid_argument,
                    "target camera focal lengths fx, fy must be positive");
  }
}

struct voxel_key {
  std::int32_t x;
  std::int32_t y;
  std::int32_t z;
  bool operator==(const voxel_key& o) const noexcept {
    return x == o.x && y == o.y && z == o.z;
  }
};

struct voxel_key_hash {
  std::size_t operator()(const voxel_key& k) const noexcept {
    std::uint64_t h = static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.x));
    h = (h * 0x9e3779b97f4a7c15ULL) ^ static_cast<std::uint32_t>(k.y);
    h = (h * 0x9e3779b97f4a7c15ULL) ^ static_cast<std::uint32_t>(k.z);
    return static_cast<std::size_t>(h ^ (h >> 33));
  }
};

struct voxel_accum {
  double sx = 0.0;
  double sy = 0.0;
  double sz = 0.0;
  int count = 0;
};

}  // namespace

struct depth_processor::impl {
  int width = 0;
  int height = 0;
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  double baseline = 0.0;
  double fx_baseline = 0.0;

  cv::Mat map1_l, map2_l;
  cv::Mat map1_r, map2_r;
  std::vector<float> ray_x;
  std::vector<float> ray_y;

  depth_config cfg;
  mutable std::vector<float> temporal_history;
  mutable std::vector<std::uint8_t> temporal_persist;
  cv::Ptr<cv::StereoSGBM> left_matcher;
#ifdef WINDWIZ_CAM_HAVE_OPENCV_XIMGPROC
  cv::Ptr<cv::StereoMatcher> right_matcher;
  cv::Ptr<cv::ximgproc::DisparityWLSFilter> wls_filter;
#endif

  void rebuild_matchers(const depth_config& new_cfg) {
    validate_sgbm(new_cfg.sgbm);
    if (new_cfg.wls.enabled && !depth_processor::has_wls_support()) {
      throw exception(
          error::invalid_argument,
          "WLS post-filter requested, but windwiz_cam_depth was built without OpenCV ximgproc");
    }
    if (new_cfg.num_threads > 0) {
      cv::setNumThreads(new_cfg.num_threads);
    } else {
      // Cap default OpenCV pool at 4 threads to avoid big.LITTLE straggler stalls on ARM64 SoCs.
      cv::setNumThreads(std::max(1, std::min(4, cv::getNumberOfCPUs())));
    }

    const auto& s = new_cfg.sgbm;
    const int ds = (s.downscale >= 2) ? 2 : 1;
    const int eff_nd = (ds == 2) ? std::max(16, ((s.num_disparities / 2) / 16) * 16) : s.num_disparities;
    const int eff_bs = (ds == 2) ? std::max(3, ((s.block_size / 2) | 1)) : s.block_size;
    const int eff_p1 = (ds == 2) ? (8 * 3 * eff_bs * eff_bs) : s.p1;
    const int eff_p2 = (ds == 2) ? (32 * 3 * eff_bs * eff_bs) : s.p2;
    const int eff_sp = (ds == 2) ? (s.speckle_window_size / 4) : s.speckle_window_size;

    left_matcher = cv::StereoSGBM::create(
        s.min_disparity / ds, eff_nd, eff_bs, eff_p1, eff_p2,
        s.disp12_max_diff, s.pre_filter_cap, s.uniqueness_ratio,
        eff_sp, s.speckle_range, to_cv_sgbm_mode(s.mode));

#ifdef WINDWIZ_CAM_HAVE_OPENCV_XIMGPROC
    if (new_cfg.wls.enabled) {
      wls_filter = cv::ximgproc::createDisparityWLSFilter(left_matcher);
      wls_filter->setLambda(new_cfg.wls.lambda);
      wls_filter->setSigmaColor(new_cfg.wls.sigma_color);
      wls_filter->setDepthDiscontinuityRadius(new_cfg.wls.discontinuity_radius);
      right_matcher = cv::ximgproc::createRightMatcher(left_matcher);
    } else {
      wls_filter.release();
      right_matcher.release();
    }
#endif
    cfg = new_cfg;
  }
};

bool depth_processor::has_wls_support() noexcept {
#ifdef WINDWIZ_CAM_HAVE_OPENCV_XIMGPROC
  return true;
#else
  return false;
#endif
}

depth_processor::depth_processor(const calibration_view& calib,
                                 const depth_config& cfg)
    : impl_(std::make_unique<impl>()) {
  validate_calibration(calib);

  impl_->width = calib.width;
  impl_->height = calib.height;

  const auto& e0 = calib.eyes[0];
  const auto& e1 = calib.eyes[1];

  impl_->fx = e0.P[0];
  impl_->fy = e0.P[5];
  impl_->cx = e0.P[2];
  impl_->cy = e0.P[6];

  if (impl_->fx <= 0.0 || impl_->fy <= 0.0) {
    throw exception(error::profile_mismatch,
                    "rectified P0 focal lengths fx, fy must be positive");
  }
  if (e1.P[0] <= 0.0) {
    throw exception(error::profile_mismatch,
                    "rectified P1 focal length must be positive");
  }
  // Standard stereo P1[3] = -fx * B (meters)
  impl_->baseline = std::abs(e1.P[3] / e1.P[0]);
  if (impl_->baseline <= 1e-9) {
    throw exception(error::profile_mismatch,
                    "stereo baseline derived from P1[3]/P1[0] is zero");
  }
  impl_->fx_baseline = impl_->fx * impl_->baseline;

  const cv::Size img_size(impl_->width, impl_->height);
  cv::Mat K0(3, 3, CV_64F, const_cast<double*>(e0.K.data()));
  cv::Mat R0(3, 3, CV_64F, const_cast<double*>(e0.R.data()));
  cv::Mat P0(3, 4, CV_64F, const_cast<double*>(e0.P.data()));
  cv::Mat D0 = e0.D.empty()
                   ? cv::Mat::zeros(1, 5, CV_64F)
                   : cv::Mat(1, static_cast<int>(e0.D.size()), CV_64F,
                             const_cast<double*>(e0.D.data()));

  cv::Mat K1(3, 3, CV_64F, const_cast<double*>(e1.K.data()));
  cv::Mat R1(3, 3, CV_64F, const_cast<double*>(e1.R.data()));
  cv::Mat P1(3, 4, CV_64F, const_cast<double*>(e1.P.data()));
  cv::Mat D1 = e1.D.empty()
                   ? cv::Mat::zeros(1, 5, CV_64F)
                   : cv::Mat(1, static_cast<int>(e1.D.size()), CV_64F,
                             const_cast<double*>(e1.D.data()));

  auto init_eye_map = [&](const eye_calibration& eye, const cv::Mat& K, const cv::Mat& D,
                          const cv::Mat& R, const cv::Mat& P, cv::Mat& m1, cv::Mat& m2) {
    const bool is_fisheye =
        (eye.distortion_model == "equidistant" || eye.distortion_model == "fisheye");
    if (is_fisheye && eye.D.size() == 4) {
      cv::fisheye::initUndistortRectifyMap(K, D, R, P, img_size, CV_16SC2, m1, m2);
    } else {
      cv::initUndistortRectifyMap(K, D, R, P, img_size, CV_16SC2, m1, m2);
    }
  };
  init_eye_map(e0, K0, D0, R0, P0, impl_->map1_l, impl_->map2_l);
  init_eye_map(e1, K1, D1, R1, P1, impl_->map1_r, impl_->map2_r);

  impl_->ray_x.resize(static_cast<std::size_t>(impl_->width));
  for (int u = 0; u < impl_->width; ++u) {
    impl_->ray_x[static_cast<std::size_t>(u)] =
        static_cast<float>((static_cast<double>(u) - impl_->cx) / impl_->fx);
  }
  impl_->ray_y.resize(static_cast<std::size_t>(impl_->height));
  for (int v = 0; v < impl_->height; ++v) {
    impl_->ray_y[static_cast<std::size_t>(v)] =
        static_cast<float>((static_cast<double>(v) - impl_->cy) / impl_->fy);
  }

  impl_->rebuild_matchers(cfg);
}

depth_processor::~depth_processor() = default;
depth_processor::depth_processor(depth_processor&&) noexcept = default;
depth_processor& depth_processor::operator=(depth_processor&&) noexcept = default;

void depth_processor::set_config(const depth_config& cfg) {
  impl_->rebuild_matchers(cfg);
}

const depth_config& depth_processor::config() const noexcept {
  return impl_->cfg;
}

void depth_processor::reset_temporal_filter() noexcept {
  impl_->temporal_history.clear();
  impl_->temporal_persist.clear();
}

int depth_processor::eye_width() const noexcept { return impl_->width; }
int depth_processor::eye_height() const noexcept { return impl_->height; }
double depth_processor::baseline_m() const noexcept { return impl_->baseline; }
double depth_processor::focal_length_px() const noexcept { return impl_->fx; }

depth_frame depth_processor::process(const video_frame& stacked_frame) const {
  return process(stacked_frame.data, stacked_frame.width, stacked_frame.height,
                 stacked_frame.sequence, stacked_frame.timestamp_ns);
}

depth_frame depth_processor::process(const std::uint8_t* stacked_mono8,
                                     int width,
                                     int stacked_height,
                                     std::uint64_t sequence,
                                     std::uint64_t timestamp_ns) const {
  if (!stacked_mono8) {
    throw exception(error::invalid_argument, "stacked_mono8 pointer is null");
  }
  if (width != impl_->width || stacked_height != impl_->height * 2) {
    throw exception(error::invalid_argument,
                    "stacked stereo frame dimensions do not match calibration");
  }

  const int w = impl_->width;
  const int h = impl_->height;
  const std::size_t eye_bytes = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);

  const cv::Mat raw_l(h, w, CV_8UC1, const_cast<std::uint8_t*>(stacked_mono8));
  const cv::Mat raw_r(h, w, CV_8UC1,
                      const_cast<std::uint8_t*>(stacked_mono8 + eye_bytes));

  depth_frame out;
  out.width = w;
  out.height = h;
  out.sequence = sequence;
  out.timestamp_ns = timestamp_ns;
  out.rectified_stacked.resize(eye_bytes * 2);

  cv::Mat rect_l(h, w, CV_8UC1, out.rectified_stacked.data());
  cv::Mat rect_r(h, w, CV_8UC1, out.rectified_stacked.data() + eye_bytes);

  cv::remap(raw_l, rect_l, impl_->map1_l, impl_->map2_l, cv::INTER_LINEAR);
  cv::remap(raw_r, rect_r, impl_->map1_r, impl_->map2_r, cv::INTER_LINEAR);

  cv::Mat disp_16s;
  const int ds = (impl_->cfg.sgbm.downscale >= 2 && w >= 64 && h >= 64) ? 2 : 1;
  if (ds == 2) {
    cv::Mat rect_l_s, rect_r_s;
    cv::resize(rect_l, rect_l_s, cv::Size(w / 2, h / 2), 0.0, 0.0, cv::INTER_AREA);
    cv::resize(rect_r, rect_r_s, cv::Size(w / 2, h / 2), 0.0, 0.0, cv::INTER_AREA);
    impl_->left_matcher->compute(rect_l_s, rect_r_s, disp_16s);
#ifdef WINDWIZ_CAM_HAVE_OPENCV_XIMGPROC
    if (impl_->cfg.wls.enabled && impl_->wls_filter && impl_->right_matcher) {
      cv::Mat disp_r_16s, filtered;
      impl_->right_matcher->compute(rect_r_s, rect_l_s, disp_r_16s);
      impl_->wls_filter->filter(disp_16s, rect_l_s, filtered, disp_r_16s);
      disp_16s = filtered;
    }
#endif
  } else {
    impl_->left_matcher->compute(rect_l, rect_r, disp_16s);
#ifdef WINDWIZ_CAM_HAVE_OPENCV_XIMGPROC
    if (impl_->cfg.wls.enabled && impl_->wls_filter && impl_->right_matcher) {
      cv::Mat disp_r_16s, filtered;
      impl_->right_matcher->compute(rect_r, rect_l, disp_r_16s);
      impl_->wls_filter->filter(disp_16s, rect_l, filtered, disp_r_16s);
      disp_16s = filtered;
    }
#endif
  }

  out.disparity.resize(eye_bytes);
  out.depth_m.resize(eye_bytes);

  const float fB = static_cast<float>(impl_->fx_baseline);
  if (ds == 2) {
    const int hw = disp_16s.cols;
    const int hh = disp_16s.rows;
    const float disp_scale = 2.0f / 16.0f;  // half-res disparity -> full-res pixels
    for (int v = 0; v < h; ++v) {
      const int sv = std::min(hh - 1, v >> 1);
      const std::int16_t* srow = disp_16s.ptr<std::int16_t>(sv);
      float* disp_out = out.disparity.data() + static_cast<std::size_t>(v) * w;
      float* depth_out = out.depth_m.data() + static_cast<std::size_t>(v) * w;
      for (int u = 0; u < w; ++u) {
        const std::int16_t raw_d = srow[std::min(hw - 1, u >> 1)];
        if (raw_d > 0) {
          const float d = static_cast<float>(raw_d) * disp_scale;
          disp_out[u] = d;
          depth_out[u] = fB / d;
        } else {
          disp_out[u] = 0.0f;
          depth_out[u] = 0.0f;
        }
      }
    }
  } else {
    for (int v = 0; v < h; ++v) {
      const std::int16_t* row = disp_16s.ptr<std::int16_t>(v);
      float* disp_out = out.disparity.data() + static_cast<std::size_t>(v) * w;
      float* depth_out = out.depth_m.data() + static_cast<std::size_t>(v) * w;
      for (int u = 0; u < w; ++u) {
        const std::int16_t raw_d = row[u];
        if (raw_d > 0) {
          const float d = static_cast<float>(raw_d) * (1.0f / 16.0f);
          disp_out[u] = d;
          depth_out[u] = fB / d;
        } else {
          disp_out[u] = 0.0f;
          depth_out[u] = 0.0f;
        }
      }
    }
  }

  // Apply optional chainable post-processing filters in RealSense order:
  // Threshold -> Spatial -> Temporal -> Hole Filling.
  const auto& pp = impl_->cfg.postprocess;
  if (pp.threshold.enabled) {
    apply_threshold_filter(out.depth_m.data(), w, h, pp.threshold);
  }
  if (pp.spatial.enabled) {
    apply_spatial_filter(out.depth_m.data(), w, h, pp.spatial);
  }
  if (pp.temporal.enabled) {
    apply_temporal_filter(out.depth_m.data(), w, h, pp.temporal,
                          impl_->temporal_history, impl_->temporal_persist);
  }
  if (pp.hole_filling.enabled) {
    apply_hole_filling_filter(out.depth_m.data(), w, h, pp.hole_filling);
  }
  return out;
}

pointcloud depth_processor::compute_pointcloud(
    const depth_frame& df,
    const pointcloud_config& cfg,
    const rigid_transform* T_w_cam0) const {
  return compute_pointcloud(df.depth_m.data(), df.width, df.height, cfg, T_w_cam0);
}

pointcloud depth_processor::compute_pointcloud(
    const float* depth_m,
    int width,
    int height,
    const pointcloud_config& cfg,
    const rigid_transform* T_w_cam0) const {
  if (!depth_m) {
    throw exception(error::invalid_argument, "depth_m pointer is null");
  }
  if (width != impl_->width || height != impl_->height) {
    throw exception(error::invalid_argument,
                    "depth_m dimensions do not match calibration");
  }
  if (cfg.skip_point < 1) {
    throw exception(error::invalid_argument, "skip_point must be >= 1");
  }
  if (cfg.roi <= 0.0f || cfg.roi > 1.0f) {
    throw exception(error::invalid_argument, "roi must be in (0, 1]");
  }
  if (cfg.closest_dist < 0.0f || cfg.farthest_dist < cfg.closest_dist) {
    throw exception(error::invalid_argument,
                    "pointcloud distance bounds must satisfy 0 <= closest_dist <= farthest_dist");
  }
  if (cfg.enable_voxel && cfg.voxel_size <= 0.0f) {
    throw exception(error::invalid_argument, "voxel_size must be > 0");
  }

  const int margin_x = static_cast<int>(std::floor(0.5f * (1.0f - cfg.roi) * width));
  const int margin_y = static_cast<int>(std::floor(0.5f * (1.0f - cfg.roi) * height));
  const int u_start = std::max(0, margin_x);
  const int u_end = std::min(width, width - margin_x);
  const int v_start = std::max(0, margin_y);
  const int v_end = std::min(height, height - margin_y);

  auto transform_pt = [&](float& x, float& y, float& z) {
    if (!T_w_cam0) return;
    const auto& R = T_w_cam0->R;
    const auto& t = T_w_cam0->t;
    const double nx = R[0] * x + R[1] * y + R[2] * z + t[0];
    const double ny = R[3] * x + R[4] * y + R[5] * z + t[1];
    const double nz = R[6] * x + R[7] * y + R[8] * z + t[2];
    x = static_cast<float>(nx);
    y = static_cast<float>(ny);
    z = static_cast<float>(nz);
  };

  pointcloud cloud;
  if (!cfg.enable_voxel) {
    cloud.points.reserve(static_cast<std::size_t>((u_end - u_start) / cfg.skip_point) *
                         static_cast<std::size_t>((v_end - v_start) / cfg.skip_point) / 2);
    for (int v = v_start; v < v_end; v += cfg.skip_point) {
      const float ry = impl_->ray_y[static_cast<std::size_t>(v)];
      const float* row = depth_m + static_cast<std::size_t>(v) * width;
      for (int u = u_start; u < u_end; u += cfg.skip_point) {
        const float z = row[u];
        if (!std::isfinite(z) || z < cfg.closest_dist || z > cfg.farthest_dist) {
          continue;
        }
        float x = impl_->ray_x[static_cast<std::size_t>(u)] * z;
        float y = ry * z;
        float z_out = z;
        transform_pt(x, y, z_out);
        cloud.points.push_back(point3f{x, y, z_out});
      }
    }
    return cloud;
  }

  const float inv_voxel = 1.0f / cfg.voxel_size;
  std::unordered_map<voxel_key, voxel_accum, voxel_key_hash> grid;
  for (int v = v_start; v < v_end; v += cfg.skip_point) {
    const float ry = impl_->ray_y[static_cast<std::size_t>(v)];
    const float* row = depth_m + static_cast<std::size_t>(v) * width;
    for (int u = u_start; u < u_end; u += cfg.skip_point) {
      const float z = row[u];
      if (!std::isfinite(z) || z < cfg.closest_dist || z > cfg.farthest_dist) {
        continue;
      }
      float x = impl_->ray_x[static_cast<std::size_t>(u)] * z;
      float y = ry * z;
      float z_out = z;
      transform_pt(x, y, z_out);
      const voxel_key key{
          static_cast<std::int32_t>(std::floor(x * inv_voxel)),
          static_cast<std::int32_t>(std::floor(y * inv_voxel)),
          static_cast<std::int32_t>(std::floor(z_out * inv_voxel)),
      };
      auto& cell = grid[key];
      cell.sx += x;
      cell.sy += y;
      cell.sz += z_out;
      cell.count += 1;
    }
  }

  const int min_pts = std::max(1, cfg.min_points);
  cloud.points.reserve(grid.size());
  for (const auto& kv : grid) {
    const auto& cell = kv.second;
    if (cell.count >= min_pts) {
      const double inv_c = 1.0 / static_cast<double>(cell.count);
      cloud.points.push_back(point3f{
          static_cast<float>(cell.sx * inv_c),
          static_cast<float>(cell.sy * inv_c),
          static_cast<float>(cell.sz * inv_c),
      });
    }
  }
  return cloud;
}

aligned_depth depth_processor::align_depth_to_camera(
    const depth_frame& df,
    const camera_intrinsics& target,
    const rigid_transform& T_target_cam0) const {
  if (df.width != impl_->width || df.height != impl_->height ||
      df.depth_m.size() != static_cast<std::size_t>(df.width) * df.height) {
    throw exception(error::invalid_argument,
                    "depth_frame dimensions do not match calibration");
  }
  validate_target_camera(target);

  aligned_depth out;
  out.width = target.width;
  out.height = target.height;
  out.depth_m.assign(static_cast<std::size_t>(target.width) * target.height, 0.0f);

  const auto& R = T_target_cam0.R;
  const auto& t = T_target_cam0.t;
  const double tfx = target.K[0];
  const double tfy = target.K[4];
  const double tcx = target.K[2];
  const double tcy = target.K[5];
  const bool use_dist = target.D.size() >= 4;
  const double k1 = use_dist ? target.D[0] : 0.0;
  const double k2 = use_dist ? target.D[1] : 0.0;
  const double p1 = use_dist ? target.D[2] : 0.0;
  const double p2 = use_dist ? target.D[3] : 0.0;
  const double k3 = (target.D.size() >= 5) ? target.D[4] : 0.0;

  for (int v = 0; v < impl_->height; ++v) {
    const double ry = impl_->ray_y[static_cast<std::size_t>(v)];
    const float* row = df.depth_m.data() + static_cast<std::size_t>(v) * impl_->width;
    for (int u = 0; u < impl_->width; ++u) {
      const float z = row[u];
      if (!std::isfinite(z) || z <= 0.0f) continue;

      const double x = impl_->ray_x[static_cast<std::size_t>(u)] * z;
      const double y = ry * z;

      const double xt = R[0] * x + R[1] * y + R[2] * z + t[0];
      const double yt = R[3] * x + R[4] * y + R[5] * z + t[1];
      const double zt = R[6] * x + R[7] * y + R[8] * z + t[2];
      if (zt <= 1e-6) continue;

      double xn = xt / zt;
      double yn = yt / zt;
      if (use_dist) {
        const double r2 = xn * xn + yn * yn;
        const double r4 = r2 * r2;
        const double radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r4 * r2;
        const double xy2 = 2.0 * xn * yn;
        const double xd = xn * radial + p1 * xy2 + p2 * (r2 + 2.0 * xn * xn);
        const double yd = yn * radial + p1 * (r2 + 2.0 * yn * yn) + p2 * xy2;
        xn = xd;
        yn = yd;
      }

      const double center_u = tfx * xn + tcx;
      const double center_v = tfy * yn + tcy;

      // Fill the target pixels covered by this source pixel. Projecting only the
      // pixel center leaves a grid of holes when the target image has more pixels
      // than the depth image.
      const double half_x = 0.5 / impl_->fx;
      const double half_y = 0.5 / impl_->fy;
      double min_u = center_u;
      double max_u = center_u;
      double min_v = center_v;
      double max_v = center_v;
      const double corner_offsets[4][2] = {
          {-half_x, -half_y}, {half_x, -half_y}, {-half_x, half_y}, {half_x, half_y}};
      for (const auto& offset : corner_offsets) {
        const double cxr = (impl_->ray_x[static_cast<std::size_t>(u)] + offset[0]) * z;
        const double cyr = (ry + offset[1]) * z;
        const double cxt = R[0] * cxr + R[1] * cyr + R[2] * z + t[0];
        const double cyt = R[3] * cxr + R[4] * cyr + R[5] * z + t[1];
        const double czt = R[6] * cxr + R[7] * cyr + R[8] * z + t[2];
        if (czt <= 1e-6) continue;
        double cxn = cxt / czt;
        double cyn = cyt / czt;
        if (use_dist) {
          const double r2 = cxn * cxn + cyn * cyn;
          const double r4 = r2 * r2;
          const double radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r4 * r2;
          const double xy2 = 2.0 * cxn * cyn;
          const double xd = cxn * radial + p1 * xy2 + p2 * (r2 + 2.0 * cxn * cxn);
          const double yd = cyn * radial + p1 * (r2 + 2.0 * cyn * cyn) + p2 * xy2;
          cxn = xd;
          cyn = yd;
        }
        const double pu = tfx * cxn + tcx;
        const double pv = tfy * cyn + tcy;
        min_u = std::min(min_u, pu);
        max_u = std::max(max_u, pu);
        min_v = std::min(min_v, pv);
        max_v = std::max(max_v, pv);
      }

      int u0 = static_cast<int>(std::ceil(min_u - 0.5));
      int u1 = static_cast<int>(std::floor(max_u + 0.5));
      int v0 = static_cast<int>(std::ceil(min_v - 0.5));
      int v1 = static_cast<int>(std::floor(max_v + 0.5));
      const int nearest_u = static_cast<int>(std::lround(center_u));
      const int nearest_v = static_cast<int>(std::lround(center_v));
      u0 = std::min(u0, nearest_u);
      u1 = std::max(u1, nearest_u);
      v0 = std::min(v0, nearest_v);
      v1 = std::max(v1, nearest_v);
      u0 = std::max(u0, 0);
      v0 = std::max(v0, 0);
      u1 = std::min(u1, target.width - 1);
      v1 = std::min(v1, target.height - 1);

      for (int vt = v0; vt <= v1; ++vt) {
        for (int ut = u0; ut <= u1; ++ut) {
          const std::size_t idx =
              static_cast<std::size_t>(vt) * target.width + static_cast<std::size_t>(ut);
          const float cur = out.depth_m[idx];
          if (cur == 0.0f || static_cast<float>(zt) < cur) {
            out.depth_m[idx] = static_cast<float>(zt);
          }
        }
      }
    }
  }
  return out;
}

aligned_image depth_processor::align_image_to_depth(
    const depth_frame& df,
    const std::uint8_t* target_image,
    int target_channels,
    const camera_intrinsics& target,
    const rigid_transform& T_target_cam0) const {
  if (!target_image) {
    throw exception(error::invalid_argument, "target_image pointer is null");
  }
  if (target_channels != 1 && target_channels != 3 && target_channels != 4) {
    throw exception(error::invalid_argument,
                    "target_channels must be 1, 3, or 4");
  }
  if (df.width != impl_->width || df.height != impl_->height ||
      df.depth_m.size() != static_cast<std::size_t>(df.width) * df.height) {
    throw exception(error::invalid_argument,
                    "depth_frame dimensions do not match calibration");
  }
  validate_target_camera(target);

  aligned_image out;
  out.width = impl_->width;
  out.height = impl_->height;
  out.channels = target_channels;
  out.data.assign(static_cast<std::size_t>(impl_->width) * impl_->height *
                      static_cast<std::size_t>(target_channels),
                  0);

  const float r0 = static_cast<float>(T_target_cam0.R[0]);
  const float r1 = static_cast<float>(T_target_cam0.R[1]);
  const float r2 = static_cast<float>(T_target_cam0.R[2]);
  const float r3 = static_cast<float>(T_target_cam0.R[3]);
  const float r4 = static_cast<float>(T_target_cam0.R[4]);
  const float r5 = static_cast<float>(T_target_cam0.R[5]);
  const float r6 = static_cast<float>(T_target_cam0.R[6]);
  const float r7 = static_cast<float>(T_target_cam0.R[7]);
  const float r8 = static_cast<float>(T_target_cam0.R[8]);
  const float tx = static_cast<float>(T_target_cam0.t[0]);
  const float ty = static_cast<float>(T_target_cam0.t[1]);
  const float tz = static_cast<float>(T_target_cam0.t[2]);
  const float tfx = static_cast<float>(target.K[0]);
  const float tfy = static_cast<float>(target.K[4]);
  const float tcx = static_cast<float>(target.K[2]) + 0.5f;
  const float tcy = static_cast<float>(target.K[5]) + 0.5f;
  const bool use_dist = target.D.size() >= 4;
  const float k1 = use_dist ? static_cast<float>(target.D[0]) : 0.0f;
  const float k2 = use_dist ? static_cast<float>(target.D[1]) : 0.0f;
  const float p1 = use_dist ? static_cast<float>(target.D[2]) : 0.0f;
  const float p2 = use_dist ? static_cast<float>(target.D[3]) : 0.0f;
  const float k3 = (target.D.size() >= 5) ? static_cast<float>(target.D[4]) : 0.0f;
  const int tw = target.width;
  const int th = target.height;
  const int w = impl_->width;
  const int h = impl_->height;
  const float* ray_x = impl_->ray_x.data();
  const float* ray_y = impl_->ray_y.data();
  std::uint8_t* dst_base = out.data.data();

  for (int v = 0; v < h; ++v) {
    const float ry = ray_y[v];
    const float* row = df.depth_m.data() + static_cast<std::size_t>(v) * w;
    std::uint8_t* dst_row = dst_base + static_cast<std::size_t>(v) * w * target_channels;
    for (int u = 0; u < w; ++u) {
      const float z = row[u];
      if (!(z > 0.0f) || !std::isfinite(z)) continue;

      const float x = ray_x[u] * z;
      const float y = ry * z;

      const float xt = r0 * x + r1 * y + r2 * z + tx;
      const float yt = r3 * x + r4 * y + r5 * z + ty;
      const float zt = r6 * x + r7 * y + r8 * z + tz;
      if (zt <= 1e-5f) continue;

      const float inv_zt = 1.0f / zt;
      float xn = xt * inv_zt;
      float yn = yt * inv_zt;
      if (use_dist) {
        const float r2d = xn * xn + yn * yn;
        const float r4d = r2d * r2d;
        const float radial = 1.0f + k1 * r2d + k2 * r4d + k3 * r4d * r2d;
        const float xy2 = 2.0f * xn * yn;
        const float xd = xn * radial + p1 * xy2 + p2 * (r2d + 2.0f * xn * xn);
        const float yd = yn * radial + p1 * (r2d + 2.0f * yn * yn) + p2 * xy2;
        xn = xd;
        yn = yd;
      }

      const int ut = static_cast<int>(tfx * xn + tcx);
      const int vt = static_cast<int>(tfy * yn + tcy);
      if (static_cast<unsigned>(ut) >= static_cast<unsigned>(tw) ||
          static_cast<unsigned>(vt) >= static_cast<unsigned>(th)) {
        continue;
      }

      const std::uint8_t* src =
          target_image + (static_cast<std::size_t>(vt) * tw + ut) * target_channels;
      std::uint8_t* dst = dst_row + static_cast<std::size_t>(u) * target_channels;
      if (target_channels == 3) {
        dst[0] = src[0];
        dst[1] = src[1];
        dst[2] = src[2];
      } else if (target_channels == 1) {
        dst[0] = src[0];
      } else {
        dst[0] = src[0]; dst[1] = src[1]; dst[2] = src[2]; dst[3] = src[3];
      }
    }
  }
  return out;
}

void apply_threshold_filter(float* depth_m, int width, int height,
                            const threshold_filter_params& p) noexcept {
  if (!depth_m || width <= 0 || height <= 0 || !p.enabled) return;
  const std::size_t n = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  const float min_m = std::max(0.0f, p.min_m);
  const float max_m = std::max(min_m, p.max_m);
  for (std::size_t i = 0; i < n; ++i) {
    const float z = depth_m[i];
    if (!std::isfinite(z) || z <= 0.0f || z < min_m || z > max_m) {
      depth_m[i] = 0.0f;
    }
  }
}

void apply_spatial_filter(float* depth_m, int width, int height,
                          const spatial_filter_params& p) noexcept {
  if (!depth_m || width <= 1 || height <= 1 || !p.enabled || p.iterations <= 0) return;
  const float alpha = std::max(0.05f, std::min(1.0f, p.alpha));
  const float one_m_alpha = 1.0f - alpha;
  const float delta = std::max(1e-4f, p.delta_m);
  const int iters = std::max(1, std::min(5, p.iterations));

  auto step = [&](float& cur, float& prev) noexcept {
    if (std::isfinite(cur) && cur > 0.0f) {
      if (prev > 0.0f && std::fabs(cur - prev) <= delta) {
        cur = alpha * cur + one_m_alpha * prev;
      }
      prev = cur;
    } else {
      prev = 0.0f;
    }
  };

  for (int it = 0; it < iters; ++it) {
    // Horizontal Left -> Right & Right -> Left
    for (int v = 0; v < height; ++v) {
      float* row = depth_m + static_cast<std::size_t>(v) * width;
      float prev = 0.0f;
      for (int u = 0; u < width; ++u) step(row[u], prev);
      prev = 0.0f;
      for (int u = width - 1; u >= 0; --u) step(row[u], prev);
    }
    // Vertical Top -> Bottom & Bottom -> Top
    for (int u = 0; u < width; ++u) {
      float prev = 0.0f;
      for (int v = 0; v < height; ++v) {
        step(depth_m[static_cast<std::size_t>(v) * width + u], prev);
      }
      prev = 0.0f;
      for (int v = height - 1; v >= 0; --v) {
        step(depth_m[static_cast<std::size_t>(v) * width + u], prev);
      }
    }
  }
}

void apply_temporal_filter(float* depth_m, int width, int height,
                           const temporal_filter_params& p,
                           std::vector<float>& history,
                           std::vector<std::uint8_t>& persist) {
  if (!depth_m || width <= 0 || height <= 0 || !p.enabled) return;
  const std::size_t n = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  if (history.size() != n) {
    history.assign(n, 0.0f);
    persist.assign(n, 0);
  }
  const float alpha = std::max(0.05f, std::min(1.0f, p.alpha));
  const float one_m_alpha = 1.0f - alpha;
  const float delta = std::max(1e-4f, p.delta_m);
  const auto max_persist =
      static_cast<std::uint8_t>(std::max(0, std::min(8, p.persistence)));

  for (std::size_t i = 0; i < n; ++i) {
    const float cur = depth_m[i];
    const float prev = history[i];
    if (std::isfinite(cur) && cur > 0.0f) {
      float val = cur;
      if (prev > 0.0f && std::fabs(cur - prev) <= delta) {
        val = alpha * cur + one_m_alpha * prev;
      }
      depth_m[i] = val;
      history[i] = val;
      persist[i] = max_persist;
    } else {
      if (prev > 0.0f && persist[i] > 0) {
        depth_m[i] = prev;
        --persist[i];
      } else {
        depth_m[i] = 0.0f;
        history[i] = 0.0f;
        persist[i] = 0;
      }
    }
  }
}

void apply_hole_filling_filter(float* depth_m, int width, int height,
                               const hole_filling_params& p) {
  if (!depth_m || width <= 1 || height <= 1 || !p.enabled ||
      p.mode == hole_filling_mode::none) {
    return;
  }
  if (p.mode == hole_filling_mode::nearest_left) {
    for (int v = 0; v < height; ++v) {
      float* row = depth_m + static_cast<std::size_t>(v) * width;
      float last_valid = 0.0f;
      for (int u = 0; u < width; ++u) {
        if (std::isfinite(row[u]) && row[u] > 0.0f) {
          last_valid = row[u];
        } else if (last_valid > 0.0f) {
          row[u] = last_valid;
        }
      }
    }
    return;
  }

  const std::size_t n = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  std::vector<float> src(depth_m, depth_m + n);
  const bool want_farthest = (p.mode == hole_filling_mode::farthest_around);
  static constexpr int k_du[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
  static constexpr int k_dv[8] = {-1, -1, -1, 0, 0, 1, 1, 1};

  for (int v = 0; v < height; ++v) {
    for (int u = 0; u < width; ++u) {
      const std::size_t idx = static_cast<std::size_t>(v) * width + u;
      if (std::isfinite(src[idx]) && src[idx] > 0.0f) continue;
      float chosen = 0.0f;
      bool found = false;
      for (int k = 0; k < 8; ++k) {
        const int nu = u + k_du[k];
        const int nv = v + k_dv[k];
        if (nu < 0 || nu >= width || nv < 0 || nv >= height) continue;
        const float nz = src[static_cast<std::size_t>(nv) * width + nu];
        if (std::isfinite(nz) && nz > 0.0f) {
          if (!found) {
            chosen = nz;
            found = true;
          } else if (want_farthest ? (nz > chosen) : (nz < chosen)) {
            chosen = nz;
          }
        }
      }
      if (found) depth_m[idx] = chosen;
    }
  }
}

depth_config make_depth_preset(depth_preset preset) noexcept {
  depth_config c;
  switch (preset) {
    case depth_preset::default_preset:
      return c;
    case depth_preset::high_accuracy:
      c.sgbm.num_disparities = 128;
      c.sgbm.block_size = 11;
      c.sgbm.p1 = 8 * 3 * 11 * 11;
      c.sgbm.p2 = 32 * 3 * 11 * 11;
      c.sgbm.uniqueness_ratio = 15;
      c.sgbm.speckle_window_size = 200;
      c.sgbm.disp12_max_diff = 2;
      c.wls.enabled = depth_processor::has_wls_support();
      c.postprocess.threshold.enabled = true;
      c.postprocess.threshold.min_m = 0.25f;
      c.postprocess.threshold.max_m = 8.0f;
      c.postprocess.spatial.enabled = true;
      c.postprocess.spatial.alpha = 0.55f;
      c.postprocess.spatial.delta_m = 0.08f;
      c.postprocess.spatial.iterations = 2;
      c.postprocess.temporal.enabled = true;
      c.postprocess.temporal.alpha = 0.35f;
      c.postprocess.temporal.delta_m = 0.08f;
      c.postprocess.temporal.persistence = 3;
      c.postprocess.hole_filling.enabled = false;
      return c;
    case depth_preset::high_density:
      c.sgbm.num_disparities = 128;
      c.sgbm.block_size = 9;
      c.sgbm.p1 = 8 * 3 * 9 * 9;
      c.sgbm.p2 = 32 * 3 * 9 * 9;
      c.sgbm.uniqueness_ratio = 5;
      c.sgbm.speckle_window_size = 80;
      c.sgbm.disp12_max_diff = 6;
      c.wls.enabled = depth_processor::has_wls_support();
      c.postprocess.threshold.enabled = true;
      c.postprocess.threshold.min_m = 0.2f;
      c.postprocess.threshold.max_m = 10.0f;
      c.postprocess.spatial.enabled = true;
      c.postprocess.spatial.alpha = 0.45f;
      c.postprocess.spatial.delta_m = 0.12f;
      c.postprocess.spatial.iterations = 2;
      c.postprocess.temporal.enabled = true;
      c.postprocess.temporal.alpha = 0.35f;
      c.postprocess.temporal.delta_m = 0.12f;
      c.postprocess.temporal.persistence = 4;
      c.postprocess.hole_filling.enabled = true;
      c.postprocess.hole_filling.mode = hole_filling_mode::farthest_around;
      return c;
    case depth_preset::fast:
      c.sgbm.num_disparities = 64;
      c.sgbm.block_size = 7;
      c.sgbm.p1 = 8 * 3 * 7 * 7;
      c.sgbm.p2 = 32 * 3 * 7 * 7;
      c.sgbm.uniqueness_ratio = 10;
      c.sgbm.speckle_window_size = 100;
      c.sgbm.mode = sgbm_mode::sgbm_3way;
      c.sgbm.downscale = 2;
      c.wls.enabled = false;
      c.postprocess.threshold.enabled = true;
      c.postprocess.threshold.min_m = 0.2f;
      c.postprocess.threshold.max_m = 10.0f;
      c.postprocess.spatial.enabled = false;
      c.postprocess.temporal.enabled = false;
      c.postprocess.hole_filling.enabled = false;
      return c;
  }
  return c;
}

const char* depth_preset_name(depth_preset preset) noexcept {
  switch (preset) {
    case depth_preset::default_preset: return "Default";
    case depth_preset::high_accuracy: return "High Accuracy";
    case depth_preset::high_density: return "High Density";
    case depth_preset::fast: return "Fast";
  }
  return "Default";
}

std::string serialize_depth_config_json(const depth_config& c) {
  std::ostringstream o;
  o << std::fixed << std::setprecision(4);
  o << "{\n";
  o << "  \"sgbm_min_disparity\": " << c.sgbm.min_disparity << ",\n";
  o << "  \"sgbm_num_disparities\": " << c.sgbm.num_disparities << ",\n";
  o << "  \"sgbm_block_size\": " << c.sgbm.block_size << ",\n";
  o << "  \"sgbm_p1\": " << c.sgbm.p1 << ",\n";
  o << "  \"sgbm_p2\": " << c.sgbm.p2 << ",\n";
  o << "  \"sgbm_disp12_max_diff\": " << c.sgbm.disp12_max_diff << ",\n";
  o << "  \"sgbm_pre_filter_cap\": " << c.sgbm.pre_filter_cap << ",\n";
  o << "  \"sgbm_uniqueness_ratio\": " << c.sgbm.uniqueness_ratio << ",\n";
  o << "  \"sgbm_speckle_window_size\": " << c.sgbm.speckle_window_size << ",\n";
  o << "  \"sgbm_speckle_range\": " << c.sgbm.speckle_range << ",\n";
  o << "  \"sgbm_mode\": " << static_cast<int>(c.sgbm.mode) << ",\n";
  o << "  \"sgbm_downscale\": " << c.sgbm.downscale << ",\n";
  o << "  \"wls_enabled\": " << (c.wls.enabled ? "true" : "false") << ",\n";
  o << "  \"wls_lambda\": " << c.wls.lambda << ",\n";
  o << "  \"wls_sigma_color\": " << c.wls.sigma_color << ",\n";
  o << "  \"wls_discontinuity_radius\": " << c.wls.discontinuity_radius << ",\n";
  o << "  \"threshold_enabled\": " << (c.postprocess.threshold.enabled ? "true" : "false") << ",\n";
  o << "  \"threshold_min_m\": " << c.postprocess.threshold.min_m << ",\n";
  o << "  \"threshold_max_m\": " << c.postprocess.threshold.max_m << ",\n";
  o << "  \"spatial_enabled\": " << (c.postprocess.spatial.enabled ? "true" : "false") << ",\n";
  o << "  \"spatial_alpha\": " << c.postprocess.spatial.alpha << ",\n";
  o << "  \"spatial_delta_m\": " << c.postprocess.spatial.delta_m << ",\n";
  o << "  \"spatial_iterations\": " << c.postprocess.spatial.iterations << ",\n";
  o << "  \"temporal_enabled\": " << (c.postprocess.temporal.enabled ? "true" : "false") << ",\n";
  o << "  \"temporal_alpha\": " << c.postprocess.temporal.alpha << ",\n";
  o << "  \"temporal_delta_m\": " << c.postprocess.temporal.delta_m << ",\n";
  o << "  \"temporal_persistence\": " << c.postprocess.temporal.persistence << ",\n";
  o << "  \"hole_filling_enabled\": " << (c.postprocess.hole_filling.enabled ? "true" : "false") << ",\n";
  o << "  \"hole_filling_mode\": " << static_cast<int>(c.postprocess.hole_filling.mode) << ",\n";
  o << "  \"num_threads\": " << c.num_threads << "\n";
  o << "}\n";
  return o.str();
}

depth_config parse_depth_config_json(const std::string& json_text) {
  depth_config c;
  auto find_val = [&](const std::string& key, std::string& out) -> bool {
    const std::string needle = "\"" + key + "\"";
    const auto pos = json_text.find(needle);
    if (pos == std::string::npos) return false;
    const auto colon = json_text.find(':', pos + needle.size());
    if (colon == std::string::npos) return false;
    std::size_t i = colon + 1;
    while (i < json_text.size() && (json_text[i] == ' ' || json_text[i] == '\t' ||
                                    json_text[i] == '\n' || json_text[i] == '\r')) {
      ++i;
    }
    std::size_t j = i;
    while (j < json_text.size() && json_text[j] != ',' && json_text[j] != '}' &&
           json_text[j] != '\n' && json_text[j] != '\r') {
      ++j;
    }
    out = json_text.substr(i, j - i);
    while (!out.empty() && (out.back() == ' ' || out.back() == '\t')) out.pop_back();
    return !out.empty();
  };
  auto get_int = [&](const std::string& key, int& dst) {
    std::string v;
    if (find_val(key, v)) {
      try { dst = std::stoi(v); } catch (...) {}
    }
  };
  auto get_float = [&](const std::string& key, float& dst) {
    std::string v;
    if (find_val(key, v)) {
      try { dst = std::stof(v); } catch (...) {}
    }
  };
  auto get_double = [&](const std::string& key, double& dst) {
    std::string v;
    if (find_val(key, v)) {
      try { dst = std::stod(v); } catch (...) {}
    }
  };
  auto get_bool = [&](const std::string& key, bool& dst) {
    std::string v;
    if (find_val(key, v)) {
      dst = (v == "true" || v == "1");
    }
  };

  get_int("sgbm_min_disparity", c.sgbm.min_disparity);
  get_int("sgbm_num_disparities", c.sgbm.num_disparities);
  get_int("sgbm_block_size", c.sgbm.block_size);
  get_int("sgbm_p1", c.sgbm.p1);
  get_int("sgbm_p2", c.sgbm.p2);
  get_int("sgbm_disp12_max_diff", c.sgbm.disp12_max_diff);
  get_int("sgbm_pre_filter_cap", c.sgbm.pre_filter_cap);
  get_int("sgbm_uniqueness_ratio", c.sgbm.uniqueness_ratio);
  get_int("sgbm_speckle_window_size", c.sgbm.speckle_window_size);
  get_int("sgbm_speckle_range", c.sgbm.speckle_range);
  int mode_int = static_cast<int>(c.sgbm.mode);
  get_int("sgbm_mode", mode_int);
  if (mode_int >= 0 && mode_int <= 2) c.sgbm.mode = static_cast<sgbm_mode>(mode_int);
  get_int("sgbm_downscale", c.sgbm.downscale);
  if (c.sgbm.downscale < 1) c.sgbm.downscale = 1;
  if (c.sgbm.downscale > 2) c.sgbm.downscale = 2;

  get_bool("wls_enabled", c.wls.enabled);
  get_double("wls_lambda", c.wls.lambda);
  get_double("wls_sigma_color", c.wls.sigma_color);
  get_int("wls_discontinuity_radius", c.wls.discontinuity_radius);

  get_bool("threshold_enabled", c.postprocess.threshold.enabled);
  get_float("threshold_min_m", c.postprocess.threshold.min_m);
  get_float("threshold_max_m", c.postprocess.threshold.max_m);

  get_bool("spatial_enabled", c.postprocess.spatial.enabled);
  get_float("spatial_alpha", c.postprocess.spatial.alpha);
  get_float("spatial_delta_m", c.postprocess.spatial.delta_m);
  get_int("spatial_iterations", c.postprocess.spatial.iterations);

  get_bool("temporal_enabled", c.postprocess.temporal.enabled);
  get_float("temporal_alpha", c.postprocess.temporal.alpha);
  get_float("temporal_delta_m", c.postprocess.temporal.delta_m);
  get_int("temporal_persistence", c.postprocess.temporal.persistence);

  get_bool("hole_filling_enabled", c.postprocess.hole_filling.enabled);
  int hf_int = static_cast<int>(c.postprocess.hole_filling.mode);
  get_int("hole_filling_mode", hf_int);
  if (hf_int >= 0 && hf_int <= 3) {
    c.postprocess.hole_filling.mode = static_cast<hole_filling_mode>(hf_int);
  }
  get_int("num_threads", c.num_threads);
  return c;
}

bool save_depth_config_file(const std::string& path, const depth_config& cfg) {
  std::ofstream out(path);
  if (!out) return false;
  out << serialize_depth_config_json(cfg);
  return out.good();
}

bool load_depth_config_file(const std::string& path, depth_config& out_cfg) {
  std::ifstream in(path);
  if (!in) return false;
  std::ostringstream ss;
  ss << in.rdbuf();
  out_cfg = parse_depth_config_json(ss.str());
  return true;
}

}  // namespace wwc
