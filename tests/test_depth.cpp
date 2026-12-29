// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/depth.hpp"

#include <cmath>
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

wwc::calibration_view make_synthetic_calib(int w = 320, int h = 200,
                                           double fx = 300.0,
                                           double baseline = 0.08) {
  wwc::calibration_view c;
  c.device_serial = "TEST001";
  c.width = w;
  c.height = h;
  const double cx = w * 0.5;
  const double cy = h * 0.5;

  wwc::eye_calibration e0;
  e0.distortion_model = "plumb_bob";
  e0.K = {fx, 0, cx, 0, fx, cy, 0, 0, 1};
  e0.D = {0, 0, 0, 0, 0};
  e0.R = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  e0.P = {fx, 0, cx, 0, 0, fx, cy, 0, 0, 0, 1, 0};

  wwc::eye_calibration e1 = e0;
  e1.P = {fx, 0, cx, -fx * baseline, 0, fx, cy, 0, 0, 0, 1, 0};

  c.eyes = {e0, e1};
  return c;
}

std::vector<std::uint8_t> make_textured_stereo(int w, int h, int shift_px) {
  std::vector<std::uint8_t> stacked(static_cast<std::size_t>(w) * h * 2, 0);
  // Deterministic high-frequency texture so SGBM locks cleanly onto shift_px
  auto tex = [](int x, int y) -> std::uint8_t {
    const unsigned v = static_cast<unsigned>(x * 37 + y * 17) ^
                       static_cast<unsigned>((x * x + y * 13) * 7);
    return static_cast<std::uint8_t>(40 + (v % 180));
  };
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      stacked[static_cast<std::size_t>(y) * w + x] = tex(x, y);
      const int xr = x + shift_px;
      stacked[static_cast<std::size_t>(y + h) * w + x] =
          (xr < w) ? tex(xr, y) : static_cast<std::uint8_t>(0);
    }
  }
  return stacked;
}

}  // namespace

int main() {
  // 1. Calibration validation (zero baseline must throw profile_mismatch)
  {
    auto bad = make_synthetic_calib(320, 200, 300.0, 0.0);
    bool threw = false;
    try {
      wwc::depth_processor proc(bad);
    } catch (const wwc::exception& e) {
      threw = (e.code() == wwc::error::profile_mismatch);
    }
    CHECK(threw, "zero baseline must throw profile_mismatch");
  }

  // 2. Rectification + SGBM disparity + metric depth on synthetic constant-depth plane
  auto calib = make_synthetic_calib(320, 200, 300.0, 0.08);
  wwc::depth_config cfg;
  cfg.sgbm.num_disparities = 64;
  cfg.sgbm.block_size = 7;
  cfg.sgbm.p1 = 8 * 3 * 7 * 7;
  cfg.sgbm.p2 = 32 * 3 * 7 * 7;
  wwc::depth_processor proc(calib, cfg);

  CHECK(proc.eye_width() == 320 && proc.eye_height() == 200, "eye dims match");
  CHECK(std::abs(proc.baseline_m() - 0.08) < 1e-9, "baseline_m == 0.08");
  CHECK(std::abs(proc.focal_length_px() - 300.0) < 1e-9, "focal_length_px == 300");

  const int shift_px = 24;
  const float expected_depth = static_cast<float>((300.0 * 0.08) / shift_px);  // 1.0 m
  auto stacked = make_textured_stereo(320, 200, shift_px);
  auto df = proc.process(stacked.data(), 320, 400, 7, 123456);

  CHECK(df.width == 320 && df.height == 200, "depth_frame dims");
  CHECK(df.sequence == 7 && df.timestamp_ns == 123456, "depth_frame metadata");
  CHECK(df.rectified_stacked.size() == 320u * 400u, "rectified size");

  double sum_err = 0.0;
  int valid_cnt = 0;
  for (int y = 40; y < 160; ++y) {
    for (int x = 80; x < 240; ++x) {
      const float z = df.depth_m[static_cast<std::size_t>(y) * 320 + x];
      if (z > 0.0f) {
        sum_err += std::abs(z - expected_depth);
        ++valid_cnt;
      }
    }
  }
  CHECK(valid_cnt > 10000, "most interior pixels have valid depth");
  CHECK(valid_cnt > 0 && (sum_err / valid_cnt) < 0.03,
        "mean metric depth error < 3 cm on synthetic plane");

  // 3. Dimension mismatch must throw invalid_argument
  {
    bool threw = false;
    try {
      (void)proc.process(stacked.data(), 640, 800);
    } catch (const wwc::exception& e) {
      threw = (e.code() == wwc::error::invalid_argument);
    }
    CHECK(threw, "frame dimension mismatch must throw invalid_argument");
  }

  // 4. Point cloud projection accuracy + voxel + pose transform
  {
    std::vector<float> flat_depth(320u * 200u, 2.0f);
    wwc::pointcloud_config pcfg;
    pcfg.roi = 1.0f;
    pcfg.skip_point = 1;
    pcfg.enable_voxel = false;
    auto pc = proc.compute_pointcloud(flat_depth.data(), 320, 200, pcfg);
    CHECK(pc.points.size() == 320u * 200u, "full dense cloud count");
    // Center pixel (160, 100) should project to (0, 0, 2.0)
    const auto& center = pc.points[100u * 320u + 160u];
    CHECK(std::abs(center.x) < 1e-4f && std::abs(center.y) < 1e-4f &&
              std::abs(center.z - 2.0f) < 1e-4f,
          "center pixel back-projects to (0, 0, 2.0)");

    // Voxel filter reduces dense cloud significantly
    pcfg.enable_voxel = true;
    pcfg.voxel_size = 0.05f;
    pcfg.min_points = 3;
    auto vox = proc.compute_pointcloud(flat_depth.data(), 320, 200, pcfg);
    CHECK(!vox.points.empty() && vox.points.size() < pc.points.size() / 4,
          "voxel filter downsamples dense cloud");

    // Pose transform shifts Z by +1.5 m
    wwc::rigid_transform T;
    T.t = {0.0, 0.0, 1.5};
    pcfg.enable_voxel = false;
    auto pc_w = proc.compute_pointcloud(flat_depth.data(), 320, 200, pcfg, &T);
    CHECK(std::abs(pc_w.points[100u * 320u + 160u].z - 3.5f) < 1e-4f,
          "world pose transform applied");
  }

  // 5. Depth-to-camera and image-to-depth alignment + z-buffering
  {
    wwc::depth_frame synth;
    synth.width = 320;
    synth.height = 200;
    synth.depth_m.assign(320u * 200u, 0.0f);
    // Two pixels at center: one at 2.0 m
    synth.depth_m[100u * 320u + 160u] = 2.0f;

    wwc::camera_intrinsics target;
    target.width = 320;
    target.height = 200;
    target.K = {300.0, 0, 160.0, 0, 300.0, 100.0, 0, 0, 1};

    // Shift target camera by tx = -0.1 m => point moves +0.1 m in target X => +15 px
    wwc::rigid_transform T_t_c0;
    T_t_c0.t = {0.1, 0.0, 0.0};

    auto aligned = proc.align_depth_to_camera(synth, target, T_t_c0);
    CHECK(std::abs(aligned.depth_m[100u * 320u + 175u] - 2.0f) < 1e-4f,
          "aligned depth projects to expected target pixel (175, 100)");

    // A dense depth image projected onto a target with twice the resolution must
    // cover the target without a grid of unfilled pixels.
    wwc::depth_frame dense;
    dense.width = 320;
    dense.height = 200;
    dense.depth_m.assign(320u * 200u, 2.0f);
    wwc::camera_intrinsics larger = target;
    larger.width = 640;
    larger.height = 400;
    larger.K = {600.0, 0, 320.0, 0, 600.0, 200.0, 0, 0, 1};
    wwc::rigid_transform identity;
    auto filled = proc.align_depth_to_camera(dense, larger, identity);
    std::size_t filled_count = 0;
    std::size_t interior = 0;
    for (int v = 20; v < 380; ++v) {
      for (int u = 20; u < 620; ++u) {
        ++interior;
        if (filled.depth_m[static_cast<std::size_t>(v) * 640u + u] > 0.0f) ++filled_count;
      }
    }
    CHECK(filled_count == interior, "aligned depth fills the higher-resolution target image");

    std::vector<std::uint8_t> rgb(320u * 200u * 3u, 0);
    rgb[(100u * 320u + 175u) * 3u + 0] = 42;
    rgb[(100u * 320u + 175u) * 3u + 1] = 84;
    rgb[(100u * 320u + 175u) * 3u + 2] = 126;
    auto img = proc.align_image_to_depth(synth, rgb.data(), 3, target, T_t_c0);
    const std::size_t off = (100u * 320u + 160u) * 3u;
    CHECK(img.data[off] == 42 && img.data[off + 1] == 84 && img.data[off + 2] == 126,
          "align_image_to_depth samples expected RGB pixel");

    // Verify radtan distortion projection: at (u=260, v=100), ray_x = (260-160)/300 = 1/3, z=2.0
    // => x = 2/3, with T_t_c0 = I => xn = 1/3, yn = 0, r2 = 1/9.
    // With k1 = 0.9: xd = (1/3)*(1 + 0.9*(1/9)) = (1/3)*1.1 = 11/30 => ut = 300*(11/30) + 160 = 270.
    wwc::depth_frame dsynth;
    dsynth.width = 320;
    dsynth.height = 200;
    dsynth.depth_m.assign(320u * 200u, 0.0f);
    dsynth.depth_m[100u * 320u + 260u] = 2.0f;
    wwc::camera_intrinsics dtarget = target;
    dtarget.D = {0.9, 0.0, 0.0, 0.0};
    wwc::rigid_transform T_id;
    auto daligned = proc.align_depth_to_camera(dsynth, dtarget, T_id);
    CHECK(std::abs(daligned.depth_m[100u * 320u + 270u] - 2.0f) < 1e-4f,
          "radtan distortion shifts projected pixel from 260 to 270");
    std::vector<std::uint8_t> drgb(320u * 200u * 3u, 0);
    drgb[(100u * 320u + 270u) * 3u + 0] = 99;
    drgb[(100u * 320u + 270u) * 3u + 1] = 111;
    drgb[(100u * 320u + 270u) * 3u + 2] = 222;
    auto dimg = proc.align_image_to_depth(dsynth, drgb.data(), 3, dtarget, T_id);
    const std::size_t doff = (100u * 320u + 260u) * 3u;
    CHECK(dimg.data[doff] == 99 && dimg.data[doff + 1] == 111 && dimg.data[doff + 2] == 222,
          "align_image_to_depth applies radtan distortion when target.D is provided");
  }

  // 6. Equidistant (fisheye) distortion model uses cv::fisheye::initUndistortRectifyMap
  {
    auto fc = make_synthetic_calib(320, 200, 150.0, 0.08);
    fc.eyes[0].distortion_model = "equidistant";
    fc.eyes[0].D = {0.04, 0.06, -0.05, 0.02};
    fc.eyes[1].distortion_model = "equidistant";
    fc.eyes[1].D = {0.05, 0.03, -0.01, 0.001};
    wwc::depth_processor fproc(fc, cfg);
    auto f_stacked = make_textured_stereo(320, 200, 12);
    wwc::video_frame vf;
    vf.width = 320;
    vf.height = 400;
    vf.stride = 320;
    vf.data = f_stacked.data();
    vf.bytes = f_stacked.size();
    auto res = fproc.process(vf);
    CHECK(res.rectified_stacked.size() == 320u * 400u, "fisheye rectified_stacked populated");
    // Center pixel of left and right eyes must remain non-zero after equidistant undistortion
    CHECK(res.rectified_stacked[100u * 320u + 160u] != 0, "fisheye rectified left center non-zero");
    CHECK(res.rectified_stacked[300u * 320u + 160u] != 0, "fisheye rectified right center non-zero");
  }

  // 7. Post-processing filters: Threshold, Spatial (edge-preserving), Temporal, Hole Filling
  {
    // 7a. Threshold filter
    std::vector<float> d = {0.1f, 0.5f, 2.0f, 9.0f};
    wwc::threshold_filter_params tp;
    tp.enabled = true;
    tp.min_m = 0.3f;
    tp.max_m = 5.0f;
    wwc::apply_threshold_filter(d.data(), 4, 1, tp);
    CHECK(d[0] == 0.0f && std::abs(d[1] - 0.5f) < 1e-6f &&
              std::abs(d[2] - 2.0f) < 1e-6f && d[3] == 0.0f,
          "threshold filter clamps out-of-range depths to 0");

    // 7b. Spatial edge-preserving filter: smooths small noise, preserves 1.0 m step edge
    const int sw = 20, sh = 10;
    std::vector<float> sd(static_cast<std::size_t>(sw) * sh);
    for (int y = 0; y < sh; ++y) {
      for (int x = 0; x < sw; ++x) {
        const float noise = ((x + y) % 2 == 0) ? 0.02f : -0.02f;
        sd[static_cast<std::size_t>(y) * sw + x] = (x < 10 ? 1.0f : 2.0f) + noise;
      }
    }
    wwc::spatial_filter_params sp;
    sp.enabled = true;
    sp.alpha = 0.4f;
    sp.delta_m = 0.10f;
    sp.iterations = 2;
    wwc::apply_spatial_filter(sd.data(), sw, sh, sp);
    const float left_val = sd[5u * sw + 5u];
    const float right_val = sd[5u * sw + 15u];
    const float edge_l = sd[5u * sw + 9u];
    const float edge_r = sd[5u * sw + 10u];
    CHECK(std::abs(left_val - 1.0f) < 0.01f && std::abs(right_val - 2.0f) < 0.01f,
          "spatial filter suppresses small noise");
    CHECK(std::abs(edge_r - edge_l) > 0.90f,
          "spatial filter preserves sharp depth edge (> delta_m)");

    // 7c. Temporal filter: EMA smoothing, dropout persistence, step snap
    wwc::temporal_filter_params tmp;
    tmp.enabled = true;
    tmp.alpha = 0.5f;
    tmp.delta_m = 0.10f;
    tmp.persistence = 2;
    std::vector<float> hist;
    std::vector<std::uint8_t> pers;
    std::vector<float> tf1 = {1.00f};
    wwc::apply_temporal_filter(tf1.data(), 1, 1, tmp, hist, pers);
    CHECK(std::abs(tf1[0] - 1.00f) < 1e-6f, "temporal frame 1 initializes");
    std::vector<float> tf2 = {1.04f};
    wwc::apply_temporal_filter(tf2.data(), 1, 1, tmp, hist, pers);
    CHECK(std::abs(tf2[0] - 1.02f) < 1e-5f, "temporal frame 2 EMA blends");
    std::vector<float> tf3 = {0.0f};
    wwc::apply_temporal_filter(tf3.data(), 1, 1, tmp, hist, pers);
    CHECK(std::abs(tf3[0] - 1.02f) < 1e-5f, "temporal persists across 1-frame dropout");
    std::vector<float> tf4 = {3.00f};
    wwc::apply_temporal_filter(tf4.data(), 1, 1, tmp, hist, pers);
    CHECK(std::abs(tf4[0] - 3.00f) < 1e-5f, "temporal snaps immediately on large step");

    // 7d. Hole filling: nearest_left, farthest_around, nearest_around
    std::vector<float> hf1 = {1.2f, 0.0f, 0.0f, 2.5f,
                              1.2f, 1.2f, 2.5f, 2.5f};
    wwc::hole_filling_params hfp;
    hfp.enabled = true;
    hfp.mode = wwc::hole_filling_mode::nearest_left;
    wwc::apply_hole_filling_filter(hf1.data(), 4, 2, hfp);
    CHECK(std::abs(hf1[1] - 1.2f) < 1e-6f && std::abs(hf1[2] - 1.2f) < 1e-6f,
          "hole_filling nearest_left fills from left");

    std::vector<float> hf2 = {1.0f, 2.0f, 1.0f,
                              1.0f, 0.0f, 3.0f,
                              1.0f, 1.0f, 1.0f};
    hfp.mode = wwc::hole_filling_mode::farthest_around;
    wwc::apply_hole_filling_filter(hf2.data(), 3, 3, hfp);
    CHECK(std::abs(hf2[4] - 3.0f) < 1e-6f, "hole_filling farthest_around picks max neighbor");

    std::vector<float> hf3 = {2.0f, 2.0f, 2.0f,
                              2.0f, 0.0f, 0.8f,
                              2.0f, 2.0f, 2.0f};
    hfp.mode = wwc::hole_filling_mode::nearest_around;
    wwc::apply_hole_filling_filter(hf3.data(), 3, 3, hfp);
    CHECK(std::abs(hf3[4] - 0.8f) < 1e-6f, "hole_filling nearest_around picks min neighbor");
  }

  // 8. Built-in depth presets & JSON preset round-trip
  {
    for (int p = 0; p < 4; ++p) {
      const auto pr = static_cast<wwc::depth_preset>(p);
      auto pc = wwc::make_depth_preset(pr);
      proc.set_config(pc);
      CHECK(wwc::depth_preset_name(pr)[0] != '\0', "preset name non-empty");
    }
    const auto hd = wwc::make_depth_preset(wwc::depth_preset::high_density);
    const std::string path = "./test_windwiz_depth_preset.json";
    CHECK(wwc::save_depth_config_file(path, hd), "save_depth_config_file succeeds");
    wwc::depth_config loaded;
    CHECK(wwc::load_depth_config_file(path, loaded), "load_depth_config_file succeeds");
    CHECK(loaded.sgbm.num_disparities == hd.sgbm.num_disparities &&
              loaded.sgbm.block_size == hd.sgbm.block_size &&
              loaded.postprocess.spatial.enabled == hd.postprocess.spatial.enabled &&
              loaded.postprocess.temporal.persistence == hd.postprocess.temporal.persistence &&
              loaded.postprocess.hole_filling.mode == hd.postprocess.hole_filling.mode &&
              std::abs(loaded.postprocess.spatial.delta_m - hd.postprocess.spatial.delta_m) < 1e-3f,
          "JSON preset round-trip preserves SGBM + postprocess fields");
    std::remove(path.c_str());

    // 7. Half-res fast depth (downscale=2) preserves metric depth Z = f*B/d
    wwc::depth_config fast_cfg = wwc::make_depth_preset(wwc::depth_preset::fast);
    CHECK(fast_cfg.sgbm.downscale == 2, "fast preset enables half-res downscale=2");
    wwc::depth_processor fast_proc(calib, fast_cfg);
    auto fdf = fast_proc.process(stacked.data(), 320, 400, 2, 2000);
    int valid_fast = 0;
    double sum_fast = 0.0;
    for (int y = 30; y < 170; ++y) {
      for (int x = 60; x < 280; ++x) {
        const float z = fdf.depth_m[static_cast<std::size_t>(y) * 320 + x];
        if (z > 0.0f) {
          sum_fast += z;
          ++valid_fast;
        }
      }
    }
    const double mean_fast = valid_fast > 0 ? sum_fast / valid_fast : 0.0;
    CHECK(valid_fast > 1000 && std::abs(mean_fast - expected_depth) < 0.08,
          "half-res downscale=2 preserves metric depth within 8 cm");
  }

  if (g_fail == 0) {
    std::cout << "test_depth: PASS (wls_support="
              << (wwc::depth_processor::has_wls_support() ? "yes" : "no") << ")"
              << std::endl;
    return 0;
  }
  std::cerr << "test_depth: " << g_fail << " failures" << std::endl;
  return 1;
}
