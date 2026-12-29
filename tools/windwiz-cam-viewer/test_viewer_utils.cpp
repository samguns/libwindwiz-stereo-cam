// SPDX-License-Identifier: Apache-2.0

#include "i18n.hpp"
#include "viewer_utils.hpp"
#include "session_io.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>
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
  // 1. Depth colormap endpoints & invalid depth = black
  {
    const auto near_c = wwc_viewer::depth_colormap_turbo(0.0f);
    const auto far_c = wwc_viewer::depth_colormap_turbo(1.0f);
    CHECK(near_c.r > near_c.b, "near depth is warm (R > B)");
    CHECK(far_c.b > far_c.r, "far depth is cool (B > R)");

    std::vector<float> dm = {0.0f, 1.0f, 5.0f, -1.0f};
    std::vector<std::uint8_t> rgb;
    wwc_viewer::colorize_depth_rgb24(dm.data(), 2, 2, 0.3f, 5.0f, rgb);
    CHECK(rgb.size() == 12u, "colorize output size");
    CHECK(rgb[0] == 0 && rgb[1] == 0 && rgb[2] == 0, "invalid 0.0 depth -> black");
    CHECK(rgb[9] == 0 && rgb[10] == 0 && rgb[11] == 0, "negative depth -> black");
  }

  // 2. Orbit camera finite matrix + zoom clamping
  {
    wwc_viewer::orbit_camera cam;
    cam.orbit(20.0f, -10.0f);
    cam.pan(5.0f, 5.0f);
    cam.zoom(2.0f);
    auto m = cam.view_proj_matrix(16.0f / 9.0f);
    bool all_finite = true;
    for (float v : m) {
      if (!std::isfinite(v)) all_finite = false;
    }
    CHECK(all_finite, "view_proj_matrix entries are finite");
  }

  // 3. Synthetic demo generators
  {
    std::vector<std::uint8_t> st, rgb;
    std::vector<float> dm;
    std::vector<wwc_viewer::point3f> cloud;
    wwc_viewer::generate_demo_stereo(160, 100, 0.5, st);
    wwc_viewer::generate_demo_rgb(160, 90, 0.5, rgb);
    wwc_viewer::generate_demo_depth_and_cloud(160, 100, 0.5, dm, cloud);
    CHECK(st.size() == 160u * 200u, "demo stereo size");
    CHECK(rgb.size() == 160u * 90u * 3u, "demo rgb size");
    CHECK(dm.size() == 160u * 100u && !cloud.empty(), "demo depth and cloud non-empty");
  }

  // 4. Gray-world AWB estimation on green-biased buffer
  {
    std::vector<std::uint8_t> img(16 * 16 * 3u);
    for (std::size_t i = 0; i < 16 * 16; ++i) {
      img[i * 3 + 0] = 60;
      img[i * 3 + 1] = 120;
      img[i * 3 + 2] = 60;
    }
    float wr = 0, wg = 0, wb = 0;
    CHECK(wwc_viewer::estimate_gray_world_wb(img.data(), 16, 16, wr, wg, wb), "awb succeeds");
    CHECK(std::fabs(wr - 2.0f) < 0.05f && std::fabs(wg - 1.0f) < 1e-4f &&
              std::fabs(wb - 2.0f) < 0.05f,
          "awb balances green cast");
  }

  // 5. Depth min/max and UV hover sampling
  {
    std::vector<float> dm = {0.0f, 0.8f, 2.5f, -1.0f};
    float mn = 0, mx = 0;
    CHECK(wwc_viewer::compute_depth_min_max(dm.data(), 2, 2, mn, mx), "depth min/max ok");
    CHECK(std::fabs(mn - 0.8f) < 1e-4f && std::fabs(mx - 2.5f) < 1e-4f, "depth min/max values");
    int px = -1, py = -1;
    const float z = wwc_viewer::sample_depth_at_uv(dm.data(), 2, 2, 0.75f, 0.25f, px, py);
    CHECK(px == 1 && py == 0 && std::fabs(z - 0.8f) < 1e-4f, "uv sample in-bounds");
    CHECK(wwc_viewer::sample_depth_at_uv(dm.data(), 2, 2, -0.1f, 0.5f, px, py) == 0.0f,
          "uv sample out-of-bounds");
  }

  // 6. Epipolar guide lines overlay + stacked-to-side-by-side rectified conversion
  {
    std::vector<std::uint8_t> stacked(4 * 6, 0);
    for (int i = 0; i < 12; ++i) stacked[i] = 40;        // left eye
    for (int i = 12; i < 24; ++i) stacked[i] = 200;      // right eye
    std::vector<std::uint8_t> sbs;
    wwc_viewer::stacked_mono8_to_side_by_side_rgb24(stacked.data(), 4, 3, sbs);
    CHECK(sbs.size() == 8u * 3u * 3u, "side-by-side rectified size");
    CHECK(sbs[0] == 40 && sbs[5 * 3] == 200, "side-by-side places L left and R right");

    std::vector<std::uint8_t> img(8 * 20 * 3u, 10);
    wwc_viewer::draw_epipolar_lines_rgb24(img.data(), 8, 20, 10);
    CHECK(img[10 * 8 * 3u + 1] == 200, "epipolar line drawn at y=10");
    CHECK(img[5 * 8 * 3u + 1] == 10, "non-line row untouched");
  }

  // 7. Selectable depth colormaps (all 5 modes)
  {
    const auto g_near = wwc_viewer::depth_colormap(0.0f, wwc_viewer::depth_colormap_mode::grayscale);
    const auto g_far = wwc_viewer::depth_colormap(1.0f, wwc_viewer::depth_colormap_mode::grayscale);
    CHECK(g_near.r == 255 && g_near.g == 255 && g_near.b == 255, "grayscale near is white");
    CHECK(g_far.r == 0 && g_far.g == 0 && g_far.b == 0, "grayscale far is black");

    const auto j_near = wwc_viewer::depth_colormap(0.0f, wwc_viewer::depth_colormap_mode::jet);
    const auto j_far = wwc_viewer::depth_colormap(1.0f, wwc_viewer::depth_colormap_mode::jet);
    CHECK(j_near.r > j_near.b, "jet near is warm");
    CHECK(j_far.b > j_far.r, "jet far is cool");

    const auto h_near = wwc_viewer::depth_colormap(0.0f, wwc_viewer::depth_colormap_mode::hot);
    const auto c_far = wwc_viewer::depth_colormap(1.0f, wwc_viewer::depth_colormap_mode::cold);
    CHECK(h_near.r == 255 && h_near.g == 255, "hot near is bright");
    CHECK(c_far.b > c_far.r, "cold far is blue");
  }

  // 8. Dynamic grid layout calculation
  {
    const auto g1 = wwc_viewer::compute_grid_layout(1, 1000.0f, 800.0f, 8.0f);
    CHECK(g1.cols == 1 && g1.rows == 1 && std::fabs(g1.tile_w - 1000.0f) < 1e-3f, "1-tile full");
    const auto g2 = wwc_viewer::compute_grid_layout(2, 1000.0f, 800.0f, 8.0f);
    CHECK(g2.cols == 2 && g2.rows == 1, "2-tile side-by-side");
    const auto g4 = wwc_viewer::compute_grid_layout(4, 1000.0f, 800.0f, 8.0f);
    CHECK(g4.cols == 2 && g4.rows == 2, "4-tile 2x2");
    const auto g5 = wwc_viewer::compute_grid_layout(5, 1000.0f, 800.0f, 8.0f);
    CHECK(g5.cols == 3 && g5.rows == 2, "5-tile 3x2");
  }

  // 9. 2D zoom/pan UV bounds & pixel samplers
  {
    wwc_viewer::tile_view_state tv;
    tv.apply_zoom(5.0f, 0.5f, 0.5f);
    CHECK(tv.zoom > 1.5f && tv.zoom <= 8.0f, "zoom increased");
    float u0 = 0, v0 = 0, u1 = 0, v1 = 0;
    tv.uv_bounds(u0, v0, u1, v1);
    CHECK(u0 >= 0.0f && u1 <= 1.0f && u1 > u0, "uv bounds clamped in [0,1]");
    float iu = 0, iv = 0;
    tv.screen_to_image_uv(0.5f, 0.5f, iu, iv);
    CHECK(std::fabs(iu - 0.5f) < 1e-3f && std::fabs(iv - 0.5f) < 1e-3f, "anchor preserved");
    tv.apply_pan(0.1f, -0.1f);
    tv.reset();
    CHECK(std::fabs(tv.zoom - 1.0f) < 1e-6f && tv.pan_u == 0.0f && tv.pan_v == 0.0f, "reset ok");

    std::vector<std::uint8_t> mono = {10, 20, 30, 40};
    int px = -1, py = -1;
    std::uint8_t mv = 0;
    CHECK(wwc_viewer::sample_mono_at_uv(mono.data(), 2, 2, 0.75f, 0.75f, px, py, mv), "mono sample");
    CHECK(px == 1 && py == 1 && mv == 40, "mono sample value");

    std::vector<std::uint8_t> rgb = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    wwc_viewer::rgb8 rv{};
    CHECK(wwc_viewer::sample_rgb_at_uv(rgb.data(), 2, 2, 0.25f, 0.75f, px, py, rv), "rgb sample");
    CHECK(px == 0 && py == 1 && rv.r == 7 && rv.g == 8 && rv.b == 9, "rgb sample value");
  }

  // 10. Rate tracker & timestamped snapshot prefix
  {
    wwc_viewer::rate_tracker rt(1.0);
    for (int i = 0; i <= 30; ++i) {
      rt.record(10.0 + i * (1.0 / 30.0));
    }
    const double hz = rt.hz(11.0);
    CHECK(std::fabs(hz - 30.0) < 0.5, "rate_tracker reports ~30 Hz");
    CHECK(rt.hz(13.0) == 0.0, "rate_tracker expires stale stream");

    const std::string pfx = wwc_viewer::format_snapshot_prefix("./", 1700000000);
    CHECK(pfx.rfind("./windwiz_", 0) == 0 && pfx.size() == std::string("./windwiz_YYYYMMDD_HHMMSS").size(),
          "snapshot prefix format");
  }

  // 11. 3D colored point cloud builder (depth colormap, left mono texture, flat)
  {
    std::vector<wwc_viewer::point3f> pts = {
        {0.0f, 0.0f, 1.0f},
        {0.5f, 0.0f, 2.0f},
    };
    std::vector<std::uint8_t> mono(100 * 100, 50);
    // Point 0 projects to (cx=50, cy=50); Point 1 projects to (100*0.5/2 + 50 = 75, 50)
    mono[50 * 100 + 50] = 200;
    mono[50 * 100 + 75] = 90;

    std::vector<wwc_viewer::colored_point3f> verts;
    wwc_viewer::build_colored_pointcloud(
        pts, wwc_viewer::cloud_color_mode::left_mono_texture,
        wwc_viewer::depth_colormap_mode::turbo, 0.5f, 5.0f,
        mono.data(), 100, 100, 100.0f, 100.0f, 50.0f, 50.0f, verts);
    CHECK(verts.size() == 2 && verts[0].r == 200 && verts[1].r == 90,
          "left_mono_texture samples projected rectified pixel");

    wwc_viewer::build_colored_pointcloud(
        pts, wwc_viewer::cloud_color_mode::flat,
        wwc_viewer::depth_colormap_mode::turbo, 0.5f, 5.0f,
        nullptr, 0, 0, 0.0f, 0.0f, 0.0f, 0.0f, verts);
    CHECK(verts[0].r == verts[1].r && verts[0].g == verts[1].g && verts[0].b == verts[1].b,
          "flat mode produces uniform color");

    wwc_viewer::build_colored_pointcloud(
        pts, wwc_viewer::cloud_color_mode::depth_colormap,
        wwc_viewer::depth_colormap_mode::grayscale, 1.0f, 2.0f,
        nullptr, 0, 0, 0.0f, 0.0f, 0.0f, 0.0f, verts);
    CHECK(verts[0].r > verts[1].r && verts[0].r == 255 && verts[1].r == 0,
          "depth_colormap honors selected colormap");
  }

  // 12. Floor grid, frustum geometry, 3D screen projection, picking & distance
  {
    std::vector<wwc_viewer::point3f> grid, frustum;
    wwc_viewer::build_floor_grid_lines(2.0f, 1.0f, 0.5f, 2.0f, grid);
    CHECK(grid.size() == 5u * 4u, "floor grid has (2n+1)*4 vertices");
    CHECK(std::fabs(grid[0].y - 0.5f) < 1e-6f, "floor grid y-level");

    wwc_viewer::build_frustum_lines(0.1f, 1.0f, 1.0f, 0.8f, frustum);
    CHECK(frustum.size() == 12u * 2u, "frustum has 12 line segments (24 vertices)");

    wwc_viewer::orbit_camera cam;
    cam.yaw_rad = 0.0f;
    cam.pitch_rad = 0.0f;
    cam.distance = 2.0f;
    cam.target = {0.0f, 0.0f, 2.0f};
    const auto vp = cam.view_proj_matrix(1.0f);

    std::vector<wwc_viewer::point3f> pts = {
        {0.0f, 0.0f, 2.0f},
        {1.0f, 0.0f, 2.0f},
    };
    float sx = 0.0f, sy = 0.0f, nz = 0.0f;
    CHECK(wwc_viewer::project_point_to_screen(pts[0], vp, 0.0f, 0.0f, 800.0f, 800.0f, sx, sy, nz),
          "center target projects to screen");
    CHECK(std::fabs(sx - 400.0f) < 1.0f && std::fabs(sy - 400.0f) < 1.0f,
          "target projects to viewport center");

    std::size_t picked = 99;
    CHECK(wwc_viewer::pick_nearest_point_3d(pts, vp, 0.0f, 0.0f, 800.0f, 800.0f,
                                            402.0f, 398.0f, 15.0f, picked) &&
              picked == 0,
          "pick_nearest_point_3d finds closest screen point");
    CHECK(std::fabs(wwc_viewer::distance_3d(pts[0], pts[1]) - 1.0f) < 1e-5f,
          "distance_3d computes Euclidean meters");
  }

  // 13. RGB-textured 3D point cloud sampling
  {
    std::vector<wwc_viewer::point3f> pts = {{0.0f, 0.0f, 1.0f}};
    std::vector<std::uint8_t> tex(10 * 10 * 3, 0);
    const std::size_t off = (5u * 10u + 5u) * 3u;
    tex[off + 0] = 12; tex[off + 1] = 34; tex[off + 2] = 56;
    std::vector<wwc_viewer::colored_point3f> verts;
    wwc_viewer::build_colored_pointcloud(
        pts, wwc_viewer::cloud_color_mode::rgb_texture,
        wwc_viewer::depth_colormap_mode::turbo, 0.5f, 5.0f,
        nullptr, 10, 10, 10.0f, 10.0f, 5.0f, 5.0f, verts, tex.data());
    CHECK(verts.size() == 1 && verts[0].r == 12 && verts[0].g == 34 && verts[0].b == 56,
          "rgb_texture samples projected aligned RGB pixel");
  }

  // 14. .wwc session_recorder & session_player round-trip, random-access seek, bad file rejection
  {
    const std::string rec_path = "./test_windwiz_session.wwc";
    wwc_viewer::session_recorder rec;
    CHECK(rec.open(rec_path), "session_recorder opens file");
    std::vector<std::uint8_t> st = {11, 22, 33, 44};
    std::vector<std::uint8_t> rgb = {1, 2, 3, 4, 5, 6};
    CHECK(rec.write_stereo(1000000000ULL, 1, 2, 2, st.data(), st.size()), "write_stereo ok");
    CHECK(rec.write_rgb(1033000000ULL, 2, 2, 1, rgb.data(), rgb.size()), "write_rgb ok");
    CHECK(rec.write_imu(1500000000ULL, 3, {0.1, 9.81, -0.2}, {0.01, -0.02, 0.03}), "write_imu ok");
    CHECK(rec.record_count() == 3 && rec.bytes_written() > 64, "record count & bytes tracked");
    rec.close();

    wwc_viewer::session_player ply;
    CHECK(ply.open(rec_path), "session_player opens valid .wwc");
    CHECK(ply.record_count() == 3, "player indexed 3 records");
    CHECK(std::fabs(ply.duration_sec() - 0.5) < 1e-6, "player duration is 0.5 s");

    wwc_viewer::session_record r;
    CHECK(ply.read_record(2, r) && r.type == wwc_viewer::session_record_type::imu &&
              std::fabs(r.imu.accel_mps2[1] - 9.81) < 1e-9 &&
              std::fabs(r.imu.gyro_rads[2] - 0.03) < 1e-9,
          "random-access read IMU record");
    CHECK(ply.read_record(0, r) && r.type == wwc_viewer::session_record_type::stereo &&
              r.width == 2 && r.height == 2 && r.payload == st,
          "random-access read Stereo record");
    CHECK(ply.read_record(1, r) && r.type == wwc_viewer::session_record_type::rgb &&
              r.payload == rgb,
          "random-access read RGB record");
    ply.close();

    // Reject invalid magic
    const std::string bad_path = "./test_windwiz_bad.wwc";
    {
      std::ofstream f(bad_path, std::ios::binary | std::ios::trunc);
      f << "NOT_A_WWC_FILE_123456";
    }
    CHECK(!ply.open(bad_path), "session_player rejects corrupt magic");
    std::remove(rec_path.c_str());
    std::remove(bad_path.c_str());
  }

  // 15. Upgraded orbit_camera presets, smooth interpolation, focus, and screen-space pan
  {
    wwc_viewer::orbit_camera cam;
    cam.set_preset(wwc_viewer::camera_preset::top);
    CHECK(cam.animating, "set_preset starts smooth animation");
    for (int i = 0; i < 120; ++i) cam.update(0.016f);
    CHECK(!cam.animating && cam.pitch_rad < -1.3f, "top preset converges smoothly");

    // In top-down view, vertical pan (+dy) should move target along +Z (screen-space up), not just Y
    const float z0 = cam.target[2];
    cam.pan(0.0f, 100.0f);
    CHECK(cam.target[2] > z0 + 0.1f, "top-down vertical pan moves along screen-space Z");

    cam.focus_on(wwc_viewer::point3f{0.5f, -0.2f, 2.0f});
    for (int i = 0; i < 120; ++i) cam.update(0.016f);
    CHECK(std::fabs(cam.target[0] - 0.5f) < 1e-2f && std::fabs(cam.target[2] - 2.0f) < 1e-2f,
          "focus_on converges target onto clicked 3D point");
  }

  // 16. Solid depth triangle mesh builder with discontinuity culling
  {
    // 4x4 flat plane at z = 1.5 m -> 16 vertices, 3x3 quads -> 18 triangles (54 indices)
    std::vector<float> flat(16, 1.5f);
    std::vector<wwc_viewer::colored_point3f> verts;
    std::vector<std::uint32_t> idx;
    wwc_viewer::build_depth_mesh(flat.data(), 4, 4,
                                 wwc_viewer::cloud_color_mode::flat,
                                 wwc_viewer::depth_colormap_mode::turbo,
                                 0.3f, 6.0f, 0.3f, 6.0f, nullptr, nullptr,
                                 200.0f, 200.0f, 2.0f, 2.0f, 1, verts, idx);
    CHECK(verts.size() == 16 && idx.size() == 54,
          "build_depth_mesh emits 2 triangles per continuous quad");

    // Step discontinuity: left half at 1.0 m, right half at 3.0 m -> seam column culled
    std::vector<float> step_dm(16, 1.0f);
    for (int y = 0; y < 4; ++y) {
      step_dm[y * 4 + 2] = 3.0f;
      step_dm[y * 4 + 3] = 3.0f;
    }
    wwc_viewer::build_depth_mesh(step_dm.data(), 4, 4,
                                 wwc_viewer::cloud_color_mode::depth_colormap,
                                 wwc_viewer::depth_colormap_mode::turbo,
                                 0.3f, 6.0f, 0.3f, 6.0f, nullptr, nullptr,
                                 200.0f, 200.0f, 2.0f, 2.0f, 1, verts, idx);
    // 2 intact columns of 3 quads = 6 quads = 12 triangles = 36 indices
    CHECK(idx.size() == 36, "build_depth_mesh culls triangles across large depth jumps");
  }

  // Language lookup, locale, preference, and status translation
  {
    using wwc_viewer::language;
    wwc_viewer::set_language(language::en);
    CHECK(std::string(wwc_viewer::tr("Stereo Module")) == "Stereo Module", "English lookup is identity");
    wwc_viewer::set_language(language::zh);
    CHECK(std::string(wwc_viewer::tr("Stereo Module")) == "双目模组", "Chinese lookup");
    CHECK(std::string(wwc_viewer::tr("not-a-real-key")) == "not-a-real-key", "missing key falls back");
    CHECK(wwc_viewer::tr_id("Refresh", "refresh_dev") == "刷新###refresh_dev", "stable widget id");

    language parsed = language::en;
    CHECK(wwc_viewer::parse_language_token("zh-CN", parsed) && parsed == language::zh, "parse zh-CN");
    CHECK(wwc_viewer::parse_language_token("EN", parsed) && parsed == language::en, "parse EN");
    CHECK(!wwc_viewer::parse_language_token("fr", parsed), "reject unsupported token");

    CHECK(wwc_viewer::language_from_locale("zh_CN.UTF-8") == language::zh, "locale zh_CN");
    CHECK(wwc_viewer::language_from_locale("zh_TW.UTF-8") == language::en, "locale zh_TW stays English");
    CHECK(wwc_viewer::language_from_locale("en_US.UTF-8") == language::en, "locale en_US");

    const std::string pref = "./windwiz_cam_viewer_lang_test";
    std::remove(pref.c_str());
    CHECK(wwc_viewer::save_language_preference(language::zh, pref), "save preference");
    language loaded = language::en;
    CHECK(wwc_viewer::load_language_preference(loaded, pref) && loaded == language::zh, "load preference");
    std::remove(pref.c_str());

    wwc_viewer::language_request req;
    req.specified = true;
    req.raw = "zh";
    bool unsupported = true;
    CHECK(wwc_viewer::resolve_startup_language(req, &unsupported) == language::zh && !unsupported,
          "CLI zh wins");
    req.raw = "fr";
    CHECK(wwc_viewer::resolve_startup_language(req, &unsupported) == language::en && unsupported,
          "unsupported CLI falls back to English");

    wwc_viewer::set_language(language::zh);
    CHECK(wwc_viewer::translate_status("Demo mode active") == "演示模式已启用", "exact status");
    CHECK(wwc_viewer::translate_status("Found 1 device(s)") == "发现 1 个设备", "counted status one");
    CHECK(wwc_viewer::translate_status("Found 2 device(s)") == "发现 2 个设备", "counted status");
    CHECK(wwc_viewer::translate_status("Profile error: boom") == "配置错误: boom", "prefix keeps detail");
    CHECK(wwc_viewer::translate_status("Profile path is empty") == "配置路径为空", "empty profile path");
    CHECK(wwc_viewer::translate_status("Profile error: invalid_argument: cannot open profile: ") ==
              "配置错误: 参数无效: 无法打开配置: ",
          "profile open error is translated");
    CHECK(wwc_viewer::translate_status("Applied Default") == "已应用 默认", "applied preset status");
    CHECK(std::string(wwc_viewer::tr("Session##wwc")) == "会话##wwc", "session label translated");
    CHECK(std::strchr(wwc_viewer::tr("Stereo Module"), '?') == nullptr, "Chinese text has no question mark");
    CHECK(std::strchr(wwc_viewer::tr("相机标定"), '?') == nullptr, "fallback key has no question mark");
    wwc_viewer::set_language(language::en);
  }

  if (g_fail == 0) {
    std::cout << "test_viewer_utils ok" << std::endl;
    return 0;
  }
  return 1;
}
