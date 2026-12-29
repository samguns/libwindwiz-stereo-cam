// SPDX-License-Identifier: Apache-2.0

#include "calibration_modal.hpp"
#include "gl_texture.hpp"
#include "i18n.hpp"
#include "pointcloud_gl.hpp"
#include "rs_ui_style.hpp"
#include "stream_controller.hpp"
#include "viewer_utils.hpp"
#include "viewport_2d.hpp"
#include "viewer_source.hpp"

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <iostream>
#include <memory>
#include <string>
#include <vector>


#define WWC_SOURCE_ALIASES \
    [[maybe_unused]] auto& ctrl = *source->controller; \
    [[maybe_unused]] auto& stereo_cfg = source->stereo_cfg; \
    [[maybe_unused]] auto& rgb_cfg = source->rgb_cfg; \
    [[maybe_unused]] auto& imu_cfg = source->imu_cfg; \
    [[maybe_unused]] auto& depth_vis_min = source->depth_vis_min; \
    [[maybe_unused]] auto& depth_vis_max = source->depth_vis_max; \
    [[maybe_unused]] auto& depth_auto_range = source->depth_auto_range; \
    [[maybe_unused]] auto& depth_cur_min = source->depth_cur_min; \
    [[maybe_unused]] auto& depth_cur_max = source->depth_cur_max; \
    [[maybe_unused]] auto& cmap_idx = source->cmap_idx; \
    [[maybe_unused]] auto& epipolar_lines = source->epipolar_lines; \
    [[maybe_unused]] auto& stereo_res_idx = source->stereo_res_idx; \
    [[maybe_unused]] auto& rgb_res_idx = source->rgb_res_idx; \
    [[maybe_unused]] auto& stereo_exp = source->stereo_exp; \
    [[maybe_unused]] auto& stereo_gain = source->stereo_gain; \
    [[maybe_unused]] auto& rgb_exp = source->rgb_exp; \
    [[maybe_unused]] auto& rgb_gain = source->rgb_gain; \
    [[maybe_unused]] auto& maximized_tile = source->maximized_tile; \
    [[maybe_unused]] auto& cloud_color_idx = source->cloud_color_idx; \
    [[maybe_unused]] auto& cloud_frozen = source->cloud_frozen; \
    [[maybe_unused]] auto& auto_wb_pending = source->auto_wb_pending; \
    [[maybe_unused]] auto& align_params = source->align_params; \
    [[maybe_unused]] auto& tile_views = source->tile_views; \
    [[maybe_unused]] auto& profile_buf = source->profile_buf; \
    [[maybe_unused]] auto& session_buf = source->session_buf; \
    [[maybe_unused]] auto& calib_modal = source->calib_modal; \
    [[maybe_unused]] auto& snap_msg = source->snap_msg; \
    [[maybe_unused]] auto& stereo_tex = source->stereo_tex; \
    [[maybe_unused]] auto& rect_tex = source->rect_tex; \
    [[maybe_unused]] auto& rgb_tex = source->rgb_tex; \
    [[maybe_unused]] auto& depth_tex = source->depth_tex; \
    [[maybe_unused]] auto& stereo_mono = source->stereo_mono; \
    [[maybe_unused]] auto& stereo_rgb24 = source->stereo_rgb24; \
    [[maybe_unused]] auto& rect_mono = source->rect_mono; \
    [[maybe_unused]] auto& rect_rgb24 = source->rect_rgb24; \
    [[maybe_unused]] auto& rgb_rgb24 = source->rgb_rgb24; \
    [[maybe_unused]] auto& depth_rgb24 = source->depth_rgb24; \
    [[maybe_unused]] auto& aligned_rgb = source->aligned_rgb; \
    [[maybe_unused]] auto& frozen_aligned_rgb = source->frozen_aligned_rgb; \
    [[maybe_unused]] auto& depth_m = source->depth_m; \
    [[maybe_unused]] auto& frozen_depth_m = source->frozen_depth_m; \
    [[maybe_unused]] auto& frozen_dw = source->frozen_dw; \
    [[maybe_unused]] auto& frozen_dh = source->frozen_dh; \
    [[maybe_unused]] auto& cloud = source->cloud; \
    [[maybe_unused]] auto& frozen_cloud = source->frozen_cloud; \
    [[maybe_unused]] auto& frozen_rect_left = source->frozen_rect_left; \
    [[maybe_unused]] auto& frozen_eye_w = source->frozen_eye_w; \
    [[maybe_unused]] auto& frozen_eye_h = source->frozen_eye_h; \
    [[maybe_unused]] auto& cloud_vertices = source->cloud_vertices; \
    [[maybe_unused]] auto& cloud_indices = source->cloud_indices; \
    [[maybe_unused]] auto& sw = source->sw; [[maybe_unused]] auto& sh = source->sh; \
    [[maybe_unused]] auto& rect_w = source->rect_w; [[maybe_unused]] auto& rect_h = source->rect_h; \
    [[maybe_unused]] auto& rw = source->rw; [[maybe_unused]] auto& rh = source->rh; \
    [[maybe_unused]] auto& dw = source->dw; [[maybe_unused]] auto& dh = source->dh; \
    [[maybe_unused]] auto& aw = source->aw; [[maybe_unused]] auto& ah = source->ah; \
    [[maybe_unused]] auto& gen_stereo = source->gen_stereo; [[maybe_unused]] auto& gen_rgb = source->gen_rgb; \
    [[maybe_unused]] auto& gen_depth = source->gen_depth; [[maybe_unused]] auto& gen_aligned = source->gen_aligned; \
    [[maybe_unused]] auto& gen_rect = source->gen_rect; \
    [[maybe_unused]] auto& last_cmap_idx = source->last_cmap_idx; \
    [[maybe_unused]] auto& last_vis_min = source->last_vis_min; [[maybe_unused]] auto& last_vis_max = source->last_vis_max; \
    [[maybe_unused]] auto& last_epipolar = source->last_epipolar; \
    [[maybe_unused]] auto& last_cloud_color_idx = source->last_cloud_color_idx; \
    [[maybe_unused]] auto& last_cloud_frozen = source->last_cloud_frozen; \
    [[maybe_unused]] auto& last_render_3d_mesh = source->last_render_3d_mesh; \
    [[maybe_unused]] auto& stereo_tex_dirty = source->stereo_tex_dirty; \
    [[maybe_unused]] auto& rgb_tex_dirty = source->rgb_tex_dirty; \
    [[maybe_unused]] auto& depth_tex_dirty = source->depth_tex_dirty; \
    [[maybe_unused]] auto& rect_tex_dirty = source->rect_tex_dirty; \
    [[maybe_unused]] auto& vbo_dirty = source->vbo_dirty; \
    [[maybe_unused]] auto& imu_hist = source->imu_hist; \
    [[maybe_unused]] auto& st_m = source->st_m; [[maybe_unused]] auto& rgb_m = source->rgb_m; [[maybe_unused]] auto& dp_m = source->dp_m; \
    [[maybe_unused]] auto& imu_hz = source->imu_hz;

#define WWC_DEPTH_ALIASES \
    [[maybe_unused]] auto& depth_cfg = source->depth_cfg; \
    [[maybe_unused]] auto& pc_cfg = source->pc_cfg; \
    [[maybe_unused]] auto& depth_preset_idx = source->depth_preset_idx; \
    [[maybe_unused]] auto& preset_path_buf = source->preset_path_buf; \
    [[maybe_unused]] auto& preset_msg = source->preset_msg;

int main(int argc, char** argv) {
  bool demo_mode = false;
  std::string profile_path;
  std::string out_dir = ".";
  wwc_viewer::language_request lang_req;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--demo") demo_mode = true;
    else if (arg == "--profile" && i + 1 < argc) profile_path = argv[++i];
    else if (arg == "--out-dir" && i + 1 < argc) out_dir = argv[++i];
    else if (arg == "--lang") {
      lang_req.specified = true;
      if (i + 1 < argc) lang_req.raw = argv[++i];
    } else if (arg == "--help" || arg == "-h") {
      std::cout << "Usage: windwiz-cam-viewer [--demo] [--profile <profile.json>] "
                   "[--out-dir .] [--lang <en|zh>]\n";
      return 0;
    }
  }

  bool unsupported_lang = false;
  wwc_viewer::set_language(wwc_viewer::resolve_startup_language(lang_req, &unsupported_lang));

  if (!glfwInit()) {
    std::cerr << "Failed to initialize GLFW (is a display available?)\n";
    return 1;
  }

  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
  GLFWwindow* window =
      glfwCreateWindow(1440, 860, "WindWiz Stereo Camera Viewer", nullptr, nullptr);
  if (!window) {
    glfwTerminate();
    std::cerr << "Failed to create GLFW window\n";
    return 1;
  }
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);

  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  wwc_viewer::set_cjk_font_available(wwc_viewer::load_realsense_font(15.0f));
  wwc_viewer::apply_realsense_theme();
  ImGui_ImplGlfw_InitForOpenGL(window, true);
  ImGui_ImplOpenGL3_Init("#version 130");

  std::vector<std::unique_ptr<wwc_viewer::viewer_source>> sources;
  int next_source_id = 1;
  wwc_viewer::stream_controller discovery(demo_mode, "");
  auto make_source = [&](const wwc::device_info* device, const std::string& profile) {
    auto src = std::make_unique<wwc_viewer::viewer_source>();
    src->id = next_source_id++;
    src->controller = std::make_unique<wwc_viewer::stream_controller>(demo_mode, profile);
    src->controller->set_wake_callback([]() { glfwPostEmptyEvent(); });
    if (device) src->controller->bind_device(*device);
    src->stereo_cfg.fps = 50;
    src->rgb_cfg.fps = 25;
    src->rgb_cfg.wb_r = 1.54f;
    src->rgb_cfg.wb_g = 1.0f;
    src->rgb_cfg.wb_b = 1.68f;
#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
    src->depth_cfg.sgbm.downscale = 2;
    src->controller->update_depth_config(src->depth_cfg, src->pc_cfg);
#endif
    src->auto_wb_pending = !demo_mode;
    src->align_params.tx_m = -0.5f * static_cast<float>(src->controller->depth_baseline_m());
    src->controller->set_rgb_align_params(src->align_params);
    std::strncpy(src->profile_buf, profile.c_str(), sizeof(src->profile_buf) - 1);
    if (src->id > 1) {
      const std::string session = "./windwiz_session_" + std::to_string(src->id) + ".wwc";
      std::strncpy(src->session_buf, session.c_str(), sizeof(src->session_buf) - 1);
    }
    src->last_epipolar = !src->epipolar_lines;
    if (demo_mode) {
      src->controller->set_stereo(true, src->stereo_cfg);
      src->controller->set_rgb(true, src->rgb_cfg);
      src->controller->set_imu(true, src->imu_cfg);
      src->controller->set_depth(true);
    }
    return src;
  };
  // RealSense Viewer selects the first connected device as the default source.
  if (!discovery.devices().empty()) {
    sources.push_back(make_source(&discovery.devices().front(), profile_path));
  } else {
    sources.push_back(make_source(nullptr, profile_path));
  }

  float point_size = 2.0f;
  int active_tab = 0;  // 0 = 2D, 1 = 3D
  bool render_3d_mesh = true;
  bool show_3d_grid = true;
  bool show_3d_frustum = true;
  bool show_3d_axes = true;
  bool ruler_mode = false;
  bool has_ruler_a = false;
  bool has_ruler_b = false;
  wwc_viewer::point3f ruler_a{};
  wwc_viewer::point3f ruler_b{};
  wwc_viewer::orbit_camera cam;
  wwc_viewer::pointcloud_renderer pc_renderer;
  int source_to_remove = -1;
  bool cam_dragging = false;
  double last_loop_t = glfwGetTime();

  while (!glfwWindowShouldClose(window)) {
    // Event-driven wake (smooth 60 Hz responsiveness for live streams & 3D orbit)
    glfwWaitEventsTimeout(cam.animating ? 0.008 : 0.016);
    const double now_t = glfwGetTime();
    const float dt_s = static_cast<float>(std::max(0.001, std::min(0.1, now_t - last_loop_t)));
    last_loop_t = now_t;
    cam.update(dt_s);

    discovery.poll_hotplug();
    for (auto& source : sources) {
      WWC_SOURCE_ALIASES
#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
      WWC_DEPTH_ALIASES
#endif
    ctrl.poll_hotplug();
    ctrl.playback_tick();
    if (ctrl.poll_resolution_watchdog()) {
      stereo_cfg = ctrl.active_stereo_cfg();
      rgb_cfg = ctrl.active_rgb_cfg();
      stereo_res_idx = (stereo_cfg.eye_width >= 1280) ? 1 : 0;
      rgb_res_idx = (rgb_cfg.width >= 1920) ? 1 : 0;
    }

    const bool need_cloud = (active_tab == 1 && !cloud_frozen && (!render_3d_mesh || ruler_mode));
    const bool need_align = (active_tab == 1 && !cloud_frozen && cloud_color_idx == 3);
    ctrl.set_compute_hints(need_cloud, need_align);

    const auto cmap_mode = static_cast<wwc_viewer::depth_colormap_mode>(cmap_idx);

    // Pull ONLY newly arrived frames from controller (zero redundant copies / uploads)
    const bool new_stereo = ctrl.copy_stereo_if_new(gen_stereo, stereo_mono, sw, sh);
    const bool new_rgb = ctrl.copy_rgb_if_new(gen_rgb, rgb_rgb24, rw, rh);
    const bool new_depth = ctrl.copy_depth_and_cloud_if_new(gen_depth, depth_m, dw, dh, cloud);
    const bool new_aligned = ctrl.copy_aligned_rgb_if_new(gen_aligned, aligned_rgb, aw, ah);
    const bool new_rect = ctrl.copy_rectified_if_new(gen_rect, rect_mono, rect_w, rect_h);

    if (new_stereo) stereo_tex_dirty = true;
    if (new_rgb) {
      rgb_tex_dirty = true;
      if (auto_wb_pending && !rgb_rgb24.empty() && rw > 0 && rh > 0) {
        float dr = 1.0f, dg = 1.0f, db = 1.0f;
        if (wwc_viewer::estimate_gray_world_wb(rgb_rgb24.data(), rw, rh, dr, dg, db)) {
          auto_wb_pending = false;
          if (std::fabs(dr - 1.0f) > 0.08f || std::fabs(db - 1.0f) > 0.08f) {
            rgb_cfg.wb_r = std::max(0.5f, std::min(3.0f, rgb_cfg.wb_r * dr));
            rgb_cfg.wb_g = 1.0f;
            rgb_cfg.wb_b = std::max(0.5f, std::min(3.0f, rgb_cfg.wb_b * db));
            ctrl.reconfigure_rgb(rgb_cfg);
          }
        }
      }
    }
    if (new_depth) {
      depth_tex_dirty = true;
      if (wwc_viewer::compute_depth_min_max(depth_m.data(), dw, dh, depth_cur_min, depth_cur_max)) {
        if (depth_auto_range && depth_cur_max > depth_cur_min + 0.05f) {
          depth_vis_min = depth_cur_min;
          depth_vis_max = depth_cur_max;
        }
      }
      if (!cloud_frozen) vbo_dirty = true;
    }
    if (new_aligned) {
      if (!cloud_frozen) vbo_dirty = true;
    }
    if (new_rect) {
      rect_tex_dirty = true;
      if (!cloud_frozen) vbo_dirty = true;
    }

    if (cmap_idx != last_cmap_idx || depth_vis_min != last_vis_min || depth_vis_max != last_vis_max) {
      depth_tex_dirty = true;
      vbo_dirty = true;
      last_cmap_idx = cmap_idx;
      last_vis_min = depth_vis_min;
      last_vis_max = depth_vis_max;
    }
    if (epipolar_lines != last_epipolar) {
      rect_tex_dirty = true;
      last_epipolar = epipolar_lines;
    }
    if (cloud_color_idx != last_cloud_color_idx || cloud_frozen != last_cloud_frozen ||
        render_3d_mesh != last_render_3d_mesh) {
      vbo_dirty = true;
      last_cloud_color_idx = cloud_color_idx;
      last_cloud_frozen = cloud_frozen;
      last_render_3d_mesh = render_3d_mesh;
    }

    // Only convert and upload 2D textures when on the 2D tab and data/params actually changed
    if (active_tab == 0) {
      if (stereo_tex_dirty && !stereo_mono.empty()) {
        wwc_viewer::mono8_to_rgb24(stereo_mono.data(), sw, sh, stereo_rgb24);
        stereo_tex.upload_rgb24(stereo_rgb24.data(), sw, sh);
        stereo_tex_dirty = false;
      }
      if (rgb_tex_dirty && !rgb_rgb24.empty()) {
        rgb_tex.upload_rgb24(rgb_rgb24.data(), rw, rh);
        rgb_tex_dirty = false;
      }
      if ((depth_tex_dirty || !depth_tex.valid()) && !depth_m.empty()) {
        wwc_viewer::colorize_depth_rgb24(depth_m.data(), dw, dh,
                                         depth_vis_min, depth_vis_max, depth_rgb24, cmap_mode);
        depth_tex.upload_rgb24(depth_rgb24.data(), dw, dh);
        depth_tex_dirty = false;
      }
      if ((rect_tex_dirty || !rect_tex.valid()) && !rect_mono.empty() && rect_h >= 2) {
        const int eye_w = rect_w;
        const int eye_h = rect_h / 2;
        wwc_viewer::stacked_mono8_to_side_by_side_rgb24(rect_mono.data(), eye_w, eye_h, rect_rgb24);
        if (epipolar_lines) {
          wwc_viewer::draw_epipolar_lines_rgb24(rect_rgb24.data(), eye_w * 2, eye_h, 40);
        }
        rect_tex.upload_rgb24(rect_rgb24.data(), eye_w * 2, eye_h);
        rect_tex_dirty = false;
      }
    }
    imu_hist = ctrl.copy_imu();
    st_m = ctrl.stereo_metrics();
    rgb_m = ctrl.rgb_metrics();
    dp_m = ctrl.depth_metrics();
    imu_hz = ctrl.imu_rate_hz();

    }

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    const ImGuiIO& io = ImGui::GetIO();
    const float sidebar_w =
        (wwc_viewer::current_language() == wwc_viewer::language::zh) ? 380.0f : 340.0f;
    const float top_bar_h = 44.0f;

    // Left sidebar (RealSense Viewer style)
    ImGui::SetNextWindowPos(ImVec2(0, 0), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(sidebar_w, io.DisplaySize.y), ImGuiCond_Always);
    ImGui::Begin("Controls", nullptr,
                 ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                     ImGuiWindowFlags_NoTitleBar);

    // RealSense Viewer style: Add Source lists connected cameras that are not yet shown.
    {
      std::vector<const wwc::device_info*> available;
      for (const auto& d : discovery.devices()) {
        bool shown = false;
        for (const auto& source : sources) {
          if (source->controller->is_playback_open()) continue;
          if (wwc_viewer::stream_controller::same_device(source->controller->bound_device(), d) &&
              (source->controller->bound_device().stereo_node == d.stereo_node ||
               !source->controller->bound_device().product_serial.empty() ||
               !d.usb_port_id.empty())) {
            // An unbound placeholder does not hide a connected camera.
            const auto& bound = source->controller->bound_device();
            if (!bound.stereo_node.empty() || !bound.rgb_node.empty() || !bound.imu_node.empty()) shown = true;
          }
        }
        if (!shown) available.push_back(&d);
      }
      char add_label[64];
      std::snprintf(add_label, sizeof(add_label), wwc_viewer::tr("+  Add Source (%zu available)"), available.size());
      const std::string add_btn = std::string(add_label) + "###add_source_btn";
      if (ImGui::Button(add_btn.c_str(), ImVec2(-1.0f, 0.0f))) ImGui::OpenPopup("add_source");
      if (ImGui::BeginPopup("add_source")) {
        for (std::size_t i = 0; i < available.size(); ++i) {
          const auto& d = *available[i];
          const std::string serial = d.product_serial.empty() ? d.serial : d.product_serial;
          std::string line = (d.device_model.empty() ? std::string("WindWiz Stereo Camera") : d.device_model);
          line += " (USB";
          if (d.usb_speed_mbps >= 4800.0) line += " 3.0";
          line += std::string(") ") + wwc_viewer::tr("S/N ") + serial;
          if (!d.usb_port_id.empty()) line += std::string("  ") + wwc_viewer::tr("port ") + d.usb_port_id;
          ImGui::PushID(static_cast<int>(i));
          if (ImGui::Selectable(line.c_str())) {
            const bool placeholder = sources.size() == 1 &&
                sources.front()->controller->bound_device().stereo_node.empty() &&
                sources.front()->controller->bound_device().rgb_node.empty() &&
                sources.front()->controller->bound_device().imu_node.empty() &&
                !sources.front()->controller->is_playback_open() && !demo_mode;
            if (placeholder) {
              sources.front()->controller->bind_device(d);
            } else {
              sources.push_back(make_source(&d, profile_path));
            }
          }
          ImGui::PopID();
        }
        if (!available.empty()) ImGui::Separator();
        if (ImGui::Selectable(wwc_viewer::tr("Load Recorded Sequence"))) {
          auto src = make_source(nullptr, "");
          src->controller->open_playback(src->session_buf);
          sources.push_back(std::move(src));
        }
        ImGui::EndPopup();
      }
      ImGui::Spacing();
    }

    for (auto& source : sources) {
    ImGui::PushID(source->id);
    WWC_SOURCE_ALIASES
#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
    WWC_DEPTH_ALIASES
#endif

    // Device identity card
    ImGui::BeginChild("DeviceCard", ImVec2(0, 90.0f), true, ImGuiWindowFlags_NoScrollbar);
    const auto& bound_device = ctrl.bound_device();
    const bool dev_ok = ctrl.is_playback_open() || !bound_device.stereo_node.empty() ||
                        !bound_device.rgb_node.empty() || !bound_device.imu_node.empty() ||
                        (demo_mode && !ctrl.devices().empty());
    wwc_viewer::draw_status_dot(
        dev_ok ? IM_COL32(0, 208, 132, 255) : IM_COL32(235, 160, 40, 255), 4.5f);
    ImGui::SameLine(0.0f, 6.0f);
    if (dev_ok) {
      const auto& d = demo_mode ? ctrl.devices().front() : bound_device;
      if (ctrl.is_playback_open()) {
        ImGui::Text("%s", wwc_viewer::tr("Recorded Sequence"));
      } else {
        ImGui::Text("%s", d.device_model.empty() ? "WindWiz Stereo Camera" : d.device_model.c_str());
      }
      char usb_badge[24];
      if (d.usb_speed_mbps >= 4800.0) {
        std::snprintf(usb_badge, sizeof(usb_badge), "USB 3.0");
      } else if (d.usb_speed_mbps > 0.0) {
        std::snprintf(usb_badge, sizeof(usb_badge), "USB %.0fM", d.usb_speed_mbps);
      } else {
        std::snprintf(usb_badge, sizeof(usb_badge), "USB");
      }
      const float bw = ImGui::CalcTextSize(usb_badge).x;
      ImGui::SameLine(std::max(ImGui::GetCursorPosX() + 6.0f,
                               ImGui::GetWindowContentRegionMax().x - bw - 28.0f));
      ImGui::TextDisabled("%s", usb_badge);
      ImGui::SameLine(ImGui::GetWindowContentRegionMax().x - 22.0f);
      if (ImGui::SmallButton("X##remove_source")) source_to_remove = source->id;
      if (ImGui::IsItemHovered()) {
        ImGui::SetTooltip("%s", wwc_viewer::tr("Remove selected device from current view\n(can be restored by clicking Add Source)"));
      }
      ImGui::TextDisabled(wwc_viewer::tr("S/N %s  ·  FW %s"),
                          d.product_serial.empty() ? d.serial.c_str() : d.product_serial.c_str(),
                          d.firmware_version.empty() ? "-" : d.firmware_version.c_str());
    } else {
      ImGui::Text("%s", wwc_viewer::tr("No WindWiz Device"));
      ImGui::TextDisabled("%s", wwc_viewer::tr("Connect USB 3.0 camera"));
    }
    if (ImGui::SmallButton(wwc_viewer::tr_id("Refresh", "refresh_dev").c_str())) {
      ctrl.refresh_devices();
      discovery.refresh_devices();
    }
    ImGui::SameLine();
    if (ImGui::SmallButton(wwc_viewer::tr_id("Device & Calibration...", "dev_calib").c_str())) calib_modal.open_requested = true;
    ImGui::EndChild();

    const std::string status_str = ctrl.status();
    if (!status_str.empty() && status_str.rfind("Loaded profile:", 0) != 0) {
      const std::string shown_status = wwc_viewer::translate_status(status_str);
      ImGui::TextWrapped("%s", shown_status.c_str());
    }
    if (unsupported_lang) {
      ImGui::TextWrapped("%s", wwc_viewer::tr(
          "Unsupported language. Available languages: English, Simplified Chinese."));
    }
    if (wwc_viewer::current_language() == wwc_viewer::language::zh &&
        !wwc_viewer::cjk_font_available()) {
      ImGui::TextWrapped("%s", wwc_viewer::tr("Chinese text cannot be displayed fully on this host."));
    }

    // Sensor Module Cards with RealSense-style pill toggle switches
    ImGui::BeginChild("ModulesCard", ImVec2(0, 148.0f), true, ImGuiWindowFlags_NoScrollbar);
    const float switch_x = ImGui::GetWindowContentRegionMax().x - 34.0f;

    // 1. Stereo Module
    {
      bool st_on = ctrl.stereo_running();
      wwc_viewer::draw_status_dot(
          st_on ? IM_COL32(0, 208, 132, 255) : IM_COL32(90, 100, 118, 255), 3.8f);
      ImGui::SameLine(0.0f, 5.0f);
      ImGui::Text("%s", wwc_viewer::tr("Stereo Module"));
      ImGui::SameLine(148.0f);
      ImGui::SetNextItemWidth(92.0f);
      const char* stereo_res_items[] = {"640x400", "1280x800"};
      if (ImGui::Combo("##st_res", &stereo_res_idx, stereo_res_items, 2)) {
        stereo_cfg.eye_width = (stereo_res_idx == 0) ? 640 : 1280;
        stereo_cfg.eye_height = (stereo_res_idx == 0) ? 400 : 800;
        ctrl.reconfigure_stereo(stereo_cfg);
        stereo_cfg = ctrl.active_stereo_cfg();
        stereo_res_idx = (stereo_cfg.eye_width >= 1280) ? 1 : 0;
      }
      ImGui::SameLine(switch_x);
      if (wwc_viewer::draw_toggle_switch("##sw_stereo", &st_on)) ctrl.set_stereo(st_on, stereo_cfg);
    }

    // 2. RGB Camera
    if (!ctrl.bound_device().rgb_node.empty() || ctrl.is_playback_open()) {
      bool rg_on = ctrl.rgb_running();
      wwc_viewer::draw_status_dot(
          rg_on ? IM_COL32(0, 208, 132, 255) : IM_COL32(90, 100, 118, 255), 3.8f);
      ImGui::SameLine(0.0f, 5.0f);
      ImGui::Text("%s", wwc_viewer::tr("RGB Camera"));
      ImGui::SameLine(148.0f);
      ImGui::SetNextItemWidth(92.0f);
      const char* rgb_res_items[] = {"960x540", "1920x1080"};
      if (ImGui::Combo("##rgb_res", &rgb_res_idx, rgb_res_items, 2)) {
        rgb_cfg.width = (rgb_res_idx == 0) ? 960 : 1920;
        rgb_cfg.height = (rgb_res_idx == 0) ? 540 : 1080;
        rgb_cfg.fps = (rgb_res_idx == 0) ? 25 : 30;
        ctrl.reconfigure_rgb(rgb_cfg);
        rgb_cfg = ctrl.active_rgb_cfg();
        rgb_res_idx = (rgb_cfg.width >= 1920) ? 1 : 0;
      }
      ImGui::SameLine(switch_x);
      if (wwc_viewer::draw_toggle_switch("##sw_rgb", &rg_on)) ctrl.set_rgb(rg_on, rgb_cfg);
    }

    // 3. Motion Module (IMU)
    {
      bool im_on = ctrl.imu_running();
      wwc_viewer::draw_status_dot(
          im_on ? IM_COL32(245, 166, 35, 255) : IM_COL32(90, 100, 118, 255), 3.8f);
      ImGui::SameLine(0.0f, 5.0f);
      ImGui::Text("%s", wwc_viewer::tr("Motion Module"));
      ImGui::SameLine(148.0f);
      if (im_on && imu_hz > 1.0) {
        ImGui::TextDisabled("%.0f Hz", imu_hz);
      } else {
        ImGui::TextDisabled("~1000 Hz");
      }
      ImGui::SameLine(switch_x);
      if (wwc_viewer::draw_toggle_switch("##sw_imu", &im_on)) ctrl.set_imu(im_on, imu_cfg);
    }

    // 4. Depth & Point Cloud
    {
      bool dp_on = ctrl.depth_running();
      wwc_viewer::draw_status_dot(
          dp_on ? IM_COL32(0, 168, 232, 255) : IM_COL32(90, 100, 118, 255), 3.8f);
      ImGui::SameLine(0.0f, 5.0f);
      ImGui::Text("%s", wwc_viewer::tr("Depth & Cloud"));
      ImGui::SameLine(148.0f);
      if (dp_on && ctrl.depth_latency_ms() > 0.1) {
        ImGui::TextDisabled("%.0f ms", ctrl.depth_latency_ms());
      } else {
        ImGui::TextDisabled("SGBM");
      }
      ImGui::SameLine(switch_x);
      if (wwc_viewer::draw_toggle_switch("##sw_depth", &dp_on)) ctrl.set_depth(dp_on);
    }
    ImGui::EndChild();

    if (ImGui::CollapsingHeader(wwc_viewer::tr_id("RGB Color & Bayer", "rgb_bayer").c_str())) {
      bool rgb_cfg_apply = false;
      const char* bayer_items[] = {"rggb", "bggr", "grbg", "gbrg"};
      int bayer_idx = static_cast<int>(rgb_cfg.bayer);
      if (ImGui::Combo(wwc_viewer::tr_id("Bayer Order", "bayer_order").c_str(), &bayer_idx, bayer_items, 4)) {
        rgb_cfg.bayer = static_cast<wwc::bayer_order>(bayer_idx);
        rgb_cfg_apply = true;
      }
      if (ImGui::Checkbox(wwc_viewer::tr_id("Rotate 180", "rgb_rot180").c_str(), &rgb_cfg.rotate_180)) rgb_cfg_apply = true;
      ImGui::SliderFloat(wwc_viewer::tr_id("WB R", "wb_r").c_str(), &rgb_cfg.wb_r, 0.5f, 3.0f);
      if (ImGui::IsItemDeactivatedAfterEdit()) rgb_cfg_apply = true;
      ImGui::SliderFloat(wwc_viewer::tr_id("WB G", "wb_g").c_str(), &rgb_cfg.wb_g, 0.5f, 3.0f);
      if (ImGui::IsItemDeactivatedAfterEdit()) rgb_cfg_apply = true;
      ImGui::SliderFloat(wwc_viewer::tr_id("WB B", "wb_b").c_str(), &rgb_cfg.wb_b, 0.5f, 3.0f);
      if (ImGui::IsItemDeactivatedAfterEdit()) rgb_cfg_apply = true;
      if (ImGui::Button(wwc_viewer::tr_id("Auto White Balance (1-shot)", "auto_wb").c_str()) && !rgb_rgb24.empty()) {
        float dr = 1.0f, dg = 1.0f, db = 1.0f;
        if (wwc_viewer::estimate_gray_world_wb(rgb_rgb24.data(), rw, rh, dr, dg, db)) {
          rgb_cfg.wb_r = std::max(0.5f, std::min(3.0f, rgb_cfg.wb_r * dr));
          rgb_cfg.wb_g = 1.0f;
          rgb_cfg.wb_b = std::max(0.5f, std::min(3.0f, rgb_cfg.wb_b * db));
          rgb_cfg_apply = true;
        }
      }
      if (rgb_cfg_apply) ctrl.reconfigure_rgb(rgb_cfg);
    }

    if (ImGui::CollapsingHeader(wwc_viewer::tr_id("Calibration Profile", "calib_profile").c_str())) {
      ImGui::InputText("##profile", profile_buf, sizeof(profile_buf));
      if (ImGui::Button(wwc_viewer::tr_id("Load Profile", "load_profile").c_str())) ctrl.load_profile(profile_buf);
    }

    if (ImGui::CollapsingHeader(wwc_viewer::tr_id("Exposure & Gain", "exp_gain").c_str())) {
      ImGui::PushItemWidth(165.0f);
      bool st_apply = false;
      ImGui::SliderInt(wwc_viewer::tr_id("Stereo Exposure", "st_exp").c_str(), &stereo_exp, 1, 507);
      if (ImGui::IsItemDeactivatedAfterEdit()) st_apply = true;
      ImGui::SliderInt(wwc_viewer::tr_id("Stereo Gain", "st_gain").c_str(), &stereo_gain, 1, 15);
      if (ImGui::IsItemDeactivatedAfterEdit()) st_apply = true;
      if (st_apply) ctrl.set_stereo_exposure_gain(false, stereo_exp, stereo_gain);

      ImGui::Separator();
      bool rgb_apply = false;
      ImGui::SliderInt(wwc_viewer::tr_id("RGB Exposure", "rgb_exp").c_str(), &rgb_exp, 8, 2146);
      if (ImGui::IsItemDeactivatedAfterEdit()) rgb_apply = true;
      ImGui::SliderInt(wwc_viewer::tr_id("RGB Gain", "rgb_gain").c_str(), &rgb_gain, 1, 72);
      if (ImGui::IsItemDeactivatedAfterEdit()) rgb_apply = true;
      if (rgb_apply) ctrl.set_rgb_exposure_gain(false, rgb_exp, rgb_gain);
      ImGui::PopItemWidth();
    }

#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
    auto slider_tip = [](const char* tip) {
      if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort)) {
        ImGui::BeginTooltip();
        ImGui::PushTextWrapPos(280.0f);
        ImGui::TextUnformatted(wwc_viewer::tr(tip));
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
      }
    };

    if (ImGui::CollapsingHeader(wwc_viewer::tr_id("Depth Controls", "depth_controls").c_str(), ImGuiTreeNodeFlags_DefaultOpen)) {
      bool changed = false;
      const char* preset_items[] = {wwc_viewer::tr("Default"), wwc_viewer::tr("High Accuracy"), wwc_viewer::tr("High Density"), wwc_viewer::tr("Fast")};
      ImGui::SetNextItemWidth(155.0f);
      ImGui::Combo(wwc_viewer::tr_id("Preset", "depth_preset").c_str(), &depth_preset_idx, preset_items, 4);
      ImGui::SameLine();
      if (ImGui::Button(wwc_viewer::tr_id("Apply", "apply_preset").c_str())) {
        depth_cfg = wwc::make_depth_preset(static_cast<wwc::depth_preset>(depth_preset_idx));
        changed = true;
        preset_msg = std::string("Applied ") +
                     (depth_preset_idx == 0 ? "Default" :
                      depth_preset_idx == 1 ? "High Accuracy" :
                      depth_preset_idx == 2 ? "High Density" : "Fast");
      }

      ImGui::SetNextItemWidth(195.0f);
      ImGui::InputText("##PresetPath", preset_path_buf, sizeof(preset_path_buf));
      ImGui::SameLine();
      if (ImGui::SmallButton(wwc_viewer::tr_id("Save", "save_preset").c_str())) {
        preset_msg = wwc::save_depth_config_file(preset_path_buf, depth_cfg)
                         ? ("Saved: " + std::string(preset_path_buf))
                         : "Failed to save preset JSON";
      }
      ImGui::SameLine();
      if (ImGui::SmallButton(wwc_viewer::tr_id("Load", "load_preset").c_str())) {
        wwc::depth_config loaded;
        if (wwc::load_depth_config_file(preset_path_buf, loaded)) {
          depth_cfg = loaded;
          changed = true;
          preset_msg = "Loaded: " + std::string(preset_path_buf);
        } else {
          preset_msg = "Failed to load preset JSON";
        }
      }
      if (!preset_msg.empty()) {
        const std::string shown_preset = wwc_viewer::translate_status(preset_msg);
        ImGui::TextDisabled("%s", shown_preset.c_str());
      }

      ImGui::Separator();
      bool half_res = (depth_cfg.sgbm.downscale >= 2);
      if (ImGui::Checkbox(wwc_viewer::tr_id("Half-Res Fast Depth (50 Hz)", "half_res").c_str(), &half_res)) {
        depth_cfg.sgbm.downscale = half_res ? 2 : 1;
        changed = true;
      }
      slider_tip("Runs SGBM at half resolution (320x200) for ~5-10 ms real-time 50 Hz depth. Uncheck for full 640x400 pixel depth.");
      ImGui::PushItemWidth(155.0f);
      int nd = depth_cfg.sgbm.num_disparities;
      if (ImGui::SliderInt(wwc_viewer::tr_id("Disparity Range", "disp_range").c_str(), &nd, 16, 256)) {
        depth_cfg.sgbm.num_disparities = std::max(16, (nd / 16) * 16);
        changed = true;
      }
      slider_tip("Stereo search range in pixels (multiple of 16). Larger values see closer objects but use more CPU.");
      int bs = depth_cfg.sgbm.block_size;
      if (ImGui::SliderInt(wwc_viewer::tr_id("Block Size", "block_size").c_str(), &bs, 3, 21)) {
        depth_cfg.sgbm.block_size = (bs | 1);
        depth_cfg.sgbm.p1 = 8 * 3 * depth_cfg.sgbm.block_size * depth_cfg.sgbm.block_size;
        depth_cfg.sgbm.p2 = 32 * 3 * depth_cfg.sgbm.block_size * depth_cfg.sgbm.block_size;
        changed = true;
      }
      slider_tip("Stereo matching window size (odd px). Smaller = sharper edges; larger = smoother depth.");
      changed |= ImGui::SliderInt(wwc_viewer::tr_id("Uniqueness", "uniqueness").c_str(), &depth_cfg.sgbm.uniqueness_ratio, 0, 30);
      slider_tip("Minimum match confidence (%) to accept a depth pixel. Higher = fewer false matches, more holes.");
      changed |= ImGui::SliderInt(wwc_viewer::tr_id("Speckle Filter", "speckle").c_str(), &depth_cfg.sgbm.speckle_window_size, 0, 300);
      slider_tip("Removes isolated depth noise blobs smaller than this many pixels (0 = off).");
      if (wwc::depth_processor::has_wls_support()) {
        changed |= ImGui::Checkbox(wwc_viewer::tr_id("Edge Smoothing (WLS)", "wls").c_str(), &depth_cfg.wls.enabled);
        slider_tip("Weighted Least Squares edge-preserving disparity filter.");
      }
      changed |= ImGui::SliderFloat(wwc_viewer::tr_id("Min Distance (m)", "min_dist").c_str(), &pc_cfg.closest_dist, 0.1f, 3.0f, "%.2f");
      slider_tip("Discard 3D points & mesh vertices closer than this distance from the camera.");
      changed |= ImGui::SliderFloat(wwc_viewer::tr_id("Max Distance (m)", "max_dist").c_str(), &pc_cfg.farthest_dist, 1.0f, 15.0f, "%.1f");
      slider_tip("Discard 3D points & mesh vertices farther than this distance from the camera.");
      ImGui::BeginDisabled(render_3d_mesh);
      changed |= ImGui::Checkbox(wwc_viewer::tr_id("Voxel Downsample", "voxel").c_str(), &pc_cfg.enable_voxel);
      if (render_3d_mesh) {
        ImGui::SameLine();
        ImGui::TextDisabled("%s", wwc_viewer::tr("(Points mode)"));
      }
      slider_tip("Downsample the 3D point cloud onto a uniform 3D grid (applies in Points mode & PLY export).");
      if (pc_cfg.enable_voxel) {
        changed |= ImGui::SliderFloat(wwc_viewer::tr_id("Voxel Size (m)", "voxel_size").c_str(), &pc_cfg.voxel_size, 0.01f, 0.2f, "%.3f");
        slider_tip("3D grid cell size in meters for Voxel Downsample.");
      }
      ImGui::EndDisabled();
      ImGui::PopItemWidth();
      if (changed) {
        ctrl.update_depth_config(depth_cfg, pc_cfg);
        vbo_dirty = true;
      }
      if (render_3d_mesh) {
        ImGui::TextDisabled(wwc_viewer::tr("Latency: %.1f ms  ·  Mesh: %.1fk tris"),
                            ctrl.depth_latency_ms(),
                            static_cast<double>(cloud_indices.size() / 3u) / 1000.0);
      } else {
        ImGui::TextDisabled(wwc_viewer::tr("Latency: %.1f ms  ·  Points: %zu"), ctrl.depth_latency_ms(), cloud.size());
      }
    }

    if (ImGui::CollapsingHeader(wwc_viewer::tr_id("Post-Processing", "postprocess").c_str())) {
      bool pp_chg = false;
      auto& pp = depth_cfg.postprocess;
      ImGui::PushItemWidth(155.0f);
      pp_chg |= ImGui::Checkbox(wwc_viewer::tr_id("1. Threshold Filter", "pp_th").c_str(), &pp.threshold.enabled);
      if (pp.threshold.enabled) {
        pp_chg |= ImGui::SliderFloat(wwc_viewer::tr_id("Min Depth (m)", "pp_minz").c_str(), &pp.threshold.min_m, 0.05f, 3.0f, "%.2f");
        pp_chg |= ImGui::SliderFloat(wwc_viewer::tr_id("Max Depth (m)", "pp_maxz").c_str(), &pp.threshold.max_m, 0.5f, 15.0f, "%.1f");
      }
      pp_chg |= ImGui::Checkbox(wwc_viewer::tr_id("2. Spatial (Edge-Preserving)", "pp_sp").c_str(), &pp.spatial.enabled);
      if (pp.spatial.enabled) {
        pp_chg |= ImGui::SliderFloat(wwc_viewer::tr("Smooth Alpha##sp"), &pp.spatial.alpha, 0.1f, 1.0f, "%.2f");
        pp_chg |= ImGui::SliderFloat(wwc_viewer::tr("Edge Delta (m)##sp"), &pp.spatial.delta_m, 0.01f, 0.50f, "%.2f");
        pp_chg |= ImGui::SliderInt(wwc_viewer::tr("Iterations##sp"), &pp.spatial.iterations, 1, 5);
      }
      pp_chg |= ImGui::Checkbox(wwc_viewer::tr_id("3. Temporal (EMA)", "pp_tp").c_str(), &pp.temporal.enabled);
      if (pp.temporal.enabled) {
        pp_chg |= ImGui::SliderFloat(wwc_viewer::tr("Smooth Alpha##tp"), &pp.temporal.alpha, 0.05f, 1.0f, "%.2f");
        pp_chg |= ImGui::SliderFloat(wwc_viewer::tr("Depth Delta (m)##tp"), &pp.temporal.delta_m, 0.01f, 0.50f, "%.2f");
        pp_chg |= ImGui::SliderInt(wwc_viewer::tr("Persistence##tp"), &pp.temporal.persistence, 0, 8);
      }
      pp_chg |= ImGui::Checkbox(wwc_viewer::tr_id("4. Hole Filling", "pp_hf").c_str(), &pp.hole_filling.enabled);
      if (pp.hole_filling.enabled) {
        const char* hf_modes[] = {wwc_viewer::tr("None"), wwc_viewer::tr("Nearest Left"), wwc_viewer::tr("Farthest Around"), wwc_viewer::tr("Nearest Around")};
        int hfi = static_cast<int>(pp.hole_filling.mode);
        if (ImGui::Combo(wwc_viewer::tr_id("Fill Mode", "fill_mode").c_str(), &hfi, hf_modes, 4)) {
          pp.hole_filling.mode = static_cast<wwc::hole_filling_mode>(hfi);
          pp_chg = true;
        }
      }
      ImGui::PopItemWidth();
      if (pp_chg) ctrl.update_depth_config(depth_cfg, pc_cfg);
    }

    if (ImGui::CollapsingHeader(wwc_viewer::tr_id("3D RGB Texture Alignment", "rgb_align").c_str())) {
      bool al_chg = false;
      const bool has_rgb_cal = ctrl.has_rgb_calibration();
      if (has_rgb_cal) {
        ImGui::TextColored(ImVec4(0.45f, 0.90f, 0.55f, 1.0f),
                           "%s", wwc_viewer::tr("Factory RGB calibration active (radtan)"));
        al_chg |= ImGui::Checkbox(wwc_viewer::tr_id("Manual Alignment Override", "align_override").c_str(), &align_params.manual_override);
      } else {
        ImGui::TextDisabled("%s", wwc_viewer::tr("No RGB calibration in profile (manual)"));
      }
      if (!has_rgb_cal || align_params.manual_override) {
        al_chg |= ImGui::SliderFloat(wwc_viewer::tr_id("RGB fx scale", "rgb_fx").c_str(), &align_params.fx_scale, 0.20f, 1.50f, "%.2f");
        float tx_mm = align_params.tx_m * 1000.0f;
        float ty_mm = align_params.ty_m * 1000.0f;
        float tz_mm = align_params.tz_m * 1000.0f;
        if (ImGui::SliderFloat(wwc_viewer::tr_id("RGB tx (mm)", "rgb_tx").c_str(), &tx_mm, -120.0f, 120.0f, "%.1f")) {
          align_params.tx_m = tx_mm * 0.001f;
          al_chg = true;
        }
        if (ImGui::SliderFloat(wwc_viewer::tr_id("RGB ty (mm)", "rgb_ty").c_str(), &ty_mm, -80.0f, 80.0f, "%.1f")) {
          align_params.ty_m = ty_mm * 0.001f;
          al_chg = true;
        }
        if (ImGui::SliderFloat(wwc_viewer::tr_id("RGB tz (mm)", "rgb_tz").c_str(), &tz_mm, -80.0f, 80.0f, "%.1f")) {
          align_params.tz_m = tz_mm * 0.001f;
          al_chg = true;
        }
      }
      if (al_chg) ctrl.set_rgb_align_params(align_params);
    }
#else
    ImGui::TextDisabled("%s", wwc_viewer::tr("Depth disabled (build with WINDWIZ_CAM_BUILD_DEPTH=ON)"));
#endif

    if (ImGui::CollapsingHeader(wwc_viewer::tr_id("Display & Snapshot", "display_snap").c_str(), ImGuiTreeNodeFlags_DefaultOpen)) {
      ImGui::PushItemWidth(155.0f);
      const char* cmap_items[] = {"Turbo", "Jet", wwc_viewer::tr("Grayscale"), wwc_viewer::tr("Hot"),
                                  wwc_viewer::tr("Cold")};
      ImGui::Combo(wwc_viewer::tr_id("Depth Colormap", "cmap").c_str(), &cmap_idx, cmap_items, 5);
      ImGui::Checkbox(wwc_viewer::tr_id("Depth Auto Range", "auto_range").c_str(), &depth_auto_range);
      ImGui::TextDisabled(wwc_viewer::tr("Observed Range: %.2f m .. %.2f m"), depth_cur_min, depth_cur_max);
      if (!depth_auto_range) {
        ImGui::SliderFloat(wwc_viewer::tr_id("Color Min (m)", "cmin").c_str(), &depth_vis_min, 0.1f, 3.0f, "%.2f");
        ImGui::SliderFloat(wwc_viewer::tr_id("Color Max (m)", "cmax").c_str(), &depth_vis_max, 1.0f, 15.0f, "%.1f");
      }
      ImGui::Checkbox(wwc_viewer::tr_id("Rectified Epipolar Lines", "epipolar").c_str(), &epipolar_lines);
      ImGui::SliderFloat(wwc_viewer::tr_id("3D Point Size", "pt_size").c_str(), &point_size, 1.0f, 6.0f, "%.1f");
      ImGui::PopItemWidth();
      if (ImGui::Button(wwc_viewer::tr_id("Reset 3D Camera", "reset_3d_cam").c_str())) cam.reset();
      ImGui::SameLine();
      if (ImGui::Button(wwc_viewer::tr_id("Reset 2D Zoom", "reset_2d_zoom").c_str())) {
        for (auto& tv : tile_views) tv.reset();
      }
      if (ImGui::Button(wwc_viewer::tr_id("Save Snapshot", "save_snap").c_str())) {
        const std::string prefix = wwc_viewer::format_snapshot_prefix(out_dir, std::time(nullptr));
        int saved = 0;
        if (!stereo_mono.empty() &&
            wwc_viewer::write_pgm(prefix + "_stereo.pgm", stereo_mono.data(), sw, sh))
          ++saved;
        if (!rgb_rgb24.empty() &&
            wwc_viewer::write_ppm(prefix + "_rgb.ppm", rgb_rgb24.data(), rw, rh))
          ++saved;
        if (depth_rgb24.empty() && !depth_m.empty()) {
          wwc_viewer::colorize_depth_rgb24(depth_m.data(), dw, dh,
                                           depth_vis_min, depth_vis_max, depth_rgb24,
                                           static_cast<wwc_viewer::depth_colormap_mode>(cmap_idx));
        }
        if (!depth_rgb24.empty() &&
            wwc_viewer::write_ppm(prefix + "_depth.ppm", depth_rgb24.data(), dw, dh))
          ++saved;
#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
        if (cloud.empty()) {
          ctrl.compute_cloud_now(cloud);
        }
#endif
        if (!cloud.empty() &&
            wwc_viewer::write_ply(prefix + "_cloud.ply", cloud))
          ++saved;
        snap_msg = "Saved " + std::to_string(saved) + " file(s): " + prefix + "_*";
      }
      if (!snap_msg.empty()) {
        const std::string shown_snap = wwc_viewer::translate_status(snap_msg);
        ImGui::TextWrapped("%s", shown_snap.c_str());
      }
    }

    if (ImGui::CollapsingHeader(wwc_viewer::tr_id("Record & Playback (.wwc)", "record_play").c_str(), ImGuiTreeNodeFlags_DefaultOpen)) {
      ImGui::InputText(wwc_viewer::tr("Session##wwc"), session_buf, sizeof(session_buf));
      if (!ctrl.is_recording()) {
        if (ImGui::Button(wwc_viewer::tr_id("Record", "rec_btn").c_str())) {
          ctrl.start_recording(session_buf);
        }
        ImGui::SameLine();
        if (ImGui::Button(wwc_viewer::tr_id("Timestamped Rec", "ts_rec").c_str())) {
          const std::string p =
              wwc_viewer::format_snapshot_prefix(out_dir, std::time(nullptr)) + ".wwc";
          std::strncpy(session_buf, p.c_str(), sizeof(session_buf) - 1);
          session_buf[sizeof(session_buf) - 1] = '\0';
          ctrl.start_recording(session_buf);
        }
      } else {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.15f, 0.15f, 1.0f));
        if (ImGui::Button(wwc_viewer::tr_id("Stop Recording", "stop_rec").c_str())) {
          ctrl.stop_recording();
        }
        ImGui::PopStyleColor();
        ImGui::SameLine();
        const double mb = static_cast<double>(ctrl.recorded_bytes()) / (1024.0 * 1024.0);
        ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.35f, 1.0f), wwc_viewer::tr("REC %llu (%.1f MB)"),
                           static_cast<unsigned long long>(ctrl.recorded_records()), mb);
      }

      if (!ctrl.is_playback_open()) {
        if (ImGui::Button(wwc_viewer::tr_id("Load Playback", "load_play").c_str())) {
          ctrl.open_playback(session_buf);
        }
      } else {
        if (ImGui::Button(wwc_viewer::tr_id(ctrl.is_playback_playing() ? "Pause" : "Play", "play_pause").c_str())) {
          ctrl.set_playback_playing(!ctrl.is_playback_playing());
        }
        ImGui::SameLine();
        if (ImGui::Button("<")) ctrl.playback_step(-1);
        ImGui::SameLine();
        if (ImGui::Button(">")) ctrl.playback_step(1);
        ImGui::SameLine();
        bool lp = ctrl.playback_loop();
        if (ImGui::Checkbox(wwc_viewer::tr_id("Loop", "loop").c_str(), &lp)) ctrl.set_playback_loop(lp);
        ImGui::SameLine();
        if (ImGui::Button(wwc_viewer::tr_id("Close", "close_play").c_str())) ctrl.close_playback();

        int idx = static_cast<int>(ctrl.playback_index());
        const int max_idx = std::max(0, static_cast<int>(ctrl.playback_record_count()) - 1);
        if (ImGui::SliderInt(wwc_viewer::tr_id("Timeline", "timeline").c_str(), &idx, 0, max_idx)) {
          ctrl.playback_seek(static_cast<std::size_t>(idx));
        }
        ImGui::Text(wwc_viewer::tr("t = %.2f / %.2f s  (rec %d/%d)"),
                    ctrl.playback_elapsed_sec(), ctrl.playback_duration_sec(),
                    idx + 1, max_idx + 1);
      }
    }
    ImGui::PopID();
    if (&source != &sources.back()) ImGui::Separator();
    }
    ImGui::End();

    // RealSense-style CAMERA CALIBRATION Modal, one per source
    for (auto& source : sources) {
      ImGui::PushID(source->id);
      WWC_SOURCE_ALIASES
      if (wwc_viewer::draw_calibration_modal(calib_modal, ctrl, profile_buf, sizeof(profile_buf), io)) {
        vbo_dirty = true;
      }
      ImGui::PopID();
    }

    // Top Header Bar across the right viewport (RealSense Viewer style)
    const float right_w = std::max(100.0f, io.DisplaySize.x - sidebar_w);
    ImGui::SetNextWindowPos(ImVec2(sidebar_w, 0), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(right_w, top_bar_h), ImGuiCond_Always);
    ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.095f, 0.110f, 0.135f, 1.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(12.0f, 8.0f));
    ImGui::Begin("##TopBar", nullptr,
                 ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                     ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar);
    bool any_recording = false;
    double recorded_mb = 0.0;
    for (auto& source : sources) {
      if (source->controller->is_recording()) {
        any_recording = true;
        recorded_mb += static_cast<double>(source->controller->recorded_bytes()) / (1024.0 * 1024.0);
      }
    }
    if (!any_recording) {
      if (ImGui::Button(wwc_viewer::tr_id("Rec", "top_rec").c_str())) {
        const std::string prefix = wwc_viewer::format_snapshot_prefix(out_dir, std::time(nullptr));
        for (auto& source : sources) {
          std::string path = prefix;
          if (sources.size() > 1) path += "_" + source->label();
          path += ".wwc";
          std::strncpy(source->session_buf, path.c_str(), sizeof(source->session_buf) - 1);
          source->session_buf[sizeof(source->session_buf) - 1] = '\0';
          source->controller->start_recording(source->session_buf);
        }
      }
    } else {
      ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.78f, 0.16f, 0.18f, 1.0f));
      if (ImGui::Button(wwc_viewer::tr_id("Stop Rec", "top_stop").c_str())) {
        for (auto& source : sources) source->controller->stop_recording();
      }
      ImGui::PopStyleColor();
      ImGui::SameLine();
      wwc_viewer::draw_status_dot(IM_COL32(255, 70, 70, 255), 4.0f);
      ImGui::SameLine(0.0f, 4.0f);
      ImGui::TextColored(ImVec4(1.0f, 0.42f, 0.42f, 1.0f), wwc_viewer::tr("REC %.1f MB"), recorded_mb);
    }
    ImGui::SameLine();
    if (active_tab == 0) {
      if (ImGui::Button(wwc_viewer::tr_id("Reset Zoom", "top_reset_zoom").c_str())) {
        for (auto& source : sources) {
          for (auto& tv : source->tile_views) tv.reset();
        }
      }
    } else {
      if (ImGui::Button(wwc_viewer::tr_id("Reset 3D", "top_reset_3d").c_str())) cam.reset();
    }
    const float lang_w = 128.0f;
    const float seg_w = 114.0f;
    ImGui::SameLine(std::max(ImGui::GetCursorPosX() + 12.0f, right_w - seg_w - lang_w - 22.0f));
    ImGui::SetNextItemWidth(lang_w);
    int lang_idx = wwc_viewer::current_language() == wwc_viewer::language::zh ? 1 : 0;
    const char* lang_items[] = {"English", "简体中文"};
    if (ImGui::Combo("##viewer_lang", &lang_idx, lang_items, 2)) {
      wwc_viewer::set_language(lang_idx == 1 ? wwc_viewer::language::zh : wwc_viewer::language::en);
      wwc_viewer::save_language_preference(wwc_viewer::current_language());
    }
    ImGui::SameLine();
    wwc_viewer::draw_mode_segmented(active_tab);
    ImGui::End();
    ImGui::PopStyleVar();
    ImGui::PopStyleColor();

    // Right main viewport below top bar
    const float toolbar_3d_h = (active_tab == 1) ? 38.0f : 0.0f;
    if (active_tab == 1) {
      // Docked full-width RealSense-style 3D toolbar directly below the top bar
      ImGui::SetNextWindowPos(ImVec2(sidebar_w, top_bar_h), ImGuiCond_Always);
      ImGui::SetNextWindowSize(ImVec2(right_w, toolbar_3d_h), ImGuiCond_Always);
      ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.115f, 0.135f, 0.168f, 1.0f));
      ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(12.0f, 6.0f));
      ImGui::Begin("##Toolbar3D", nullptr,
                   ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                       ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar);
      ImGui::SetNextItemWidth(145.0f);
      const char* cmodes[] = {wwc_viewer::tr("Depth Colormap"), wwc_viewer::tr("Left Mono"), wwc_viewer::tr("Flat"), wwc_viewer::tr("RGB Texture")};
      int cloud_color_idx = sources.empty() ? 0 : sources.front()->cloud_color_idx;
      if (ImGui::Combo("##Color3d", &cloud_color_idx, cmodes, 4)) {
        for (auto& source : sources) {
          source->cloud_color_idx = cloud_color_idx;
          source->vbo_dirty = true;
        }
      }
      ImGui::SameLine();
      bool cloud_frozen = !sources.empty() && sources.front()->cloud_frozen;
      const std::string pause_lbl = wwc_viewer::tr_id(cloud_frozen ? "Resume" : "Pause", "cloud_pause");
      if (wwc_viewer::draw_pill_toggle(pause_lbl.c_str(), &cloud_frozen)) {
        for (auto& source : sources) {
          source->cloud_frozen = cloud_frozen;
          source->vbo_dirty = true;
          if (cloud_frozen) {
            source->frozen_cloud = source->cloud;
            source->frozen_depth_m = source->depth_m;
            source->frozen_dw = source->dw;
            source->frozen_dh = source->dh;
            source->frozen_aligned_rgb = source->aligned_rgb;
            if (!source->rect_mono.empty() && source->rect_w > 0 && source->rect_h >= 2) {
              source->frozen_eye_w = source->rect_w;
              source->frozen_eye_h = source->rect_h / 2;
              const std::size_t bytes =
                  static_cast<std::size_t>(source->frozen_eye_w) * static_cast<std::size_t>(source->frozen_eye_h);
              source->frozen_rect_left.assign(source->rect_mono.begin(), source->rect_mono.begin() + bytes);
            } else {
              source->frozen_rect_left.clear();
              source->frozen_eye_w = source->aw;
              source->frozen_eye_h = source->ah;
            }
          }
        }
      }
      ImGui::SameLine();
      ImGui::TextDisabled("|");
      ImGui::SameLine();
      const std::string mesh_lbl = wwc_viewer::tr_id(render_3d_mesh ? "Mesh" : "Points", "mesh_pts");
      wwc_viewer::draw_pill_toggle(mesh_lbl.c_str(), &render_3d_mesh);
      ImGui::SameLine();
      if (!render_3d_mesh) {
        ImGui::SetNextItemWidth(86.0f);
        ImGui::SliderFloat("##ptsz3d", &point_size, 1.0f, 6.0f, "Pt %.1f");
        ImGui::SameLine();
      }
      ImGui::TextDisabled("|");
      ImGui::SameLine();
      if (ImGui::SmallButton(wwc_viewer::tr_id("POV", "pov").c_str()))  cam.set_preset(wwc_viewer::camera_preset::pov);
      ImGui::SameLine();
      if (ImGui::SmallButton(wwc_viewer::tr_id("Top", "top_view").c_str()))  cam.set_preset(wwc_viewer::camera_preset::top);
      ImGui::SameLine();
      if (ImGui::SmallButton(wwc_viewer::tr_id("Side", "side_view").c_str())) cam.set_preset(wwc_viewer::camera_preset::side);
      ImGui::SameLine();
      if (ImGui::SmallButton("3/4"))  cam.set_preset(wwc_viewer::camera_preset::three_quarter);
      ImGui::SameLine();
      ImGui::TextDisabled("|");
      ImGui::SameLine();
      const std::string grid_lbl = wwc_viewer::tr_id("Grid", "grid3d");
      wwc_viewer::draw_pill_toggle(grid_lbl.c_str(), &show_3d_grid);
      ImGui::SameLine();
      const std::string frustum_lbl = wwc_viewer::tr_id("Frustum", "frustum3d");
      wwc_viewer::draw_pill_toggle(frustum_lbl.c_str(), &show_3d_frustum);
      ImGui::SameLine();
      const std::string axes_lbl = wwc_viewer::tr_id("Axes", "axes3d");
      wwc_viewer::draw_pill_toggle(axes_lbl.c_str(), &show_3d_axes);
      ImGui::SameLine();
      const std::string ruler_lbl = wwc_viewer::tr_id("Ruler", "ruler3d");
      wwc_viewer::draw_pill_toggle(ruler_lbl.c_str(), &ruler_mode);
      if (has_ruler_a || has_ruler_b) {
        ImGui::SameLine();
        if (ImGui::SmallButton(wwc_viewer::tr_id("Clear", "clear_ruler").c_str())) {
          has_ruler_a = false;
          has_ruler_b = false;
        }
      }
      ImGui::End();
      ImGui::PopStyleVar();
      ImGui::PopStyleColor();
    }

    const float vp_y = top_bar_h + toolbar_3d_h;
    const float vp_h = std::max(100.0f, io.DisplaySize.y - vp_y);
    ImGui::SetNextWindowPos(ImVec2(sidebar_w, vp_y), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(right_w, vp_h), ImGuiCond_Always);
    ImGui::Begin("##Viewport", nullptr,
                 ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                     ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar |
                     (active_tab == 1 ? ImGuiWindowFlags_NoBackground : 0));

    if (active_tab == 0) {
      const float region_h = sources.empty()
                                 ? ImGui::GetContentRegionAvail().y
                                 : ImGui::GetContentRegionAvail().y / static_cast<float>(sources.size());
      for (auto& source : sources) {
        ImGui::PushID(source->id);
        WWC_SOURCE_ALIASES
        const auto cmap_mode = static_cast<wwc_viewer::depth_colormap_mode>(cmap_idx);
        if (sources.size() > 1) {
          ImGui::BeginChild("source_view", ImVec2(0, region_h), false);
          ImGui::TextDisabled(wwc_viewer::tr("S/N %s"), source->label().c_str());
        }
        wwc_viewer::viewport_2d_context vp2d{
            ctrl, stereo_tex, rgb_tex, depth_tex, rect_tex,
            stereo_mono, rgb_rgb24, rect_rgb24, depth_m,
            sw, sh, rw, rh, dw, dh,
            st_m, rgb_m, dp_m, imu_hist, imu_hz,
            depth_vis_min, depth_vis_max, cmap_mode,
            maximized_tile, tile_views, io};
        wwc_viewer::draw_2d_viewport(vp2d);
        if (sources.size() > 1) ImGui::EndChild();
        ImGui::PopID();
      }
      if (sources.empty()) {
        ImGui::TextDisabled("%s", wwc_viewer::tr("Connect a WindWiz camera or add a source."));
      }
    } else if (!sources.empty()) {
      auto& source = sources.front();
      WWC_SOURCE_ALIASES
      // 3D Point Cloud / Depth Mesh Mode — Bottom translucent HUD status pill
      const auto& disp_cloud = cloud_frozen ? frozen_cloud : cloud;

      const float hud_h = 28.0f;
      ImGui::SetCursorPosY(std::max(8.0f, vp_h - hud_h - 14.0f));
      ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.10f, 0.12f, 0.16f, 0.78f));
      ImGui::BeginChild("##Hud3D", ImVec2(0, hud_h), true, ImGuiWindowFlags_NoScrollbar);
      if (has_ruler_a && has_ruler_b) {
        const float d = wwc_viewer::distance_3d(ruler_a, ruler_b);
        ImGui::TextColored(ImVec4(1.0f, 0.90f, 0.25f, 1.0f),
                           wwc_viewer::tr("Ruler: %.3f m  (dx=%+.3f, dy=%+.3f, dz=%+.3f)  |  %s  ·  %zu pts%s"),
                           d, ruler_b.x - ruler_a.x, ruler_b.y - ruler_a.y, ruler_b.z - ruler_a.z,
                           wwc_viewer::tr(render_3d_mesh ? "Mesh" : "Points"), disp_cloud.size(),
                           cloud_frozen ? wwc_viewer::tr("  [PAUSED]") : "");
      } else if (ruler_mode) {
        ImGui::Text(wwc_viewer::tr("Ruler: click %s in 3D  |  %zu pts  |  dist=%.2f m%s"),
                    wwc_viewer::tr(has_ruler_a ? "Point B" : "Point A"),
                    disp_cloud.size(), cam.distance, cloud_frozen ? wwc_viewer::tr("  [PAUSED]") : "");
      } else {
        if (render_3d_mesh) {
          ImGui::TextDisabled(
              wwc_viewer::tr("L-Drag: Orbit  ·  R/M-Drag: Pan  ·  Wheel: Zoom  ·  Dbl-Click: Focus  ·  1-4/R: Views   |   Mesh  ·  %.1fk tris  ·  d=%.2fm%s"),
              static_cast<double>(cloud_indices.size() / 3u) / 1000.0, cam.distance,
              cloud_frozen ? wwc_viewer::tr("  [PAUSED]") : "");
        } else {
          ImGui::TextDisabled(
              wwc_viewer::tr("L-Drag: Orbit  ·  R/M-Drag: Pan  ·  Wheel: Zoom  ·  Dbl-Click: Focus  ·  1-4/R: Views   |   Points  ·  %zu pts  ·  d=%.2fm%s"),
              disp_cloud.size(), cam.distance, cloud_frozen ? wwc_viewer::tr("  [PAUSED]") : "");
        }
      }
      ImGui::EndChild();
      ImGui::PopStyleColor();

      // Ergonomic 3D Orbit / Pan / Zoom / Double-click Focus / Keyboard presets
      cam_dragging = false;
      if (!io.WantTextInput) {
        if (ImGui::IsKeyPressed(ImGuiKey_1)) cam.set_preset(wwc_viewer::camera_preset::pov);
        if (ImGui::IsKeyPressed(ImGuiKey_2)) cam.set_preset(wwc_viewer::camera_preset::top);
        if (ImGui::IsKeyPressed(ImGuiKey_3)) cam.set_preset(wwc_viewer::camera_preset::side);
        if (ImGui::IsKeyPressed(ImGuiKey_4)) cam.set_preset(wwc_viewer::camera_preset::three_quarter);
        if (ImGui::IsKeyPressed(ImGuiKey_R)) cam.reset();
      }
      if (ImGui::IsWindowHovered() && !ImGui::IsAnyItemHovered()) {
        if (ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
          cam.orbit(io.MouseDelta.x, io.MouseDelta.y);
          cam_dragging = true;
        }
        if (ImGui::IsMouseDragging(ImGuiMouseButton_Right) ||
            ImGui::IsMouseDragging(ImGuiMouseButton_Middle)) {
          cam.pan(io.MouseDelta.x, io.MouseDelta.y);
          cam_dragging = true;
        }
        if (io.MouseWheel != 0.0f) {
          cam.zoom(io.MouseWheel);
        }
        if (!ruler_mode && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
          const auto vp = cam.view_proj_matrix(right_w / vp_h);
          std::size_t picked = 0;
          if (!disp_cloud.empty() &&
              wwc_viewer::pick_nearest_point_3d(disp_cloud, vp,
                                                sidebar_w, vp_y, right_w, vp_h,
                                                io.MousePos.x, io.MousePos.y,
                                                22.0f, picked)) {
            cam.focus_on(disp_cloud[picked]);
          } else {
            cam.reset();
          }
        }
        if (ruler_mode && ImGui::IsMouseReleased(ImGuiMouseButton_Left)) {
          const ImVec2 drag = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left);
          if (drag.x * drag.x + drag.y * drag.y < 16.0f && !disp_cloud.empty()) {
            const auto vp = cam.view_proj_matrix(right_w / vp_h);
            std::size_t picked = 0;
            if (wwc_viewer::pick_nearest_point_3d(disp_cloud, vp,
                                                  sidebar_w, vp_y, right_w, vp_h,
                                                  io.MousePos.x, io.MousePos.y,
                                                  18.0f, picked)) {
              if (!has_ruler_a || has_ruler_b) {
                ruler_a = disp_cloud[picked];
                has_ruler_a = true;
                has_ruler_b = false;
              } else {
                ruler_b = disp_cloud[picked];
                has_ruler_b = true;
              }
            }
          }
        }
      }
    }
    ImGui::End();

    // Remove a source from the view, as the X button does in RealSense Viewer.
    // A camera that was unplugged is removed as well, and can be added again after it returns.
    if (source_to_remove >= 0) {
      sources.erase(std::remove_if(sources.begin(), sources.end(),
                                   [&](const std::unique_ptr<wwc_viewer::viewer_source>& source) {
                                     if (source->id != source_to_remove) return false;
                                     source->controller->set_wake_callback(nullptr);
                                     source->controller->stop_all();
                                     return true;
                                   }),
                    sources.end());
      source_to_remove = -1;
    }
    if (!demo_mode) {
      sources.erase(std::remove_if(sources.begin(), sources.end(),
                                   [](const std::unique_ptr<wwc_viewer::viewer_source>& source) {
                                     auto& ctrl = *source->controller;
                                     if (ctrl.is_playback_open()) return false;
                                     const auto& bound = ctrl.bound_device();
                                     const bool has_device = !bound.stereo_node.empty() ||
                                                             !bound.rgb_node.empty() ||
                                                             !bound.imu_node.empty();
                                     if (!has_device || ctrl.bound_device_present()) return false;
                                     ctrl.set_wake_callback(nullptr);
                                     ctrl.stop_all();
                                     return true;
                                   }),
                    sources.end());
    }

    // Render
    ImGui::Render();
    int fb_w = 0, fb_h = 0;
    glfwGetFramebufferSize(window, &fb_w, &fb_h);
    glViewport(0, 0, fb_w, fb_h);
    glClearColor(0.095f, 0.110f, 0.135f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    if (active_tab == 1) {
     const int source_count = std::max<int>(1, static_cast<int>(sources.size()));
     for (int source_index = 0; source_index < static_cast<int>(sources.size()); ++source_index) {
      auto& source = sources[static_cast<std::size_t>(source_index)];
      WWC_SOURCE_ALIASES
#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
      WWC_DEPTH_ALIASES
#endif
      const auto cmap_mode = static_cast<wwc_viewer::depth_colormap_mode>(cmap_idx);
      const auto& disp_cloud = cloud_frozen ? frozen_cloud : cloud;
      const std::uint8_t* left_mono = nullptr;
      int eye_w = 0, eye_h = 0;
      if (cloud_frozen) {
        if (!frozen_rect_left.empty()) {
          left_mono = frozen_rect_left.data();
          eye_w = frozen_eye_w;
          eye_h = frozen_eye_h;
        }
      } else if (!rect_mono.empty() && rect_w > 0 && rect_h >= 2) {
        left_mono = rect_mono.data();
        eye_w = rect_w;
        eye_h = rect_h / 2;
      } else if (!stereo_mono.empty() && sw > 0 && sh >= 2) {
        left_mono = stereo_mono.data();
        eye_w = sw;
        eye_h = sh / 2;
      }

      const float f_px = (ctrl.depth_focal_px() > 1.0)
                             ? static_cast<float>(ctrl.depth_focal_px())
                             : (eye_w > 0 ? 0.8f * static_cast<float>(eye_w) : 400.0f);
      const std::uint8_t* argb_ptr = nullptr;
      if (cloud_frozen) {
        if (!frozen_aligned_rgb.empty() && frozen_eye_w > 0 && frozen_eye_h > 0 &&
            frozen_aligned_rgb.size() ==
                static_cast<std::size_t>(frozen_eye_w) * frozen_eye_h * 3u) {
          argb_ptr = frozen_aligned_rgb.data();
          if (eye_w == 0) {
            eye_w = frozen_eye_w;
            eye_h = frozen_eye_h;
          }
        }
      } else if (!aligned_rgb.empty() && aw > 0 && ah > 0) {
        argb_ptr = aligned_rgb.data();
        if (eye_w == 0) {
          eye_w = aw;
          eye_h = ah;
        }
      }
      const float cx_px = (ctrl.depth_cx() > 1.0)
                              ? static_cast<float>(ctrl.depth_cx())
                              : (0.5f * static_cast<float>(eye_w));
      const float cy_px = (ctrl.depth_cy() > 1.0)
                              ? static_cast<float>(ctrl.depth_cy())
                              : (0.5f * static_cast<float>(eye_h));
      const auto& disp_depth = cloud_frozen ? frozen_depth_m : depth_m;
      const int disp_dw = cloud_frozen ? frozen_dw : dw;
      const int disp_dh = cloud_frozen ? frozen_dh : dh;
      if (vbo_dirty) {
        if (render_3d_mesh && !disp_depth.empty() && disp_dw > 1 && disp_dh > 1) {
          const int mesh_step = (disp_dw > 800) ? 4 : 2;
          const std::uint8_t* mesh_mono =
              (left_mono && eye_w == disp_dw && eye_h == disp_dh) ? left_mono : nullptr;
          const std::uint8_t* mesh_rgb =
              (argb_ptr && eye_w == disp_dw && eye_h == disp_dh) ? argb_ptr : nullptr;
          float clip_min = 0.1f, clip_max = 15.0f;
#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
          clip_min = pc_cfg.closest_dist;
          clip_max = pc_cfg.farthest_dist;
#endif
          wwc_viewer::build_depth_mesh(
              disp_depth.data(), disp_dw, disp_dh,
              static_cast<wwc_viewer::cloud_color_mode>(cloud_color_idx),
              cmap_mode,
              depth_vis_min, depth_vis_max,
              clip_min, clip_max,
              mesh_mono, mesh_rgb,
              f_px, f_px, cx_px, cy_px,
              mesh_step,
              cloud_vertices, cloud_indices);
          pc_renderer.upload_mesh(cloud_vertices, cloud_indices);
        } else {
          wwc_viewer::build_colored_pointcloud(
              disp_cloud,
              static_cast<wwc_viewer::cloud_color_mode>(cloud_color_idx),
              cmap_mode,
              depth_vis_min, depth_vis_max,
              left_mono, eye_w, eye_h,
              f_px, f_px, cx_px, cy_px,
              cloud_vertices, argb_ptr);
          pc_renderer.upload(cloud_vertices);
        }
        vbo_dirty = false;
      }

      wwc_viewer::pointcloud_scene_options pc_opts;
      pc_opts.show_grid = show_3d_grid;
      pc_opts.show_frustum = show_3d_frustum;
      pc_opts.show_axes = show_3d_axes;
      pc_opts.show_pivot = cam_dragging;
      pc_opts.render_mesh = render_3d_mesh;
      pc_opts.pivot = wwc_viewer::point3f{cam.target[0], cam.target[1], cam.target[2]};
      pc_opts.point_size = point_size;
      if (eye_w > 0 && eye_h > 0 && f_px > 1.0f) {
        pc_opts.frustum_hfov_rad = 2.0f * std::atan(0.5f * static_cast<float>(eye_w) / f_px);
        pc_opts.frustum_vfov_rad = 2.0f * std::atan(0.5f * static_cast<float>(eye_h) / f_px);
      }
      pc_opts.has_ruler_a = has_ruler_a;
      pc_opts.has_ruler_b = has_ruler_b;
      pc_opts.ruler_a = ruler_a;
      pc_opts.ruler_b = ruler_b;

      const float sx = (io.DisplaySize.x > 0) ? (fb_w / io.DisplaySize.x) : 1.0f;
      const float sy = (io.DisplaySize.y > 0) ? (fb_h / io.DisplaySize.y) : 1.0f;
      const int vx = static_cast<int>(sidebar_w * sx);
      const int top_px = static_cast<int>((top_bar_h + toolbar_3d_h) * sy);
      const int full_w = fb_w - vx;
      const int part_w = std::max(1, full_w / source_count);
      pc_renderer.render(vx + source_index * part_w, 0,
                         source_index + 1 == source_count ? full_w - source_index * part_w : part_w,
                         std::max(1, fb_h - top_px), cam, pc_opts);
     }
    }

    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    glfwSwapBuffers(window);
  }

  for (auto& source : sources) {
    source->controller->set_wake_callback(nullptr);
    source->controller->stop_all();
    source->stereo_tex.destroy();
    source->rect_tex.destroy();
    source->rgb_tex.destroy();
    source->depth_tex.destroy();
  }
  sources.clear();
  pc_renderer.destroy();

  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImGui::DestroyContext();
  glfwDestroyWindow(window);
  glfwTerminate();
  return 0;
}
