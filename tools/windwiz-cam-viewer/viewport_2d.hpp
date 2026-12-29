// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "gl_texture.hpp"
#include "i18n.hpp"
#include "rs_ui_style.hpp"
#include "stream_controller.hpp"
#include "viewer_utils.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace wwc_viewer {

enum tile_id : int {
  k_tile_stereo = 0,
  k_tile_rgb = 1,
  k_tile_depth = 2,
  k_tile_rectified = 3,
  k_tile_imu = 4,
  k_tile_count = 5,
};

struct image_hover_info {
  bool hovered = false;
  float img_u = 0.0f;
  float img_v = 0.0f;
};

struct viewport_2d_context {
  const stream_controller& ctrl;
  const gl_texture& stereo_tex;
  const gl_texture& rgb_tex;
  const gl_texture& depth_tex;
  const gl_texture& rect_tex;
  const std::vector<std::uint8_t>& stereo_mono;
  const std::vector<std::uint8_t>& rgb_rgb24;
  const std::vector<std::uint8_t>& rect_rgb24;
  const std::vector<float>& depth_m;
  int sw = 0, sh = 0, rw = 0, rh = 0, dw = 0, dh = 0;
  const stream_metrics& st_m;
  const stream_metrics& rgb_m;
  const stream_metrics& dp_m;
  const imu_history& imu_hist;
  double imu_hz = 0.0;
  float depth_vis_min = 0.3f;
  float depth_vis_max = 6.0f;
  depth_colormap_mode cmap_mode = depth_colormap_mode::turbo;
  int& maximized_tile;
  tile_view_state* tile_views = nullptr;
  const ImGuiIO& io;
};

inline void draw_depth_colorbar(float width, float min_m, float max_m, depth_colormap_mode mode) {
  const float bar_w = std::max(80.0f, width);
  const float bar_h = 12.0f;
  const ImVec2 p0 = ImGui::GetCursorScreenPos();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  constexpr int k_segs = 32;
  const float seg_w = bar_w / static_cast<float>(k_segs);
  for (int i = 0; i < k_segs; ++i) {
    const float t = static_cast<float>(i) / static_cast<float>(k_segs - 1);
    const auto c = depth_colormap(t, mode);
    dl->AddRectFilled(
        ImVec2(p0.x + i * seg_w, p0.y),
        ImVec2(p0.x + (i + 1) * seg_w + 0.5f, p0.y + bar_h),
        IM_COL32(c.r, c.g, c.b, 255));
  }
  dl->AddRect(p0, ImVec2(p0.x + bar_w, p0.y + bar_h), IM_COL32(180, 180, 180, 180));
  ImGui::Dummy(ImVec2(bar_w, bar_h + 2.0f));
  char lo[32], hi[32];
  std::snprintf(lo, sizeof(lo), "%.2f m", min_m);
  std::snprintf(hi, sizeof(hi), "%.2f m", max_m);
  ImGui::TextUnformatted(lo);
  const float hi_w = ImGui::CalcTextSize(hi).x;
  ImGui::SameLine(std::max(ImGui::GetCursorPosX() + 10.0f, bar_w - hi_w + 8.0f));
  ImGui::TextUnformatted(hi);
}

inline image_hover_info draw_zoomable_image(const gl_texture& tex,
                                            float box_w, float box_h,
                                            tile_view_state& view,
                                            const ImGuiIO& io) {
  image_hover_info hi{};
  if (!tex.valid() || box_w <= 10.0f || box_h <= 10.0f) {
    ImGui::TextDisabled("%s", tr("Waiting for frames..."));
    return hi;
  }

  const float tex_w = static_cast<float>(tex.width());
  const float tex_h = static_cast<float>(tex.height());
  const float scale = std::min(box_w / tex_w, box_h / tex_h);
  const float disp_w = std::max(1.0f, tex_w * scale);
  const float disp_h = std::max(1.0f, tex_h * scale);

  const float pad_x = std::max(0.0f, (box_w - disp_w) * 0.5f);
  const float pad_y = std::max(0.0f, (box_h - disp_h) * 0.5f);
  ImGui::SetCursorPosX(ImGui::GetCursorPosX() + pad_x);
  ImGui::SetCursorPosY(ImGui::GetCursorPosY() + pad_y);

  float u0 = 0.0f, v0 = 0.0f, u1 = 1.0f, v1 = 1.0f;
  view.uv_bounds(u0, v0, u1, v1);

  const ImVec2 p0 = ImGui::GetCursorScreenPos();
  ImGui::Image(static_cast<ImTextureID>(static_cast<uintptr_t>(tex.id())),
               ImVec2(disp_w, disp_h), ImVec2(u0, v0), ImVec2(u1, v1));

  if (ImGui::IsItemHovered()) {
    const float su = (io.MousePos.x - p0.x) / disp_w;
    const float sv = (io.MousePos.y - p0.y) / disp_h;
    if (io.MouseWheel != 0.0f) view.apply_zoom(io.MouseWheel, su, sv);
    if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) view.reset();
    if (view.zoom > 1.0f && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
      view.apply_pan(io.MouseDelta.x / disp_w, io.MouseDelta.y / disp_h);
    }
    hi.hovered = true;
    view.screen_to_image_uv(su, sv, hi.img_u, hi.img_v);
  }
  return hi;
}

inline bool draw_tile_header(const char* title, int w, int h,
                             const stream_metrics& m,
                             int tid, int& maximized_tile,
                             tile_view_state* view,
                             ImU32 dot_col = IM_COL32(0, 208, 132, 255)) {
  draw_status_dot(dot_col, 3.8f);
  ImGui::SameLine(0.0f, 5.0f);
  ImGui::Text("%s", title);
  if (w > 0 && h > 0) {
    ImGui::SameLine();
    ImGui::TextDisabled("%dx%d  ·  %.1f fps", w, h, m.fps);
  }
  const bool is_max = (maximized_tile == tid);
  const float btn_w = is_max ? 56.0f : 44.0f;
  const float zoom_btn_w = (view && view->zoom > 1.01f) ? 54.0f : 0.0f;
  const float right_x =
      ImGui::GetWindowContentRegionMax().x - btn_w - zoom_btn_w - (zoom_btn_w > 0 ? 6.0f : 0.0f);
  if (right_x > ImGui::GetCursorPosX()) ImGui::SameLine(right_x);
  else ImGui::SameLine();

  if (view && view->zoom > 1.01f) {
    char zlbl[24];
    std::snprintf(zlbl, sizeof(zlbl), "%.1fx##z%d", view->zoom, tid);
    if (ImGui::SmallButton(zlbl)) view->reset();
    ImGui::SameLine();
  }
  char mlbl[24];
  std::snprintf(mlbl, sizeof(mlbl), "%s##m%d", is_max ? tr("Grid") : tr("Max"), tid);
  if (ImGui::SmallButton(mlbl)) maximized_tile = is_max ? -1 : tid;
  ImGui::Separator();
  return is_max;
}

inline void draw_2d_viewport(const viewport_2d_context& ctx) {
  std::vector<int> active_tiles;
  if (ctx.ctrl.stereo_running() || ctx.stereo_tex.valid()) active_tiles.push_back(k_tile_stereo);
  if (ctx.ctrl.rgb_running() || ctx.rgb_tex.valid()) active_tiles.push_back(k_tile_rgb);
  if (ctx.ctrl.depth_running() || ctx.depth_tex.valid()) active_tiles.push_back(k_tile_depth);
  if ((ctx.ctrl.depth_running() && ctx.rect_tex.valid()) || ctx.rect_tex.valid()) {
    active_tiles.push_back(k_tile_rectified);
  }
  if (ctx.ctrl.imu_running() || ctx.imu_hist.total_samples > 0) active_tiles.push_back(k_tile_imu);

  if (ctx.maximized_tile >= 0 &&
      std::find(active_tiles.begin(), active_tiles.end(), ctx.maximized_tile) == active_tiles.end()) {
    ctx.maximized_tile = -1;
  }
  std::vector<int> visible_tiles;
  if (ctx.maximized_tile >= 0) visible_tiles.push_back(ctx.maximized_tile);
  else visible_tiles = active_tiles;

  if (visible_tiles.empty()) {
    ImGui::TextDisabled("%s", tr("Enable one or more streams in the left panel to begin."));
    return;
  }

  const ImVec2 avail = ImGui::GetContentRegionAvail();
  constexpr float k_gap = 8.0f;
  const auto grid = compute_grid_layout(static_cast<int>(visible_tiles.size()), avail.x, avail.y, k_gap);

  for (std::size_t idx = 0; idx < visible_tiles.size(); ++idx) {
    const int tid = visible_tiles[idx];
    if (static_cast<int>(idx) % grid.cols != 0) ImGui::SameLine(0.0f, k_gap);

    char child_id[32];
    std::snprintf(child_id, sizeof(child_id), "tile_%d", tid);
    ImGui::BeginChild(child_id, ImVec2(grid.tile_w, grid.tile_h), true,
                      ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);

    if (tid == k_tile_stereo) {
      draw_tile_header(tr("Stereo L/R"), ctx.stereo_tex.width(), ctx.stereo_tex.height(),
                       ctx.st_m, tid, ctx.maximized_tile, &ctx.tile_views[tid]);
      const ImVec2 inner = ImGui::GetContentRegionAvail();
      const auto hi = draw_zoomable_image(ctx.stereo_tex, inner.x, inner.y, ctx.tile_views[tid], ctx.io);
      if (hi.hovered && !ctx.stereo_mono.empty()) {
        int px = -1, py = -1;
        std::uint8_t val = 0;
        if (sample_mono_at_uv(ctx.stereo_mono.data(), ctx.sw, ctx.sh,
                              hi.img_u, hi.img_v, px, py, val)) {
          ImGui::SetTooltip("(%d, %d) mono=%u", px, py, static_cast<unsigned>(val));
        }
      }
    } else if (tid == k_tile_rgb) {
      draw_tile_header(tr("Middle RGB"), ctx.rgb_tex.width(), ctx.rgb_tex.height(),
                       ctx.rgb_m, tid, ctx.maximized_tile, &ctx.tile_views[tid]);
      const ImVec2 inner = ImGui::GetContentRegionAvail();
      const auto hi = draw_zoomable_image(ctx.rgb_tex, inner.x, inner.y, ctx.tile_views[tid], ctx.io);
      if (hi.hovered && !ctx.rgb_rgb24.empty()) {
        int px = -1, py = -1;
        rgb8 c{};
        if (sample_rgb_at_uv(ctx.rgb_rgb24.data(), ctx.rw, ctx.rh, hi.img_u, hi.img_v, px, py, c)) {
          ImGui::SetTooltip("(%d, %d) RGB=(%u, %u, %u)", px, py,
                            static_cast<unsigned>(c.r), static_cast<unsigned>(c.g),
                            static_cast<unsigned>(c.b));
        }
      }
    } else if (tid == k_tile_depth) {
      draw_tile_header(tr("Depth"), ctx.depth_tex.width(), ctx.depth_tex.height(),
                       ctx.dp_m, tid, ctx.maximized_tile, &ctx.tile_views[tid]);
      const ImVec2 inner = ImGui::GetContentRegionAvail();
      const float bar_reserve = 34.0f;
      const auto hi = draw_zoomable_image(ctx.depth_tex, inner.x,
                                          std::max(40.0f, inner.y - bar_reserve),
                                          ctx.tile_views[tid], ctx.io);
      if (hi.hovered && !ctx.depth_m.empty()) {
        int px = -1, py = -1;
        const float z = sample_depth_at_uv(ctx.depth_m.data(), ctx.dw, ctx.dh,
                                           hi.img_u, hi.img_v, px, py);
        if (z > 0.0f) ImGui::SetTooltip("(%d, %d): %.3f m", px, py, z);
        else if (px >= 0) ImGui::SetTooltip(tr("(%d, %d): invalid"), px, py);
      }
      draw_depth_colorbar(inner.x, ctx.depth_vis_min, ctx.depth_vis_max, ctx.cmap_mode);
    } else if (tid == k_tile_rectified) {
      draw_tile_header(tr("Rectified (L | R)"), ctx.rect_tex.width(), ctx.rect_tex.height(),
                       ctx.dp_m, tid, ctx.maximized_tile, &ctx.tile_views[tid]);
      const ImVec2 inner = ImGui::GetContentRegionAvail();
      const auto hi = draw_zoomable_image(ctx.rect_tex, inner.x, inner.y, ctx.tile_views[tid], ctx.io);
      if (hi.hovered && !ctx.rect_rgb24.empty()) {
        int px = -1, py = -1;
        rgb8 c{};
        if (sample_rgb_at_uv(ctx.rect_rgb24.data(), ctx.rect_tex.width(),
                             ctx.rect_tex.height(), hi.img_u, hi.img_v, px, py, c)) {
          const bool is_right = (px >= ctx.rect_tex.width() / 2);
          const int ex = is_right ? (px - ctx.rect_tex.width() / 2) : px;
          ImGui::SetTooltip("%s (%d, %d) mono=%u", is_right ? "R" : "L", ex, py,
                            static_cast<unsigned>(c.r));
        }
      }
    } else if (tid == k_tile_imu) {
      stream_metrics im_m{ctx.imu_hz, ctx.imu_hist.total_samples, ctx.imu_hist.latest.timestamp_ns};
      draw_tile_header(tr("IMU (6-Axis)"), 0, 0, im_m, tid, ctx.maximized_tile, nullptr);
      const double ax = ctx.imu_hist.latest.accel_mps2[0];
      const double ay = ctx.imu_hist.latest.accel_mps2[1];
      const double az = ctx.imu_hist.latest.accel_mps2[2];
      const double amag = std::sqrt(ax * ax + ay * ay + az * az);
      ImGui::Text(tr("Rate: %.0f Hz | Samples: %llu | |a|=%.2f m/s^2"),
                  ctx.imu_hz, static_cast<unsigned long long>(ctx.imu_hist.total_samples), amag);
      ImGui::Text(tr("Accel (m/s^2): X=%+.2f  Y=%+.2f  Z=%+.2f"), ax, ay, az);
      const ImVec2 inner = ImGui::GetContentRegionAvail();
      const float plot_w = std::max(80.0f, (inner.x - 16.0f) / 3.0f);
      const float plot_h = std::max(36.0f, (inner.y - 38.0f) * 0.5f);
      if (ctx.imu_hist.plot_count() > 0) {
        const int pc = ctx.imu_hist.plot_count();
        const int po = ctx.imu_hist.plot_offset();
        ImGui::PlotLines("##ax", ctx.imu_hist.ax.data(), pc, po, "ax", -20.0f, 20.0f, ImVec2(plot_w, plot_h));
        ImGui::SameLine();
        ImGui::PlotLines("##ay", ctx.imu_hist.ay.data(), pc, po, "ay", -20.0f, 20.0f, ImVec2(plot_w, plot_h));
        ImGui::SameLine();
        ImGui::PlotLines("##az", ctx.imu_hist.az.data(), pc, po, "az", -20.0f, 20.0f, ImVec2(plot_w, plot_h));
      }
      ImGui::Text(tr("Gyro (rad/s):  X=%+.3f  Y=%+.3f  Z=%+.3f"),
                  ctx.imu_hist.latest.gyro_rads[0], ctx.imu_hist.latest.gyro_rads[1],
                  ctx.imu_hist.latest.gyro_rads[2]);
      if (ctx.imu_hist.plot_count() > 0) {
        const int pc = ctx.imu_hist.plot_count();
        const int po = ctx.imu_hist.plot_offset();
        ImGui::PlotLines("##gx", ctx.imu_hist.gx.data(), pc, po, "gx", -3.0f, 3.0f, ImVec2(plot_w, plot_h));
        ImGui::SameLine();
        ImGui::PlotLines("##gy", ctx.imu_hist.gy.data(), pc, po, "gy", -3.0f, 3.0f, ImVec2(plot_w, plot_h));
        ImGui::SameLine();
        ImGui::PlotLines("##gz", ctx.imu_hist.gz.data(), pc, po, "gz", -3.0f, 3.0f, ImVec2(plot_w, plot_h));
      }
    }

    ImGui::EndChild();
  }
}

}  // namespace wwc_viewer
