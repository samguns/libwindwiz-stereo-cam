// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <imgui.h>

#include <algorithm>
#include <cstdio>

namespace wwc_viewer {

inline bool font_file_exists(const char* path) {
  if (std::FILE* f = std::fopen(path, "rb")) {
    std::fclose(f);
    return true;
  }
  return false;
}

// Merge a Simplified Chinese face into the current atlas. Returns true on success.
inline bool merge_cjk_font(float size_px) {
  ImGuiIO& io = ImGui::GetIO();
  struct cjk_candidate {
    const char* path;
    int font_no;
  };
  static constexpr cjk_candidate k_candidates[] = {
      {"/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 2},
      {"/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc", 2},
      {"/usr/share/fonts/truetype/wqy/wqy-microhei.ttc", 0},
      {"/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf", 0},
      {"C:\\Windows\\Fonts\\msyh.ttc", 0},
      {"C:\\Windows\\Fonts\\msyh.ttf", 0},
      {"C:\\Windows\\Fonts\\simsun.ttc", 0},
      {"C:\\Windows\\Fonts\\simhei.ttf", 0},
  };
  // Full CJK range: the common 2500-character set omits UI glyphs such as 曝, 畸, and 阈.
  const ImWchar* ranges = io.Fonts->GetGlyphRangesChineseFull();
  for (const auto& cand : k_candidates) {
    if (!font_file_exists(cand.path)) continue;
    ImFontConfig cfg;
    cfg.MergeMode = true;
    cfg.PixelSnapH = true;
    cfg.FontNo = cand.font_no;
    cfg.OversampleH = 1;
    cfg.OversampleV = 1;
    if (io.Fonts->AddFontFromFileTTF(cand.path, size_px, &cfg, ranges) != nullptr) {
      return true;
    }
    if (cand.font_no != 0) {
      cfg.FontNo = 0;
      if (io.Fonts->AddFontFromFileTTF(cand.path, size_px, &cfg, ranges) != nullptr) {
        return true;
      }
    }
  }
  return false;
}

// Load a clean system TrueType sans-serif font (falls back to ImGui default if none found).
// Returns true when a Simplified Chinese face was merged into the atlas.
inline bool load_realsense_font(float size_px = 15.0f) {
  ImGuiIO& io = ImGui::GetIO();
  static constexpr const char* k_candidates[] = {
      "/usr/share/fonts/truetype/ubuntu/Ubuntu-R.ttf",
      "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
      "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
      "/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf",
      "C:\\Windows\\Fonts\\segoeui.ttf",
  };
  bool latin_loaded = false;
  for (const char* path : k_candidates) {
    if (!font_file_exists(path)) continue;
    ImFontConfig cfg;
    cfg.OversampleH = 2;
    cfg.OversampleV = 2;
    cfg.PixelSnapH = true;
    if (io.Fonts->AddFontFromFileTTF(path, size_px, &cfg) != nullptr) {
      latin_loaded = true;
      break;
    }
  }
  if (!latin_loaded) io.Fonts->AddFontDefault();
  return merge_cjk_font(size_px);
}

// RealSense Viewer inspired dark slate + cyan (#00A8E8) theme.
inline void apply_realsense_theme() {
  ImGuiStyle& s = ImGui::GetStyle();
  s.WindowPadding = ImVec2(10.0f, 10.0f);
  s.FramePadding = ImVec2(8.0f, 5.0f);
  s.CellPadding = ImVec2(6.0f, 4.0f);
  s.ItemSpacing = ImVec2(8.0f, 6.0f);
  s.ItemInnerSpacing = ImVec2(6.0f, 4.0f);
  s.IndentSpacing = 16.0f;
  s.ScrollbarSize = 11.0f;
  s.GrabMinSize = 10.0f;

  s.WindowBorderSize = 1.0f;
  s.ChildBorderSize = 1.0f;
  s.PopupBorderSize = 1.0f;
  s.FrameBorderSize = 0.0f;
  s.TabBorderSize = 0.0f;

  s.WindowRounding = 0.0f;
  s.ChildRounding = 6.0f;
  s.FrameRounding = 4.0f;
  s.PopupRounding = 5.0f;
  s.ScrollbarRounding = 6.0f;
  s.GrabRounding = 4.0f;
  s.TabRounding = 4.0f;

  ImVec4* c = s.Colors;
  const ImVec4 cyan        = ImVec4(0.00f, 0.66f, 0.91f, 1.00f);  // #00A8E8
  const ImVec4 cyan_hover  = ImVec4(0.10f, 0.75f, 0.98f, 1.00f);
  const ImVec4 cyan_active = ImVec4(0.00f, 0.54f, 0.76f, 1.00f);
  const ImVec4 bg_dark     = ImVec4(0.095f, 0.110f, 0.135f, 1.00f);
  const ImVec4 bg_panel    = ImVec4(0.118f, 0.137f, 0.168f, 1.00f);
  const ImVec4 bg_card     = ImVec4(0.145f, 0.168f, 0.205f, 1.00f);
  const ImVec4 bg_frame    = ImVec4(0.180f, 0.208f, 0.255f, 1.00f);
  const ImVec4 bg_hover    = ImVec4(0.225f, 0.262f, 0.320f, 1.00f);
  const ImVec4 border      = ImVec4(0.220f, 0.255f, 0.315f, 0.85f);

  c[ImGuiCol_Text]                 = ImVec4(0.92f, 0.94f, 0.97f, 1.00f);
  c[ImGuiCol_TextDisabled]         = ImVec4(0.52f, 0.57f, 0.65f, 1.00f);
  c[ImGuiCol_WindowBg]             = bg_panel;
  c[ImGuiCol_ChildBg]              = bg_card;
  c[ImGuiCol_PopupBg]              = ImVec4(0.13f, 0.15f, 0.19f, 0.98f);
  c[ImGuiCol_Border]               = border;
  c[ImGuiCol_BorderShadow]         = ImVec4(0, 0, 0, 0);
  c[ImGuiCol_FrameBg]              = bg_frame;
  c[ImGuiCol_FrameBgHovered]       = bg_hover;
  c[ImGuiCol_FrameBgActive]        = ImVec4(0.26f, 0.31f, 0.38f, 1.00f);
  c[ImGuiCol_TitleBg]              = bg_dark;
  c[ImGuiCol_TitleBgActive]        = bg_dark;
  c[ImGuiCol_TitleBgCollapsed]     = bg_dark;
  c[ImGuiCol_MenuBarBg]            = bg_dark;
  c[ImGuiCol_ScrollbarBg]          = ImVec4(0.09f, 0.10f, 0.12f, 0.60f);
  c[ImGuiCol_ScrollbarGrab]        = ImVec4(0.27f, 0.31f, 0.38f, 1.00f);
  c[ImGuiCol_ScrollbarGrabHovered] = ImVec4(0.35f, 0.40f, 0.49f, 1.00f);
  c[ImGuiCol_ScrollbarGrabActive]  = cyan;
  c[ImGuiCol_CheckMark]            = cyan_hover;
  c[ImGuiCol_SliderGrab]           = cyan;
  c[ImGuiCol_SliderGrabActive]     = cyan_hover;
  c[ImGuiCol_Button]               = ImVec4(0.19f, 0.23f, 0.29f, 1.00f);
  c[ImGuiCol_ButtonHovered]        = ImVec4(0.24f, 0.29f, 0.37f, 1.00f);
  c[ImGuiCol_ButtonActive]         = cyan_active;
  c[ImGuiCol_Header]               = ImVec4(0.16f, 0.19f, 0.24f, 1.00f);
  c[ImGuiCol_HeaderHovered]        = ImVec4(0.21f, 0.26f, 0.33f, 1.00f);
  c[ImGuiCol_HeaderActive]         = cyan_active;
  c[ImGuiCol_Separator]            = border;
  c[ImGuiCol_SeparatorHovered]     = cyan;
  c[ImGuiCol_SeparatorActive]      = cyan_hover;
  c[ImGuiCol_Tab]                  = ImVec4(0.14f, 0.17f, 0.21f, 1.00f);
  c[ImGuiCol_TabHovered]           = cyan_hover;
  c[ImGuiCol_TabActive]            = cyan;
  c[ImGuiCol_PlotLines]            = cyan_hover;
  c[ImGuiCol_PlotLinesHovered]     = ImVec4(1.00f, 0.78f, 0.25f, 1.00f);
  c[ImGuiCol_TableHeaderBg]        = bg_dark;
  c[ImGuiCol_TableBorderStrong]    = border;
  c[ImGuiCol_TableBorderLight]     = ImVec4(0.20f, 0.23f, 0.28f, 0.60f);
}

// Inline colored status dot.
inline void draw_status_dot(ImU32 col, float radius = 4.0f) {
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const float line_h = ImGui::GetTextLineHeight();
  ImGui::GetWindowDrawList()->AddCircleFilled(
      ImVec2(p.x + radius, p.y + line_h * 0.5f), radius, col, 16);
  ImGui::Dummy(ImVec2(radius * 2.0f + 2.0f, line_h));
}

// RealSense Viewer style rounded pill toggle switch. Returns true when toggled.
inline bool draw_toggle_switch(const char* id, bool* v) {
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const float h = 16.0f;
  const float w = 32.0f;
  const float r = h * 0.5f;
  const float y_off = std::max(0.0f, (ImGui::GetFrameHeight() - h) * 0.5f);
  const ImVec2 p0(p.x, p.y + y_off);

  ImGui::InvisibleButton(id, ImVec2(w, std::max(h, ImGui::GetFrameHeight())));
  const bool clicked = ImGui::IsItemClicked();
  if (clicked) *v = !(*v);
  const bool hovered = ImGui::IsItemHovered();

  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImU32 track_col =
      *v ? (hovered ? IM_COL32(22, 178, 232, 255) : IM_COL32(0, 152, 210, 255))
         : (hovered ? IM_COL32(82, 94, 112, 255) : IM_COL32(58, 68, 84, 255));
  dl->AddRectFilled(p0, ImVec2(p0.x + w, p0.y + h), track_col, r);
  dl->AddRect(p0, ImVec2(p0.x + w, p0.y + h), IM_COL32(255, 255, 255, 28), r);

  const float cx = *v ? (p0.x + w - r) : (p0.x + r);
  dl->AddCircleFilled(ImVec2(cx, p0.y + r), r - 2.2f, IM_COL32(244, 248, 252, 255), 18);
  return clicked;
}

// RealSense Viewer style segmented 2D / 3D mode switcher with crisp cyan bottom accent.
inline bool draw_mode_segmented(int& active_tab) {
  const int prev = active_tab;
  const float btn_w = 50.0f;
  const float btn_h = 26.0f;

  ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(2.0f, 0.0f));
  ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 3.0f);

  auto seg_btn = [&](const char* label, int idx) {
    const bool sel = (active_tab == idx);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    if (sel) {
      ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.20f, 0.26f, 1.00f));
      ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.20f, 0.25f, 0.32f, 1.00f));
      ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.14f, 0.18f, 0.24f, 1.00f));
      ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.98f, 1.00f, 1.00f));
    } else {
      ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.11f, 0.13f, 0.16f, 1.00f));
      ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.16f, 0.19f, 0.24f, 1.00f));
      ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.14f, 0.17f, 0.22f, 1.00f));
      ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.58f, 0.64f, 0.72f, 1.00f));
    }
    if (ImGui::Button(label, ImVec2(btn_w, btn_h))) {
      active_tab = idx;
    }
    if (sel) {
      ImGui::GetWindowDrawList()->AddRectFilled(
          ImVec2(p0.x + 2.0f, p0.y + btn_h - 2.5f),
          ImVec2(p0.x + btn_w - 2.0f, p0.y + btn_h),
          IM_COL32(0, 168, 232, 255), 1.0f);
    }
    ImGui::PopStyleColor(4);
  };

  seg_btn("2D", 0);
  ImGui::SameLine();
  seg_btn("3D", 1);

  ImGui::PopStyleVar(2);
  return active_tab != prev;
}

// Restrained RealSense-style toolbar toggle with subtle cyan accent underline when active.
inline bool draw_pill_toggle(const char* label, bool* active) {
  const bool on = *active;
  if (on) {
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.21f, 0.28f, 1.00f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.21f, 0.27f, 0.35f, 1.00f));
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.42f, 0.85f, 1.00f, 1.00f));
  } else {
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.12f, 0.14f, 0.18f, 0.00f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.19f, 0.23f, 0.29f, 1.00f));
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.66f, 0.72f, 0.80f, 1.00f));
  }
  const bool clicked = ImGui::SmallButton(label);
  if (on) {
    const ImVec2 rmin = ImGui::GetItemRectMin();
    const ImVec2 rmax = ImGui::GetItemRectMax();
    ImGui::GetWindowDrawList()->AddRectFilled(
        ImVec2(rmin.x + 2.0f, rmax.y - 2.0f),
        ImVec2(rmax.x - 2.0f, rmax.y),
        IM_COL32(0, 168, 232, 230), 1.0f);
  }
  if (clicked) *active = !(*active);
  ImGui::PopStyleColor(3);
  return clicked;
}

}  // namespace wwc_viewer
