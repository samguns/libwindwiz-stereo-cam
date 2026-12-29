// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "i18n.hpp"
#include "stream_controller.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace wwc_viewer {

struct calib_modal_state {
  bool open_requested = false;
  wwc::calibration_view edit;
  wwc::calibration_view orig;
  bool loaded = false;
  bool unlocked = false;
  std::string message;
};

// RealSense-style CAMERA CALIBRATION modal with structured numeric grids,
// Load/Save/Restore actions, and "I know what I'm doing" safety lock.
// Returns true if live calibration was modified (caller should mark 3D VBO dirty).
inline bool draw_calibration_modal(calib_modal_state& st,
                                   stream_controller& ctrl,
                                   char* profile_buf,
                                   std::size_t profile_buf_size,
                                   const ImGuiIO& io) {
  bool vbo_invalidated = false;

  if (st.open_requested) {
    // Reading the factory calibration must also work before the first stream.
    if (!ctrl.has_calibration()) ctrl.ensure_open();
    if (!ctrl.has_calibration() && profile_buf[0] != '\0') {
      ctrl.load_profile(profile_buf);
    }
    if (ctrl.has_calibration()) {
      st.edit = ctrl.calibration();
      st.orig = st.edit;
      st.loaded = true;
    } else {
      st.loaded = false;
    }
    st.unlocked = false;
    st.message.clear();
    ImGui::OpenPopup("###CAMERA CALIBRATION");
    st.open_requested = false;
  }

  ImGui::SetNextWindowSize(ImVec2(660.0f, 600.0f), ImGuiCond_Appearing);
  ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x * 0.5f, io.DisplaySize.y * 0.5f),
                          ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
  ImGui::PushStyleColor(ImGuiCol_PopupBg, ImVec4(0.115f, 0.138f, 0.170f, 0.99f));

  const std::string calib_title = tr_id("CAMERA CALIBRATION", "CAMERA CALIBRATION");
  if (ImGui::BeginPopupModal(calib_title.c_str(), nullptr, ImGuiWindowFlags_NoScrollbar)) {
    // Top action strip (Load... / Save As... / Restore)
    ImGui::SetNextItemWidth(340.0f);
    ImGui::InputText("##calib_path", profile_buf, profile_buf_size);
    ImGui::SameLine();
    if (ImGui::Button(tr_id("Load...", "calib_load").c_str())) {
      if (ctrl.load_profile(profile_buf) && ctrl.has_calibration()) {
        st.edit = ctrl.calibration();
        st.orig = st.edit;
        st.loaded = true;
        st.message = "Loaded profile from disk";
      } else {
        st.message = ctrl.status();
      }
    }
    ImGui::SameLine();
    if (ImGui::Button(tr_id("Save As...", "calib_save").c_str()) && st.loaded) {
      if (wwc::save_calibration_file(profile_buf, st.edit)) {
        st.message = "Saved calibration to " + std::string(profile_buf);
      } else {
        st.message = "Failed to save calibration file";
      }
    }
    ImGui::SameLine();
    if (ImGui::Button(tr_id("Restore", "calib_restore").c_str()) && st.loaded) {
      st.edit = st.orig;
      st.message = "Restored original values";
    }
    if (!st.message.empty()) {
      const std::string shown = translate_status(st.message);
      ImGui::TextColored(ImVec4(0.42f, 0.85f, 1.0f, 1.0f), "%s", shown.c_str());
    }
    ImGui::Separator();

    // Scrollable matrix table body
    const float footer_h = 40.0f;
    ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.085f, 0.102f, 0.128f, 1.0f));
    ImGui::BeginChild("##CalibScroll", ImVec2(0, -footer_h), true);
    if (!st.loaded || st.edit.eyes.size() < 2) {
      ImGui::TextWrapped("%s",
          tr("No calibration is available. The calibration is read from the connected camera's ROM. "
             "To use a profile file instead, enter its profile.json path above and click Load..."));
    } else {
      const ImGuiInputTextFlags cell_flags =
          st.unlocked ? ImGuiInputTextFlags_None : ImGuiInputTextFlags_ReadOnly;
      ImGui::PushStyleColor(ImGuiCol_FrameBg,
                            st.unlocked ? ImVec4(0.07f, 0.10f, 0.15f, 1.0f)
                                        : ImVec4(0.055f, 0.068f, 0.088f, 1.0f));
      ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(6.0f, 4.0f));

      auto draw_mat3 = [&](const char* label, const char* id_prefix, std::vector<double>& m,
                           const char* fmt = "%.5f") {
        if (m.size() < 9) return;
        if (ImGui::BeginTable(id_prefix, 4, ImGuiTableFlags_SizingStretchProp)) {
          ImGui::TableSetupColumn("lbl", ImGuiTableColumnFlags_WidthFixed, 225.0f);
          ImGui::TableSetupColumn("c0", ImGuiTableColumnFlags_WidthStretch);
          ImGui::TableSetupColumn("c1", ImGuiTableColumnFlags_WidthStretch);
          ImGui::TableSetupColumn("c2", ImGuiTableColumnFlags_WidthStretch);
          for (int r = 0; r < 3; ++r) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            if (r == 0) ImGui::TextUnformatted(tr(label));
            for (int c = 0; c < 3; ++c) {
              ImGui::TableSetColumnIndex(c + 1);
              char cid[48];
              std::snprintf(cid, sizeof(cid), "##%s_%d_%d", id_prefix, r, c);
              ImGui::SetNextItemWidth(-1.0f);
              ImGui::InputDouble(cid, &m[static_cast<std::size_t>(r * 3 + c)], 0.0, 0.0, fmt,
                                 cell_flags);
            }
          }
          ImGui::EndTable();
        }
        ImGui::Spacing();
      };

      auto draw_vec_row = [&](const char* label, const char* id_prefix, std::vector<double>& v,
                              std::size_t offset, std::size_t count, const char* fmt = "%.5f") {
        if (v.size() < offset + count || count == 0) return;
        const int cols = static_cast<int>(count) + 1;
        if (ImGui::BeginTable(id_prefix, cols, ImGuiTableFlags_SizingStretchProp)) {
          ImGui::TableSetupColumn("lbl", ImGuiTableColumnFlags_WidthFixed, 225.0f);
          for (std::size_t c = 0; c < count; ++c) {
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthStretch);
          }
          ImGui::TableNextRow();
          ImGui::TableSetColumnIndex(0);
          ImGui::TextUnformatted(tr(label));
          for (std::size_t c = 0; c < count; ++c) {
            ImGui::TableSetColumnIndex(static_cast<int>(c) + 1);
            char cid[48];
            std::snprintf(cid, sizeof(cid), "##%s_%zu", id_prefix, c);
            ImGui::SetNextItemWidth(-1.0f);
            ImGui::InputDouble(cid, &v[offset + c], 0.0, 0.0, fmt, cell_flags);
          }
          ImGui::EndTable();
        }
        ImGui::Spacing();
      };

      ImGui::TextDisabled(tr("Device S/N: %s   ·   Stereo: %dx%d   ·   Models: %s / %s"),
                          st.edit.device_serial.c_str(), st.edit.width, st.edit.height,
                          st.edit.eyes[0].distortion_model.c_str(),
                          st.edit.eyes[1].distortion_model.c_str());
      ImGui::Separator();

      ImGui::TextDisabled("%s", tr("Left Stereo Camera (cam0)"));
      draw_mat3("Left (cam0) Intrinsics (K0):", "lk", st.edit.eyes[0].K, "%.3f");
      draw_vec_row("Left (cam0) Distortion (D0):", "ld", st.edit.eyes[0].D, 0,
                   std::min<std::size_t>(5, st.edit.eyes[0].D.size()), "%.5f");
      draw_mat3("World to Left (cam0) Rotation:", "lr", st.edit.eyes[0].R, "%.5f");

      ImGui::Separator();
      ImGui::TextDisabled("%s", tr("Right Stereo Camera (cam1)"));
      draw_mat3("Right (cam1) Intrinsics (K1):", "rk", st.edit.eyes[1].K, "%.3f");
      draw_vec_row("Right (cam1) Distortion (D1):", "rd", st.edit.eyes[1].D, 0,
                   std::min<std::size_t>(5, st.edit.eyes[1].D.size()), "%.5f");
      draw_mat3("World to Right (cam1) Rotation:", "rr", st.edit.eyes[1].R, "%.5f");

      if (st.edit.has_rgb && st.edit.rgb.K.size() == 9 && st.edit.rgb.T_rgb_cam0.size() == 16) {
        ImGui::Separator();
        ImGui::TextDisabled(tr("RGB Camera (cam2): %dx%d  [%s]"),
                            st.edit.rgb.width, st.edit.rgb.height,
                            st.edit.rgb.distortion_model.c_str());
        draw_mat3("RGB (cam2) Intrinsics (K_rgb):", "rgbk", st.edit.rgb.K, "%.3f");
        draw_vec_row("RGB (cam2) Distortion (D_rgb):", "rgbd", st.edit.rgb.D, 0,
                     std::min<std::size_t>(5, st.edit.rgb.D.size()), "%.5f");
        std::vector<double> r_rgb(9), t_rgb(3);
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < 3; ++c) r_rgb[r * 3 + c] = st.edit.rgb.T_rgb_cam0[r * 4 + c];
          t_rgb[r] = st.edit.rgb.T_rgb_cam0[r * 4 + 3];
        }
        draw_mat3("Left (cam0) to RGB Rotation:", "rgbr", r_rgb, "%.5f");
        draw_vec_row("Left (cam0) to RGB Trans (m):", "rgbt", t_rgb, 0, 3, "%.5f");
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < 3; ++c) st.edit.rgb.T_rgb_cam0[r * 4 + c] = r_rgb[r * 3 + c];
          st.edit.rgb.T_rgb_cam0[r * 4 + 3] = t_rgb[r];
        }
      }

      ImGui::Separator();
      ImGui::TextDisabled("IMU");
      if (st.edit.has_imu_extrinsic && st.edit.T_cam0_imu.size() == 16) {
        std::vector<double> r_imu(9), t_imu(3);
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < 3; ++c) r_imu[r * 3 + c] = st.edit.T_cam0_imu[r * 4 + c];
          t_imu[r] = st.edit.T_cam0_imu[r * 4 + 3];
        }
        draw_mat3("IMU to Left (cam0) Rotation:", "imur", r_imu, "%.5f");
        draw_vec_row("IMU to Left (cam0) Trans (m):", "imut", t_imu, 0, 3, "%.5f");
        for (int r = 0; r < 3; ++r) {
          for (int c = 0; c < 3; ++c) st.edit.T_cam0_imu[r * 4 + c] = r_imu[r * 3 + c];
          st.edit.T_cam0_imu[r * 4 + 3] = t_imu[r];
        }
      } else {
        ImGui::TextWrapped("%s", tr("This calibration has no IMU pose."));
      }

      ImGui::Spacing();
      ImGui::TextDisabled("%s", tr("Timestamp offset: timeshift_cam_imu = t_imu - t_cam"));
      const char* shift_labels[3] = {
          "Left (cam0) timeshift (s):",
          "Right (cam1) timeshift (s):",
          "RGB (cam2) timeshift (s):",
      };
      const char* shift_ids[3] = {"shift0", "shift1", "shift2"};
      bool any_shift = false;
      for (int i = 0; i < 3; ++i) {
        if (!st.edit.has_timeshift_cam_imu[i]) continue;
        if (i == 2 && !st.edit.has_rgb) continue;
        any_shift = true;
        std::vector<double> shift{st.edit.timeshift_cam_imu[i]};
        draw_vec_row(shift_labels[i], shift_ids[i], shift, 0, 1, "%.9f");
        st.edit.timeshift_cam_imu[i] = shift[0];
      }
      if (!any_shift) {
        ImGui::TextWrapped("%s", tr("This calibration has no camera-to-IMU timestamp offset."));
      }

      // Rectified summary
      ImGui::Separator();
      if (ImGui::BeginTable("##rect_sum", 3, ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupColumn("lbl", ImGuiTableColumnFlags_WidthFixed, 225.0f);
        ImGui::TableSetupColumn("v0", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn("v1", ImGuiTableColumnFlags_WidthStretch);

        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(tr("Rectified Resolution:"));
        ImGui::TableSetColumnIndex(1); ImGui::Text("%d x %d", st.edit.width, st.edit.height);

        if (st.edit.eyes[0].P.size() == 12 && st.edit.eyes[1].P.size() == 12) {
          ImGui::TableNextRow();
          ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(tr("Focal Length (fx, fy):"));
          ImGui::TableSetColumnIndex(1);
          ImGui::SetNextItemWidth(-1.0f);
          ImGui::InputDouble("##rfx", &st.edit.eyes[0].P[0], 0, 0, "%.3f", cell_flags);
          ImGui::TableSetColumnIndex(2);
          ImGui::SetNextItemWidth(-1.0f);
          ImGui::InputDouble("##rfy", &st.edit.eyes[0].P[5], 0, 0, "%.3f", cell_flags);

          ImGui::TableNextRow();
          ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(tr("Principal Point (cx, cy):"));
          ImGui::TableSetColumnIndex(1);
          ImGui::SetNextItemWidth(-1.0f);
          ImGui::InputDouble("##rcx", &st.edit.eyes[0].P[2], 0, 0, "%.3f", cell_flags);
          ImGui::TableSetColumnIndex(2);
          ImGui::SetNextItemWidth(-1.0f);
          ImGui::InputDouble("##rcy", &st.edit.eyes[0].P[6], 0, 0, "%.3f", cell_flags);

          const double baseline_m =
              (std::fabs(st.edit.eyes[1].P[0]) > 1e-6)
                  ? (-st.edit.eyes[1].P[3] / st.edit.eyes[1].P[0])
                  : ctrl.depth_baseline_m();
          ImGui::TableNextRow();
          ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(tr("Stereo Baseline (m):"));
          ImGui::TableSetColumnIndex(1);
          ImGui::Text("%.5f m", baseline_m);
        }
        ImGui::EndTable();
      }

      ImGui::PopStyleVar();
      ImGui::PopStyleColor();
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();

    // Pinned bottom safety bar
    ImGui::Spacing();
    ImGui::Checkbox(tr_id("I know what I'm doing", "calib_unlock").c_str(), &st.unlocked);
    const float right_btns_w = 270.0f;
    ImGui::SameLine(std::max(ImGui::GetCursorPosX() + 12.0f,
                             ImGui::GetWindowContentRegionMax().x - right_btns_w));
    if (ImGui::Button(tr_id("Cancel", "calib_cancel").c_str(), ImVec2(76.0f, 0))) {
      ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(!st.unlocked || !st.loaded);
    if (ImGui::Button(tr_id("Apply", "calib_apply").c_str(), ImVec2(76.0f, 0))) {
      if (ctrl.apply_calibration_live(st.edit)) {
        st.message = "Applied calibration live";
        vbo_invalidated = true;
      }
    }
    ImGui::SameLine();
    if (ImGui::Button(tr_id("Write Profile", "calib_write").c_str(), ImVec2(104.0f, 0))) {
      if (wwc::save_calibration_file(profile_buf, st.edit)) {
        ctrl.apply_calibration_live(st.edit);
        st.orig = st.edit;
        st.message = "Wrote profile & applied live";
        vbo_invalidated = true;
      } else {
        st.message = "Failed to write profile file";
      }
    }
    ImGui::EndDisabled();
    ImGui::EndPopup();
  }
  ImGui::PopStyleColor();

  return vbo_invalidated;
}

}  // namespace wwc_viewer
