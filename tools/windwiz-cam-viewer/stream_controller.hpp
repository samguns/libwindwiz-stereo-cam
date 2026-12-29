// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "session_io.hpp"
#include "viewer_utils.hpp"
#include "windwiz_cam/windwiz_cam.hpp"

#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
#include "windwiz_cam/depth.hpp"
#endif

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace wwc_viewer {

struct stream_metrics {
  double fps = 0.0;
  std::uint64_t sequence = 0;
  std::uint64_t timestamp_ns = 0;
};

struct rgb_align_params {
  bool manual_override = false;  // when false, use factory RGB calibration if present in profile
  float fx_scale = 0.36f;        // fallback RGB focal length as fraction of RGB width (~108 deg HFOV)
  float tx_m = -0.04f;           // cam0 -> RGB translation X (meters, middle RGB ≈ -baseline/2)
  float ty_m = 0.0f;
  float tz_m = 0.0f;
};

// Fixed-size O(1) ring buffer for 6-axis IMU plots (zero heap shifting at 1000 Hz).
struct imu_history {
  static constexpr std::size_t k_max = 256;
  std::array<float, k_max> ax{}, ay{}, az{};
  std::array<float, k_max> gx{}, gy{}, gz{};
  std::size_t count = 0;
  std::size_t head = 0;  // next write slot
  wwc::imu_sample latest{};
  std::uint64_t total_samples = 0;

  void push(const wwc::imu_sample& s) noexcept {
    latest = s;
    ++total_samples;
    ax[head] = static_cast<float>(s.accel_mps2[0]);
    ay[head] = static_cast<float>(s.accel_mps2[1]);
    az[head] = static_cast<float>(s.accel_mps2[2]);
    gx[head] = static_cast<float>(s.gyro_rads[0]);
    gy[head] = static_cast<float>(s.gyro_rads[1]);
    gz[head] = static_cast<float>(s.gyro_rads[2]);
    head = (head + 1u) % k_max;
    if (count < k_max) ++count;
  }

  int plot_count() const noexcept { return static_cast<int>(count); }
  int plot_offset() const noexcept { return (count == k_max) ? static_cast<int>(head) : 0; }
};

class stream_controller {
 public:
  explicit stream_controller(bool demo_mode, const std::string& profile_path)
      : demo_mode_(demo_mode),
        profile_path_(profile_path) {
    refresh_devices();
#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
    start_depth_worker();
#endif
  }

  ~stream_controller() {
    stop_all();
#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
    stop_depth_worker();
#endif
  }

  void refresh_devices() {
    if (demo_mode_) {
      devices_.clear();
      wwc::device_info d;
      d.usb_vendor = "0403";
      d.usb_product = "6030";
      d.serial = "DEMO-0001";
      d.usb_speed_mbps = 5000.0;
      d.stereo_node = "demo://stereo";
      d.rgb_node = "demo://rgb";
      d.imu_node = "demo://imu";
      devices_.push_back(d);
      set_status("Demo mode active");
      return;
    }
    try {
      devices_ = ctx_.query_devices();
      set_status(devices_.empty()
                     ? "No WindWiz device found"
                     : ("Found " + std::to_string(devices_.size()) + " device(s)"));
    } catch (const std::exception& e) {
      set_status(std::string("Discovery error: ") + e.what());
    }
  }

  const std::vector<wwc::device_info>& devices() const noexcept { return devices_; }
  std::string status() const {
    std::lock_guard<std::mutex> lk(status_mu_);
    return status_;
  }
  bool demo_mode() const noexcept { return demo_mode_; }

  // Bind this controller to one discovered camera, identified by its factory serial
  // and USB port so cameras that share a USB serial stay distinct.
  void bind_device(const wwc::device_info& info) {
    bound_ = true;
    bound_info_ = info;
  }

  const wwc::device_info& bound_device() const { return bound_ ? bound_info_ : fallback_info(); }

  static bool same_device(const wwc::device_info& a, const wwc::device_info& b) {
    if (!a.product_serial.empty() && !b.product_serial.empty()) {
      if (a.product_serial != b.product_serial) return false;
      if (!a.usb_port_id.empty() && !b.usb_port_id.empty()) return a.usb_port_id == b.usb_port_id;
      return true;
    }
    if (!a.usb_port_id.empty() && !b.usb_port_id.empty()) return a.usb_port_id == b.usb_port_id;
    return !a.stereo_node.empty() && a.stereo_node == b.stereo_node;
  }

  bool bound_device_present() const {
    if (demo_mode_) return true;
    if (!bound_) return !devices_.empty();
    for (const auto& d : devices_) {
      if (same_device(d, bound_info_)) return true;
    }
    return false;
  }

  bool ensure_open(std::size_t idx = 0) {
    if (demo_mode_) return true;
    if (device_open_) return true;
    const wwc::device_info* chosen = nullptr;
    if (bound_) {
      for (const auto& d : devices_) {
        if (same_device(d, bound_info_)) {
          chosen = &d;
          break;
        }
      }
      if (!chosen) return false;
    } else {
      if (idx >= devices_.size()) return false;
      chosen = &devices_[idx];
      bind_device(*chosen);
    }
    try {
      dev_ = ctx_.open(*chosen);
      device_open_ = true;
      bound_info_ = dev_.info();
      if (!profile_path_.empty()) {
        try {
          load_profile(profile_path_);
        } catch (const std::exception& e) {
          set_status(std::string("Profile error: ") + e.what());
        }
      }
#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
      if (dev_.has_calibration()) {
        const auto& cal = dev_.calibration();
        std::lock_guard<std::mutex> lk(depth_mu_);
        install_depth_processor_locked(cal);
      }
#endif
      return true;
    } catch (const std::exception& e) {
      set_status(std::string("Open error: ") + e.what());
      return false;
    }
  }

  bool load_profile(const std::string& path) {
    if (path.empty()) {
      set_status("Profile path is empty");
      return false;
    }
    profile_path_ = path;
    if (demo_mode_) {
      set_status("Demo profile loaded");
      return true;
    }
    if (!ensure_open()) return false;
    try {
      dev_.load_profile(path);
      has_override_calib_ = false;
#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
      {
        const auto& cal = dev_.calibration();
        std::lock_guard<std::mutex> lk(depth_mu_);
        install_depth_processor_locked(cal);
      }
#endif
      set_status("Loaded profile: " + path);
      return true;
    } catch (const std::exception& e) {
      set_status(std::string("Profile error: ") + e.what());
      return false;
    }
  }

  void set_stereo(bool enable, const wwc::stream_config& cfg) {
    if (enable == stereo_on_.load()) return;
    if (!enable) {
      stereo_on_ = false;
      stereo_watchdog_active_ = false;
      if (!demo_mode_ && stereo_s_) stereo_s_->stop();
      return;
    }
    if (!ensure_open()) return;
    active_stereo_cfg_ = cfg;
    if (demo_mode_) {
      stereo_on_ = true;
      ensure_demo_thread();
      return;
    }
    try {
      stereo_s_ = std::make_unique<wwc::stereo_sensor>(dev_.stereo());
      stereo_s_->configure(cfg);
      stereo_s_->start([this](const wwc::video_frame& f) { on_stereo_frame(f); });
      stereo_on_ = true;
      if (!demo_mode_ && cfg.eye_width > 640 && !stereo_watchdog_active_) {
        prev_stereo_cfg_ = cfg;
        prev_stereo_cfg_.eye_width = 640;
        prev_stereo_cfg_.eye_height = 400;
        stereo_watchdog_gen_ = stereo_gen_.load();
        stereo_watchdog_t0_ = steady_now_sec();
        stereo_watchdog_active_ = true;
      }
    } catch (const std::exception& e) {
      set_status(std::string("Stereo error: ") + e.what());
    }
  }

  void set_rgb(bool enable, const wwc::rgb_config& cfg) {
    if (enable == rgb_on_.load()) return;
    if (!enable) {
      rgb_on_ = false;
      rgb_watchdog_active_ = false;
      if (!demo_mode_ && rgb_s_) rgb_s_->stop();
      return;
    }
    if (!ensure_open()) return;
    active_rgb_cfg_ = cfg;
    rgb_rotate_180_.store(cfg.rotate_180);
    if (demo_mode_) {
      rgb_on_ = true;
      ensure_demo_thread();
      return;
    }
    try {
      rgb_s_ = std::make_unique<wwc::rgb_sensor>(dev_.rgb());
      rgb_s_->configure(cfg);
      rgb_s_->start([this](const wwc::video_frame& f) { on_rgb_frame(f); });
      rgb_on_ = true;
      if (!demo_mode_ && cfg.width > 960 && !rgb_watchdog_active_) {
        prev_rgb_cfg_ = cfg;
        prev_rgb_cfg_.width = 960;
        prev_rgb_cfg_.height = 540;
        rgb_watchdog_gen_ = rgb_gen_.load();
        rgb_watchdog_t0_ = steady_now_sec();
        rgb_watchdog_active_ = true;
      }
    } catch (const std::exception& e) {
      set_status(std::string("RGB error: ") + e.what());
    }
  }

  void set_imu(bool enable, const wwc::imu_config& cfg) {
    if (enable == imu_on_.load()) return;
    if (!enable) {
      imu_on_ = false;
      if (!demo_mode_ && imu_s_) imu_s_->stop();
      return;
    }
    if (!ensure_open()) return;
    if (demo_mode_) {
      imu_on_ = true;
      ensure_demo_thread();
      return;
    }
    try {
      imu_s_ = std::make_unique<wwc::imu_sensor>(dev_.imu());
      imu_s_->configure(cfg);
      imu_s_->start([this](const wwc::imu_sample& s) {
        const double now_s = steady_now_sec();
        if (recorder_.is_open()) {
          recorder_.write_imu(s.timestamp_ns, imu_rec_seq_++, s.accel_mps2, s.gyro_rads);
        }
        std::lock_guard<std::mutex> lk(imu_mu_);
        imu_hist_.push(s);
        imu_rate_.record(now_s);
      });
      imu_on_ = true;
    } catch (const std::exception& e) {
      set_status(std::string("IMU error: ") + e.what());
    }
  }

  void set_depth(bool enable) {
    depth_on_ = enable;
    if (enable && demo_mode_) ensure_demo_thread();
  }

  // Optional thread-safe UI wake hook (e.g. glfwPostEmptyEvent) for zero-latency frame wakeup.
  void set_wake_callback(std::function<void()> cb) {
    std::lock_guard<std::mutex> lk(wake_mu_);
    wake_cb_ = std::move(cb);
  }

  // Inform controller which heavy outputs are currently visible so we skip idle work.
  void set_compute_hints(bool need_cloud, bool need_rgb_align) noexcept {
    need_pointcloud_.store(need_cloud);
    need_rgb_align_.store(need_rgb_align);
  }

  // Safe stereo reconfiguration: stop capture FIRST, clear pending depth frame, rebuild depth,
  // restart capture, and arm a 2.5 s no-frame fallback watchdog in case firmware does not stream
  // the requested resolution.
  void reconfigure_stereo(const wwc::stream_config& cfg) {
    const bool was_running = stereo_on_.load();
    const wwc::stream_config prev = active_stereo_cfg_;
    const bool res_changed =
        (cfg.eye_width != prev.eye_width || cfg.eye_height != prev.eye_height);
    if (was_running) {
      set_stereo(false, cfg);
    }
#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
    {
      std::lock_guard<std::mutex> plk(pending_mu_);
      pending_has_frame_ = false;
    }
    rebuild_depth_for_resolution(cfg.eye_width, cfg.eye_height);
#endif
    active_stereo_cfg_ = cfg;
    if (was_running) {
      set_stereo(true, cfg);
      if (stereo_on_.load() && !demo_mode_ && res_changed) {
        prev_stereo_cfg_ = prev;
        stereo_watchdog_gen_ = stereo_gen_.load();
        stereo_watchdog_t0_ = steady_now_sec();
        stereo_watchdog_active_ = true;
      } else if (!stereo_on_.load() && res_changed) {
        const std::string err = status();
        active_stereo_cfg_ = prev;
#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
        rebuild_depth_for_resolution(prev.eye_width, prev.eye_height);
#endif
        set_stereo(true, prev);
        stereo_watchdog_active_ = false;
        set_status(err + " — reverted to " + std::to_string(prev.eye_width) + "x" +
                   std::to_string(prev.eye_height));
      }
    }
  }

#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
  void rebuild_depth_for_resolution(int eye_w, int eye_h) {
    if (demo_mode_ || !device_open_) return;
    try {
      wwc::calibration_view c = dev_.calibration();
      if (c.width > 0 && c.height > 0) scale_calibration_to(c, eye_w, eye_h);
      std::lock_guard<std::mutex> lk(depth_mu_);
      install_depth_processor_locked(c);
    } catch (...) {
    }
  }
#endif

  void reconfigure_rgb(const wwc::rgb_config& cfg) {
    const bool was_running = rgb_on_.load();
    const wwc::rgb_config prev = active_rgb_cfg_;
    const bool res_changed = (cfg.width != prev.width || cfg.height != prev.height);
    active_rgb_cfg_ = cfg;
    rgb_rotate_180_.store(cfg.rotate_180);
    if (!was_running) return;
    set_rgb(false, cfg);
    set_rgb(true, cfg);
    if (rgb_on_.load() && !demo_mode_ && res_changed) {
      prev_rgb_cfg_ = prev;
      rgb_watchdog_gen_ = rgb_gen_.load();
      rgb_watchdog_t0_ = steady_now_sec();
      rgb_watchdog_active_ = true;
    } else if (!rgb_on_.load() && res_changed) {
      const std::string err = status();
      active_rgb_cfg_ = prev;
      set_rgb(true, prev);
      rgb_watchdog_active_ = false;
      set_status(err + " — reverted to " + std::to_string(prev.width) + "x" +
                 std::to_string(prev.height));
    }
  }

  // Checks if a newly requested resolution stalled (0 frames in 2.5 s) and auto-reverts so the
  // live display never stays frozen. Returns true if a revert occurred.
  bool poll_resolution_watchdog() {
    bool reverted = false;
    const double now_s = steady_now_sec();
    if (stereo_watchdog_active_) {
      if (stereo_gen_.load() != stereo_watchdog_gen_) {
        stereo_watchdog_active_ = false;
      } else if (now_s - stereo_watchdog_t0_ >= 2.5) {
        stereo_watchdog_active_ = false;
        const int req_w = active_stereo_cfg_.eye_width;
        const int req_h = active_stereo_cfg_.eye_height;
        const auto fallback = prev_stereo_cfg_;
        reconfigure_stereo(fallback);
        stereo_watchdog_active_ = false;
        set_status("Stereo " + std::to_string(req_w) + "x" + std::to_string(req_h) +
                   " produced no frames on this firmware — reverted to " +
                   std::to_string(fallback.eye_width) + "x" + std::to_string(fallback.eye_height));
        reverted = true;
      }
    }
    if (rgb_watchdog_active_) {
      if (rgb_gen_.load() != rgb_watchdog_gen_) {
        rgb_watchdog_active_ = false;
      } else if (now_s - rgb_watchdog_t0_ >= 2.5) {
        rgb_watchdog_active_ = false;
        const int req_w = active_rgb_cfg_.width;
        const int req_h = active_rgb_cfg_.height;
        const auto fallback = prev_rgb_cfg_;
        reconfigure_rgb(fallback);
        rgb_watchdog_active_ = false;
        set_status("RGB " + std::to_string(req_w) + "x" + std::to_string(req_h) +
                   " produced no frames on this firmware — reverted to " +
                   std::to_string(fallback.width) + "x" + std::to_string(fallback.height));
        reverted = true;
      }
    }
    return reverted;
  }

  const wwc::stream_config& active_stereo_cfg() const noexcept { return active_stereo_cfg_; }
  const wwc::rgb_config& active_rgb_cfg() const noexcept { return active_rgb_cfg_; }

  void set_stereo_exposure_gain(bool auto_exp, int exposure, int gain) {
    if (demo_mode_) {
      set_status("Demo stereo exposure/gain updated");
      return;
    }
    if (!stereo_s_ || !stereo_on_.load()) {
      set_status("Start Stereo stream before adjusting exposure/gain");
      return;
    }
    try {
      stereo_s_->set_auto_exposure(auto_exp);
      if (!auto_exp) {
        stereo_s_->set_exposure(exposure);
        stereo_s_->set_gain(gain);
      }
      set_status("Stereo exposure/gain applied");
    } catch (const std::exception& e) {
      set_status(std::string("Stereo exposure/gain error: ") + e.what());
    }
  }

  void set_rgb_exposure_gain(bool auto_exp, int exposure, int gain) {
    if (demo_mode_) {
      set_status("Demo RGB exposure/gain updated");
      return;
    }
    if (!rgb_s_ || !rgb_on_.load()) {
      set_status("Start RGB stream before adjusting exposure/gain");
      return;
    }
    try {
      rgb_s_->set_auto_exposure(auto_exp);
      if (!auto_exp) {
        rgb_s_->set_exposure(exposure);
        rgb_s_->set_gain(gain);
      }
      set_status("RGB exposure/gain applied");
    } catch (const std::exception& e) {
      set_status(std::string("RGB exposure/gain error: ") + e.what());
    }
  }

#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
  void update_depth_config(const wwc::depth_config& cfg,
                           const wwc::pointcloud_config& pcfg) {
    std::lock_guard<std::mutex> lk(depth_cfg_mu_);
    depth_cfg_pending_ = cfg;
    pc_cfg_pending_ = pcfg;
    depth_cfg_dirty_.store(true);
  }

  // On-demand point cloud computation (for PLY snapshot when on 2D tab).
  bool compute_cloud_now(std::vector<point3f>& out) {
    std::vector<float> dm;
    int w = 0, h = 0;
    {
      std::lock_guard<std::mutex> lk(depth_out_mu_);
      if (depth_m_.empty()) return false;
      if (!cloud_.empty()) {
        out = cloud_;
        return true;
      }
      dm = depth_m_;
      w = depth_w_;
      h = depth_h_;
    }
    std::lock_guard<std::mutex> dlk(depth_mu_);
    if (!depth_proc_ || depth_proc_->eye_width() != w || depth_proc_->eye_height() != h) {
      return false;
    }
    auto pc = depth_proc_->compute_pointcloud(dm.data(), w, h, pc_cfg_);
    out.resize(pc.points.size());
    for (std::size_t i = 0; i < pc.points.size(); ++i) {
      out[i] = point3f{pc.points[i].x, pc.points[i].y, pc.points[i].z};
    }
    return !out.empty();
  }
#endif

  void stop_all() {
    stop_recording();
    close_playback();
    demo_stop_ = true;
    if (demo_thread_.joinable()) demo_thread_.join();
    stereo_on_ = false;
    rgb_on_ = false;
    imu_on_ = false;
    depth_on_ = false;
    stereo_watchdog_active_ = false;
    rgb_watchdog_active_ = false;
    if (stereo_s_) stereo_s_->stop();
    if (rgb_s_) rgb_s_->stop();
    if (imu_s_) imu_s_->stop();
  }

  // ---- Session Recording (.wwc) ----
  bool start_recording(const std::string& path) {
    if (playback_open_) close_playback();
    imu_rec_seq_ = 0;
    if (recorder_.open(path)) {
      set_status("Recording to " + path);
      return true;
    }
    set_status("Failed to open recording: " + path);
    return false;
  }

  void stop_recording() {
    if (recorder_.is_open()) {
      const auto cnt = recorder_.record_count();
      const std::string p = recorder_.path();
      recorder_.close();
      set_status("Recorded " + std::to_string(cnt) + " record(s) to " + p);
    }
  }

  bool is_recording() const noexcept { return recorder_.is_open(); }
  std::uint64_t recorded_records() const noexcept { return recorder_.record_count(); }
  std::uint64_t recorded_bytes() const noexcept { return recorder_.bytes_written(); }
  // ---- Session Playback (.wwc) ----
  bool open_playback(const std::string& path) {
    stop_recording();
    if (stereo_on_.load() || rgb_on_.load() || imu_on_.load()) {
      if (!demo_mode_) {
        if (stereo_s_) stereo_s_->stop();
        if (rgb_s_) rgb_s_->stop();
        if (imu_s_) imu_s_->stop();
      }
      stereo_on_ = false;
      rgb_on_ = false;
      imu_on_ = false;
    }
    if (!player_.open(path)) {
      set_status("Failed to open playback file: " + path);
      return false;
    }
    playback_open_ = true;
    playback_playing_ = true;
    playback_idx_ = 0;
    playback_anchor_wall_ = steady_now_sec();
    playback_anchor_ts_ns_ = player_.start_timestamp_ns();
    dispatch_playback_record(0);
    set_status("Playback loaded: " + path + " (" + std::to_string(player_.record_count()) +
               " records)");
    return true;
  }

  void close_playback() {
    if (!playback_open_) return;
    player_.close();
    playback_open_ = false;
    playback_playing_ = false;
    playback_idx_ = 0;
    set_status("Playback closed");
  }

  bool is_playback_open() const noexcept { return playback_open_; }
  bool is_playback_playing() const noexcept { return playback_playing_; }
  void set_playback_playing(bool play) noexcept {
    playback_playing_ = play;
    if (play && playback_open_) {
      playback_anchor_wall_ = steady_now_sec();
      playback_anchor_ts_ns_ = player_.record_timestamp_ns(playback_idx_);
    }
  }
  bool playback_loop() const noexcept { return playback_loop_; }
  void set_playback_loop(bool loop) noexcept { playback_loop_ = loop; }
  std::size_t playback_record_count() const noexcept { return player_.record_count(); }
  std::size_t playback_index() const noexcept { return playback_idx_; }
  double playback_duration_sec() const noexcept { return player_.duration_sec(); }
  double playback_elapsed_sec() const noexcept {
    if (!playback_open_) return 0.0;
    const auto t0 = player_.start_timestamp_ns();
    const auto tc = player_.record_timestamp_ns(playback_idx_);
    return (tc > t0) ? static_cast<double>(tc - t0) * 1e-9 : 0.0;
  }

  void playback_seek(std::size_t idx) {
    if (!playback_open_ || player_.record_count() == 0) return;
    if (idx >= player_.record_count()) idx = player_.record_count() - 1;
    playback_idx_ = idx;
    playback_anchor_wall_ = steady_now_sec();
    playback_anchor_ts_ns_ = player_.record_timestamp_ns(playback_idx_);
    dispatch_playback_record(playback_idx_);
  }

  void playback_step(int delta) {
    if (!playback_open_ || player_.record_count() == 0) return;
    playback_playing_ = false;
    const auto n = static_cast<long long>(player_.record_count());
    long long target = static_cast<long long>(playback_idx_) + delta;
    if (target < 0) target = playback_loop_ ? (n - 1) : 0;
    if (target >= n) target = playback_loop_ ? 0 : (n - 1);
    playback_seek(static_cast<std::size_t>(target));
  }

  void playback_tick() {
    if (!playback_open_ || !playback_playing_) return;
    const std::size_t n = player_.record_count();
    if (n == 0) return;
    const double now_s = steady_now_sec();
    const double elapsed_wall = now_s - playback_anchor_wall_;
    const std::uint64_t target_ts =
        playback_anchor_ts_ns_ + static_cast<std::uint64_t>(std::max(0.0, elapsed_wall) * 1e9);

    int dispatched = 0;
    while (playback_idx_ + 1 < n && dispatched < 32) {
      const std::uint64_t next_ts = player_.record_timestamp_ns(playback_idx_ + 1);
      if (next_ts > target_ts && next_ts >= playback_anchor_ts_ns_) break;
      ++playback_idx_;
      dispatch_playback_record(playback_idx_);
      ++dispatched;
    }
    if (playback_idx_ + 1 >= n) {
      if (playback_loop_) {
        playback_seek(0);
      } else {
        playback_playing_ = false;
      }
    }
  }

  // ---- Background USB Hot-Plug Polling ----
  void poll_hotplug() {
    if (demo_mode_ || playback_open_) return;
    const double now_s = steady_now_sec();
    if (now_s - last_hotplug_poll_s_ < 2.0) return;
    last_hotplug_poll_s_ = now_s;
    try {
      auto fresh = ctx_.query_devices();
      bool changed = (fresh.size() != devices_.size());
      if (!changed) {
        for (std::size_t i = 0; i < fresh.size(); ++i) {
          if (fresh[i].serial != devices_[i].serial ||
              fresh[i].stereo_node != devices_[i].stereo_node) {
            changed = true;
            break;
          }
        }
      }
      if (changed) {
        devices_ = std::move(fresh);
        if (bound_ && !bound_device_present()) {
          stop_all();
          device_open_ = false;
          stereo_s_.reset();
          rgb_s_.reset();
          imu_s_.reset();
          set_status("Hot-plug: WindWiz camera disconnected");
        } else if (devices_.empty()) {
          device_open_ = false;
          set_status("Hot-plug: WindWiz camera disconnected");
        } else {
          set_status("Hot-plug: detected " + std::to_string(devices_.size()) + " WindWiz device(s)");
        }
      }
    } catch (...) {
    }
  }

  // ---- Calibration Inspector Accessor ----
  bool has_calibration() const noexcept {
    if (demo_mode_ || !device_open_) return false;
    try {
      const auto& c = dev_.calibration();
      return c.eyes.size() >= 2 && c.width > 0 && c.height > 0;
    } catch (...) {
      return false;
    }
  }

  wwc::calibration_view calibration() const {
    if (has_override_calib_) return override_calib_;
    if (!device_open_) return {};
    try {
      return dev_.calibration();
    } catch (...) {
      return {};
    }
  }

  bool apply_calibration_live(const wwc::calibration_view& cal) {
    if (cal.eyes.size() < 2 || cal.width <= 0 || cal.height <= 0) return false;
    override_calib_ = cal;
    has_override_calib_ = true;
#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
    try {
      wwc::calibration_view c = cal;
      const int eye_w = active_stereo_cfg_.eye_width > 0 ? active_stereo_cfg_.eye_width : c.width;
      const int eye_h = active_stereo_cfg_.eye_height > 0 ? active_stereo_cfg_.eye_height : c.height;
      scale_calibration_to(c, eye_w, eye_h);
      std::lock_guard<std::mutex> lk(depth_mu_);
      install_depth_processor_locked(c);
      set_status("Applied live calibration");
      return true;
    } catch (const std::exception& e) {
      set_status(std::string("Calibration apply error: ") + e.what());
      return false;
    }
#else
    return true;
#endif
  }

  bool stereo_running() const noexcept { return stereo_on_.load(); }
  bool rgb_running() const noexcept { return rgb_on_.load(); }
  bool imu_running() const noexcept { return imu_on_.load(); }
  bool depth_running() const noexcept { return depth_on_.load(); }
  double depth_latency_ms() const noexcept { return depth_ms_.load(); }

  double depth_focal_px() const noexcept {
    if (demo_mode_) return 256.0;
    return depth_focal_px_.load();
  }

  double depth_cx() const noexcept { return depth_cx_.load(); }
  double depth_cy() const noexcept { return depth_cy_.load(); }

  double depth_baseline_m() const noexcept {
    if (demo_mode_) return 0.08;
    return depth_baseline_m_.load();
  }

  bool has_rgb_calibration() const noexcept {
    return has_rgb_calib_.load();
  }

  void set_rgb_align_params(const rgb_align_params& p) {
    std::lock_guard<std::mutex> lk(align_mu_);
    align_params_ = p;
  }

  // Generation-gated thread-safe snapshots for UI thread (zero copy when no new frame arrived!)
  bool copy_stereo_if_new(std::uint64_t& last_gen, std::vector<std::uint8_t>& out,
                          int& w, int& h) {
    const std::uint64_t g = stereo_gen_.load();
    if (g == 0 || g == last_gen) return false;
    std::lock_guard<std::mutex> lk(stereo_mu_);
    if (stereo_buf_.empty()) return false;
    out = stereo_buf_;
    w = stereo_w_;
    h = stereo_h_;
    last_gen = stereo_gen_.load();
    return true;
  }

  bool copy_rgb_if_new(std::uint64_t& last_gen, std::vector<std::uint8_t>& out,
                       int& w, int& h) {
    const std::uint64_t g = rgb_gen_.load();
    if (g == 0 || g == last_gen) return false;
    std::lock_guard<std::mutex> lk(rgb_mu_);
    if (rgb_buf_.empty()) return false;
    out = rgb_buf_;
    w = rgb_w_;
    h = rgb_h_;
    last_gen = rgb_gen_.load();
    return true;
  }

  bool copy_depth_and_cloud_if_new(std::uint64_t& last_gen, std::vector<float>& depth_m,
                                   int& w, int& h, std::vector<point3f>& cloud) {
    const std::uint64_t g = depth_gen_.load();
    if (g == 0 || g == last_gen) return false;
    std::lock_guard<std::mutex> lk(depth_out_mu_);
    if (depth_m_.empty()) return false;
    depth_m = depth_m_;
    w = depth_w_;
    h = depth_h_;
    if (!cloud_.empty()) cloud = cloud_;
    last_gen = depth_gen_.load();
    return true;
  }

  bool copy_aligned_rgb_if_new(std::uint64_t& last_gen, std::vector<std::uint8_t>& out,
                               int& w, int& h) {
    const std::uint64_t g = aligned_gen_.load();
    if (g == 0 || g == last_gen) return false;
    std::lock_guard<std::mutex> lk(depth_out_mu_);
    if (aligned_rgb_buf_.empty()) return false;
    out = aligned_rgb_buf_;
    w = aligned_rgb_w_;
    h = aligned_rgb_h_;
    last_gen = aligned_gen_.load();
    return true;
  }

  bool copy_rectified_if_new(std::uint64_t& last_gen, std::vector<std::uint8_t>& out,
                             int& w, int& h) {
    const std::uint64_t g = rect_gen_.load();
    if (g == 0 || g == last_gen) return false;
    std::lock_guard<std::mutex> lk(depth_out_mu_);
    if (rect_buf_.empty()) return false;
    out = rect_buf_;
    w = rect_w_;
    h = rect_h_;
    last_gen = rect_gen_.load();
    return true;
  }

  imu_history copy_imu() {
    std::lock_guard<std::mutex> lk(imu_mu_);
    return imu_hist_;
  }

  stream_metrics stereo_metrics() {
    const double now_s = steady_now_sec();
    std::lock_guard<std::mutex> lk(stereo_mu_);
    return stream_metrics{stereo_rate_.hz(now_s), stereo_seq_, stereo_ts_ns_};
  }

  stream_metrics rgb_metrics() {
    const double now_s = steady_now_sec();
    std::lock_guard<std::mutex> lk(rgb_mu_);
    return stream_metrics{rgb_rate_.hz(now_s), rgb_seq_, rgb_ts_ns_};
  }

  stream_metrics depth_metrics() {
    const double now_s = steady_now_sec();
    std::lock_guard<std::mutex> lk(depth_out_mu_);
    return stream_metrics{depth_rate_.hz(now_s), depth_seq_, depth_ts_ns_};
  }

  double imu_rate_hz() {
    const double now_s = steady_now_sec();
    std::lock_guard<std::mutex> lk(imu_mu_);
    return imu_rate_.hz(now_s);
  }

 private:
  void set_status(const std::string& s) {
    std::lock_guard<std::mutex> lk(status_mu_);
    status_ = s;
  }

  static double steady_now_sec() noexcept {
    using clock = std::chrono::steady_clock;
    return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
  }

  // Fast, non-blocking stereo callback (<1 ms): never runs SGBM/WLS on the V4L2 capture thread.
  void on_stereo_frame(const wwc::video_frame& f) {
    if (recorder_.is_open() && !playback_open_) {
      recorder_.write_stereo(f.timestamp_ns, f.sequence, f.width, f.height, f.data, f.bytes);
    }
    const double now_s = steady_now_sec();
    {
      std::lock_guard<std::mutex> lk(stereo_mu_);
      stereo_w_ = f.width;
      stereo_h_ = f.height;
      stereo_seq_ = f.sequence;
      stereo_ts_ns_ = f.timestamp_ns;
      stereo_rate_.record(now_s);
      stereo_buf_.assign(f.data, f.data + f.bytes);
      ++stereo_gen_;
    }
    notify_ui();
#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
    if (depth_on_.load()) {
      std::lock_guard<std::mutex> plk(pending_mu_);
      pending_w_ = f.width;
      pending_h_ = f.height;
      pending_seq_ = f.sequence;
      pending_ts_ns_ = f.timestamp_ns;
      pending_buf_.assign(f.data, f.data + f.bytes);
      pending_has_frame_ = true;
      depth_cv_.notify_one();
    }
#endif
  }

  void on_rgb_frame(const wwc::video_frame& f) {
    if (recorder_.is_open() && !playback_open_) {
      recorder_.write_rgb(f.timestamp_ns, f.sequence, f.width, f.height, f.data, f.bytes);
    }
    const double now_s = steady_now_sec();
    std::lock_guard<std::mutex> lk(rgb_mu_);
    rgb_w_ = f.width;
    rgb_h_ = f.height;
    rgb_seq_ = f.sequence;
    rgb_ts_ns_ = f.timestamp_ns;
    rgb_rate_.record(now_s);
    rgb_buf_.assign(f.data, f.data + f.bytes);
    ++rgb_gen_;
    notify_ui();
  }

#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
  void start_depth_worker() {
    depth_worker_stop_ = false;
    depth_worker_ = std::thread([this]() { depth_worker_loop(); });
  }

  void stop_depth_worker() {
    {
      std::lock_guard<std::mutex> plk(pending_mu_);
      depth_worker_stop_ = true;
    }
    depth_cv_.notify_all();
    if (depth_worker_.joinable()) depth_worker_.join();
  }

  void depth_worker_loop() {
    std::vector<std::uint8_t> work_buf;
    int work_w = 0, work_h = 0;
    std::uint64_t work_seq = 0, work_ts = 0;

    while (true) {
      {
        std::unique_lock<std::mutex> lk(pending_mu_);
        depth_cv_.wait(lk, [this]() { return depth_worker_stop_ || pending_has_frame_; });
        if (depth_worker_stop_) break;
        work_buf.swap(pending_buf_);
        work_w = pending_w_;
        work_h = pending_h_;
        work_seq = pending_seq_;
        work_ts = pending_ts_ns_;
        pending_has_frame_ = false;
      }

      if (!depth_on_.load() || work_buf.empty()) continue;

      std::lock_guard<std::mutex> dlk(depth_mu_);
      if (depth_cfg_dirty_.exchange(false)) {
        std::lock_guard<std::mutex> clk(depth_cfg_mu_);
        depth_cfg_ = depth_cfg_pending_;
        pc_cfg_ = pc_cfg_pending_;
        if (depth_proc_) {
          try {
            depth_proc_->set_config(depth_cfg_);
          } catch (const std::exception& e) {
            set_status(std::string("Depth config error: ") + e.what());
          }
        }
      }
      if (!depth_proc_) continue;

      const auto t0 = std::chrono::steady_clock::now();
      try {
        auto df = depth_proc_->process(work_buf.data(), work_w, work_h, work_seq, work_ts);

        std::vector<point3f> cloud_local;
        if (need_pointcloud_.load()) {
          auto pc = depth_proc_->compute_pointcloud(df, pc_cfg_);
          cloud_local.resize(pc.points.size());
          for (std::size_t i = 0; i < pc.points.size(); ++i) {
            cloud_local[i] = point3f{pc.points[i].x, pc.points[i].y, pc.points[i].z};
          }
        }

        std::vector<std::uint8_t> aligned_rgb_local;
        int aligned_w_local = 0, aligned_h_local = 0;
        if (need_rgb_align_.load()) {
          std::vector<std::uint8_t> rgb_snap;
          int rw_snap = 0, rh_snap = 0;
          {
            std::lock_guard<std::mutex> rlk(rgb_mu_);
            if (!rgb_buf_.empty() && rgb_w_ > 0 && rgb_h_ > 0) {
              rgb_snap = rgb_buf_;
              rw_snap = rgb_w_;
              rh_snap = rgb_h_;
            }
          }
          if (!rgb_snap.empty()) {
            rgb_align_params ap;
            {
              std::lock_guard<std::mutex> alk(align_mu_);
              ap = align_params_;
            }
            wwc::camera_intrinsics target;
            target.width = rw_snap;
            target.height = rh_snap;
            wwc::rigid_transform T_rgb_rect0;
            if (has_rgb_calib_.load() && !ap.manual_override && rgb_calib_.width > 0 &&
                rgb_calib_.height > 0 && rgb_calib_.K.size() == 9) {
              const double sx = static_cast<double>(rw_snap) / static_cast<double>(rgb_calib_.width);
              const double sy = static_cast<double>(rh_snap) / static_cast<double>(rgb_calib_.height);
              target.K = {rgb_calib_.K[0] * sx, 0.0, rgb_calib_.K[2] * sx,
                          0.0, rgb_calib_.K[4] * sy, rgb_calib_.K[5] * sy,
                          0.0, 0.0, 1.0};
              target.D = rgb_calib_.D;
              T_rgb_rect0 = T_rgb_rect0_;
            } else {
              const double rf = std::max(0.1, static_cast<double>(ap.fx_scale)) * rw_snap;
              target.K = {rf, 0.0, 0.5 * rw_snap,
                          0.0, rf, 0.5 * rh_snap,
                          0.0, 0.0, 1.0};
              T_rgb_rect0.R = {1, 0, 0, 0, 1, 0, 0, 0, 1};
              T_rgb_rect0.t = {ap.tx_m, ap.ty_m, ap.tz_m};
            }
            if (rgb_rotate_180_.load()) {
              for (int k = 0; k < 6; ++k) T_rgb_rect0.R[k] = -T_rgb_rect0.R[k];
              T_rgb_rect0.t[0] = -T_rgb_rect0.t[0];
              T_rgb_rect0.t[1] = -T_rgb_rect0.t[1];
              target.K[2] = static_cast<double>(rw_snap - 1) - target.K[2];
              target.K[5] = static_cast<double>(rh_snap - 1) - target.K[5];
              if (target.D.size() >= 4) {
                target.D[2] = -target.D[2];  // -p1
                target.D[3] = -target.D[3];  // -p2
              }
            }
            auto aligned = depth_proc_->align_image_to_depth(
                df, rgb_snap.data(), 3, target, T_rgb_rect0);
            aligned_rgb_local = std::move(aligned.data);
            aligned_w_local = aligned.width;
            aligned_h_local = aligned.height;
          }
        }

        const auto t1 = std::chrono::steady_clock::now();
        depth_ms_ = std::chrono::duration<double, std::milli>(t1 - t0).count();
        const double dnow = steady_now_sec();
        std::lock_guard<std::mutex> olk(depth_out_mu_);
        depth_w_ = df.width;
        depth_h_ = df.height;
        depth_seq_ = df.sequence;
        depth_ts_ns_ = df.timestamp_ns;
        depth_rate_.record(dnow);
        depth_m_ = std::move(df.depth_m);
        rect_w_ = df.width;
        rect_h_ = df.height * 2;
        rect_buf_ = std::move(df.rectified_stacked);
        ++rect_gen_;
        if (!cloud_local.empty()) {
          cloud_ = std::move(cloud_local);
        }
        if (!aligned_rgb_local.empty()) {
          aligned_rgb_buf_ = std::move(aligned_rgb_local);
          aligned_rgb_w_ = aligned_w_local;
          aligned_rgb_h_ = aligned_h_local;
          ++aligned_gen_;
        }
        ++depth_gen_;
        notify_ui();
      } catch (const std::exception& e) {
        set_status(std::string("Depth skipped: ") + e.what());
      }
    }
  }
#endif

  void ensure_demo_thread() {
    if (demo_thread_.joinable()) return;
    demo_stop_ = false;
    demo_thread_ = std::thread([this]() {
      const auto t_start = std::chrono::steady_clock::now();
      std::vector<std::uint8_t> sbuf, rbuf;
      std::vector<float> dbuf;
      std::vector<point3f> cbuf;
      std::uint64_t demo_seq = 0;
      while (!demo_stop_.load()) {
        ++demo_seq;
        const double t =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
        const double now_s = steady_now_sec();
        const auto ts_ns = static_cast<std::uint64_t>(t * 1e9);
        if (stereo_on_.load()) {
          generate_demo_stereo(320, 200, t, sbuf);
          if (recorder_.is_open()) {
            recorder_.write_stereo(ts_ns, demo_seq, 320, 400, sbuf.data(), sbuf.size());
          }
          std::lock_guard<std::mutex> lk(stereo_mu_);
          stereo_w_ = 320;
          stereo_h_ = 400;
          stereo_seq_ = demo_seq;
          stereo_ts_ns_ = ts_ns;
          stereo_rate_.record(now_s);
          stereo_buf_ = sbuf;
          ++stereo_gen_;
        }
        if (rgb_on_.load()) {
          generate_demo_rgb(320, 180, t, rbuf);
          if (recorder_.is_open()) {
            recorder_.write_rgb(ts_ns, demo_seq, 320, 180, rbuf.data(), rbuf.size());
          }
          std::lock_guard<std::mutex> lk(rgb_mu_);
          rgb_w_ = 320;
          rgb_h_ = 180;
          rgb_seq_ = demo_seq;
          rgb_ts_ns_ = ts_ns;
          rgb_rate_.record(now_s);
          rgb_buf_ = rbuf;
          ++rgb_gen_;
        }
        if (depth_on_.load()) {
          generate_demo_depth_and_cloud(320, 200, t, dbuf, cbuf);
          std::vector<std::uint8_t> demo_aligned_rgb;
          if (rgb_on_.load() && need_rgb_align_.load()) {
            generate_demo_rgb(320, 200, t, demo_aligned_rgb);
          }
          depth_ms_ = 4.2;
          std::lock_guard<std::mutex> lk(depth_out_mu_);
          depth_w_ = 320;
          depth_h_ = 200;
          depth_seq_ = demo_seq;
          depth_ts_ns_ = ts_ns;
          depth_rate_.record(now_s);
          depth_m_ = dbuf;
          cloud_ = cbuf;
          if (!demo_aligned_rgb.empty()) {
            aligned_rgb_buf_ = std::move(demo_aligned_rgb);
            aligned_rgb_w_ = 320;
            aligned_rgb_h_ = 200;
            ++aligned_gen_;
          }
          ++depth_gen_;
        }
        if (imu_on_.load()) {
          wwc::imu_sample s;
          s.timestamp_ns = ts_ns;
          s.accel_mps2 = {0.2 * std::sin(t * 2.0), 9.81, 0.2 * std::cos(t * 2.0)};
          s.gyro_rads = {0.05 * std::sin(t * 3.0), 0.0, 0.05 * std::cos(t * 3.0)};
          if (recorder_.is_open()) {
            recorder_.write_imu(ts_ns, demo_seq, s.accel_mps2, s.gyro_rads);
          }
          std::lock_guard<std::mutex> lk(imu_mu_);
          imu_hist_.push(s);
          imu_rate_.record(now_s);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(33));
      }
    });
  }

  void dispatch_playback_record(std::size_t idx) {
    session_record rec;
    if (!player_.read_record(idx, rec)) return;
    if (rec.type == session_record_type::stereo) {
      wwc::video_frame vf;
      vf.width = static_cast<int>(rec.width);
      vf.height = static_cast<int>(rec.height);
      vf.stride = static_cast<int>(rec.width);
      vf.sequence = rec.sequence;
      vf.timestamp_ns = rec.timestamp_ns;
      vf.data = rec.payload.data();
      vf.bytes = rec.payload.size();
      on_stereo_frame(vf);
    } else if (rec.type == session_record_type::rgb) {
      wwc::video_frame vf;
      vf.width = static_cast<int>(rec.width);
      vf.height = static_cast<int>(rec.height);
      vf.stride = static_cast<int>(rec.width) * 3;
      vf.sequence = rec.sequence;
      vf.timestamp_ns = rec.timestamp_ns;
      vf.data = rec.payload.data();
      vf.bytes = rec.payload.size();
      on_rgb_frame(vf);
    } else if (rec.type == session_record_type::imu) {
      wwc::imu_sample s;
      s.timestamp_ns = rec.timestamp_ns;
      for (int i = 0; i < 3; ++i) {
        s.accel_mps2[static_cast<std::size_t>(i)] = rec.imu.accel_mps2[i];
        s.gyro_rads[static_cast<std::size_t>(i)] = rec.imu.gyro_rads[i];
      }
      const double now_s = steady_now_sec();
      std::lock_guard<std::mutex> lk(imu_mu_);
      imu_hist_.push(s);
      imu_rate_.record(now_s);
    }
  }

  const wwc::device_info& fallback_info() const {
    static const wwc::device_info empty;
    return devices_.empty() ? empty : devices_.front();
  }

  bool demo_mode_ = false;
  std::string profile_path_;
  wwc::context ctx_;
  std::vector<wwc::device_info> devices_;
  bool bound_ = false;
  wwc::device_info bound_info_;
  wwc::device dev_;
  bool device_open_ = false;
  mutable std::mutex status_mu_;
  std::string status_;

  std::unique_ptr<wwc::stereo_sensor> stereo_s_;
  std::unique_ptr<wwc::rgb_sensor> rgb_s_;
  std::unique_ptr<wwc::imu_sensor> imu_s_;

  wwc::stream_config active_stereo_cfg_{};
  wwc::stream_config prev_stereo_cfg_{};
  bool stereo_watchdog_active_ = false;
  std::uint64_t stereo_watchdog_gen_ = 0;
  double stereo_watchdog_t0_ = 0.0;

  wwc::rgb_config active_rgb_cfg_{};
  wwc::rgb_config prev_rgb_cfg_{};
  bool rgb_watchdog_active_ = false;
  std::uint64_t rgb_watchdog_gen_ = 0;
  double rgb_watchdog_t0_ = 0.0;

  std::atomic<bool> stereo_on_{false};
  std::atomic<bool> rgb_on_{false};
  std::atomic<bool> imu_on_{false};
  std::atomic<bool> depth_on_{false};
  std::atomic<double> depth_ms_{0.0};
  std::atomic<double> depth_focal_px_{0.0};
  std::atomic<double> depth_cx_{0.0};
  std::atomic<double> depth_cy_{0.0};
  std::atomic<double> depth_baseline_m_{0.08};
  std::atomic<bool> need_pointcloud_{false};
  std::atomic<bool> need_rgb_align_{false};

  std::mutex stereo_mu_;
  std::vector<std::uint8_t> stereo_buf_;
  int stereo_w_ = 0, stereo_h_ = 0;
  std::uint64_t stereo_seq_ = 0, stereo_ts_ns_ = 0;
  std::atomic<std::uint64_t> stereo_gen_{0};
  rate_tracker stereo_rate_{1.0};

  std::mutex rgb_mu_;
  std::vector<std::uint8_t> rgb_buf_;
  int rgb_w_ = 0, rgb_h_ = 0;
  std::uint64_t rgb_seq_ = 0, rgb_ts_ns_ = 0;
  std::atomic<std::uint64_t> rgb_gen_{0};
  rate_tracker rgb_rate_{1.0};

  std::mutex depth_out_mu_;
  std::vector<float> depth_m_;
  int depth_w_ = 0, depth_h_ = 0;
  std::uint64_t depth_seq_ = 0, depth_ts_ns_ = 0;
  std::atomic<std::uint64_t> depth_gen_{0};
  rate_tracker depth_rate_{1.0};
  std::vector<std::uint8_t> rect_buf_;
  int rect_w_ = 0, rect_h_ = 0;
  std::atomic<std::uint64_t> rect_gen_{0};
  std::vector<std::uint8_t> aligned_rgb_buf_;
  int aligned_rgb_w_ = 0, aligned_rgb_h_ = 0;
  std::atomic<std::uint64_t> aligned_gen_{0};
  std::vector<point3f> cloud_;

  std::mutex align_mu_;
  rgb_align_params align_params_;

  std::mutex imu_mu_;
  imu_history imu_hist_;
  rate_tracker imu_rate_{1.0};

#ifdef WINDWIZ_CAM_VIEWER_WITH_DEPTH
  static void scale_calibration_to(wwc::calibration_view& c, int eye_w, int eye_h) {
    if (c.width == eye_w && c.height == eye_h) return;
    const double sx = static_cast<double>(eye_w) / static_cast<double>(c.width);
    const double sy = static_cast<double>(eye_h) / static_cast<double>(c.height);
    c.width = eye_w;
    c.height = eye_h;
    for (int e = 0; e < 2; ++e) {
      c.eyes[e].K[0] *= sx; c.eyes[e].K[2] *= sx;
      c.eyes[e].K[4] *= sy; c.eyes[e].K[5] *= sy;
      c.eyes[e].P[0] *= sx; c.eyes[e].P[2] *= sx; c.eyes[e].P[3] *= sx;
      c.eyes[e].P[5] *= sy; c.eyes[e].P[6] *= sy;
    }
  }

  void install_depth_processor_locked(const wwc::calibration_view& c) {
    depth_proc_ = std::make_unique<wwc::depth_processor>(c, depth_cfg_);
    depth_focal_px_.store(depth_proc_->focal_length_px());
    depth_baseline_m_.store(depth_proc_->baseline_m());
    if (!c.eyes.empty() && c.eyes[0].P.size() == 12) {
      depth_cx_.store(c.eyes[0].P[2]);
      depth_cy_.store(c.eyes[0].P[6]);
    }
    update_rgb_calibration_locked(c);
  }

  void update_rgb_calibration_locked(const wwc::calibration_view& cal) {
    if (!cal.has_rgb || cal.eyes.empty() || cal.eyes[0].R.size() != 9 ||
        cal.rgb.T_rgb_cam0.size() != 16 || cal.rgb.K.size() != 9) {
      has_rgb_calib_.store(false);
      return;
    }
    rgb_calib_ = cal.rgb;
    // T_rgb_rect0 = T_rgb_cam0 * [R0^T, 0; 0, 1] because depth_frame is in rectified cam0 frame.
    const auto& T = cal.rgb.T_rgb_cam0;
    const auto& R0 = cal.eyes[0].R;
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        double sum = 0.0;
        for (int k = 0; k < 3; ++k) {
          sum += T[static_cast<std::size_t>(i) * 4 + k] * R0[static_cast<std::size_t>(j) * 3 + k];
        }
        T_rgb_rect0_.R[static_cast<std::size_t>(i) * 3 + j] = sum;
      }
      T_rgb_rect0_.t[static_cast<std::size_t>(i)] = T[static_cast<std::size_t>(i) * 4 + 3];
    }
    has_rgb_calib_.store(true);
  }

  mutable std::mutex depth_mu_;
  std::unique_ptr<wwc::depth_processor> depth_proc_;
  wwc::depth_config depth_cfg_;
  wwc::pointcloud_config pc_cfg_;
  wwc::rgb_calibration rgb_calib_;
  wwc::rigid_transform T_rgb_rect0_;

  std::mutex depth_cfg_mu_;
  wwc::depth_config depth_cfg_pending_;
  wwc::pointcloud_config pc_cfg_pending_;
  std::atomic<bool> depth_cfg_dirty_{false};

  std::mutex pending_mu_;
  std::condition_variable depth_cv_;
  std::vector<std::uint8_t> pending_buf_;
  int pending_w_ = 0, pending_h_ = 0;
  std::uint64_t pending_seq_ = 0, pending_ts_ns_ = 0;
  bool pending_has_frame_ = false;
  bool depth_worker_stop_ = false;
  std::thread depth_worker_;
#endif

  std::atomic<bool> has_rgb_calib_{false};
  std::atomic<bool> rgb_rotate_180_{false};
  bool has_override_calib_ = false;
  wwc::calibration_view override_calib_;

  std::atomic<bool> demo_stop_{false};
  std::thread demo_thread_;

  session_recorder recorder_;
  std::atomic<std::uint64_t> imu_rec_seq_{0};

  session_player player_;
  bool playback_open_ = false;
  bool playback_playing_ = false;
  bool playback_loop_ = true;
  std::size_t playback_idx_ = 0;
  double playback_anchor_wall_ = 0.0;
  std::uint64_t playback_anchor_ts_ns_ = 0;

  void notify_ui() noexcept {
    std::lock_guard<std::mutex> lk(wake_mu_);
    if (wake_cb_) wake_cb_();
  }

  std::mutex wake_mu_;
  std::function<void()> wake_cb_;

  double last_hotplug_poll_s_ = 0.0;
};

}  // namespace wwc_viewer
