// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace wwc {

enum class error {
  ok = 0,
  not_found,
  ambiguous,
  usb_too_slow,
  busy,
  io,
  profile_mismatch,
  invalid_argument,
};

const char* to_string(error e) noexcept;

class exception : public std::runtime_error {
 public:
  explicit exception(error e, const std::string& detail);
  error code() const noexcept { return code_; }

 private:
  error code_;
};

struct device_info {
  std::string usb_vendor;   // "0403"
  std::string usb_product;  // observed lowercase USB PID, e.g. "602e" or "6030"
  std::string serial;       // USB iSerial, often the generic FTDI value
  std::string product_serial;     // factory ROM serial
  std::string device_model;       // factory ROM model
  std::string firmware_version;   // factory ROM firmware, "major.minor.patch"
  int camera_count = 0;
  int imu_count = 0;
  double usb_speed_mbps = 0.0;
  std::string stereo_node;  // e.g. /dev/video2
  std::string rgb_node;     // e.g. /dev/video0 (empty on 4-node stereo+IMU modules)
  std::string imu_node;     // e.g. /dev/video4
  std::string port;         // V4L bus_info
  std::string usb_port_id;  // sysfs USB device name, for example "2-1.3"
};

struct stream_config {
  int eye_width = 640;
  int eye_height = 400;
  int fps = 25;
  bool left_rotate_180 = false;
  bool right_rotate_180 = true;
  bool swap_lr = false;
};

struct video_frame {
  int width = 0;
  int height = 0;
  int stride = 0;
  std::uint64_t sequence = 0;
  std::uint64_t timestamp_ns = 0;
  const std::uint8_t* data = nullptr;
  std::size_t bytes = 0;
};

struct eye_calibration {
  std::string distortion_model;
  std::vector<double> K;  // 9
  std::vector<double> D;
  std::vector<double> R;  // 9
  std::vector<double> P;  // 12
};

struct rgb_calibration {
  int width = 0;
  int height = 0;
  std::string distortion_model = "radtan";
  std::vector<double> K;           // 9 (row-major 3x3)
  std::vector<double> D;           // 4 or 5 (k1, k2, p1, p2[, k3])
  std::vector<double> T_rgb_cam0;  // 16 (row-major 4x4, unrectified cam0 -> rgb)
};

struct calibration_view {
  std::string device_serial;
  std::string usb_serial;  // optional USB iSerial binding
  int width = 0;
  int height = 0;
  std::vector<eye_calibration> eyes;
  bool has_rgb = false;
  rgb_calibration rgb;
  // Transform from the IMU frame to the unrectified left stereo camera (cam0), row-major 4x4.
  // Read from the camera ROM, or from "T_cam0_imu" in a profile file.
  // A profile file without this field keeps the IMU pose read from the camera ROM.
  bool has_imu_extrinsic = false;
  std::vector<double> T_cam0_imu;
  // Timestamp offset between each camera and the IMU, in seconds: timeshift_cam_imu = t_imu - t_cam.
  // Index 0 is the left stereo camera cam0, index 1 is the right stereo camera cam1,
  // and index 2 is the RGB camera cam2. Read from the camera ROM, or from a profile file.
  // A profile file without these fields keeps the offsets read from the camera ROM.
  bool has_timeshift_cam_imu[3] = {false, false, false};
  double timeshift_cam_imu[3] = {0.0, 0.0, 0.0};
  // "rom" when decoded from the connected camera, "profile" when loaded from a file.
  std::string source;
};

enum class pixel_format {
  bayer8 = 0,
  rgb24,
  bgr24,
};

enum class bayer_order {
  rggb = 0,
  bggr,
  grbg,
  gbrg,
};

struct rgb_config {
  int width = 960;   // 960 or 1920
  int height = 540;  // 540 or 1080
  int fps = 30;
  pixel_format format = pixel_format::rgb24;
  bayer_order bayer = bayer_order::rggb;  // Ventuno 0403:6030: orange 来伊份 ink is red-above-blue
  bool rotate_180 = false;
  float wb_r = 1.0f;
  float wb_g = 1.0f;
  float wb_b = 1.0f;
};

struct imu_config {
  double gravity_mps2 = 9.80665;
  double accel_lsb_per_g = 2048.0;     // ±16g 16-bit signed
  double gyro_lsb_per_dps = 16.384;    // ±2000 dps 16-bit signed
  std::uint64_t hw_tick_ns = 10000;    // 100 kHz hardware clock (10 us/tick)
};

struct imu_sample {
  std::uint64_t timestamp_ns = 0;     // host capture timestamp (ns)
  std::uint64_t hw_timestamp_ns = 0;  // hardware clock timestamp (ns)
  std::array<double, 3> accel_mps2 = {0.0, 0.0, 0.0};
  std::array<double, 3> gyro_rads = {0.0, 0.0, 0.0};
};

using frame_callback = std::function<void(const video_frame&)>;
using imu_callback = std::function<void(const imu_sample&)>;

class stereo_sensor;
class rgb_sensor;
class imu_sensor;
class device;

class context {
 public:
  context();
  ~context();
  context(const context&) = delete;
  context& operator=(const context&) = delete;

  std::vector<device_info> query_devices() const;
  device open(const device_info& info) const;
  device open_default() const;

 private:
  struct impl;
  std::unique_ptr<impl> impl_;
};

class device {
 public:
  device();
  ~device();
  device(device&&) noexcept;
  device& operator=(device&&) noexcept;
  device(const device&) = delete;
  device& operator=(const device&) = delete;

  device_info info() const;
  stereo_sensor stereo();
  rgb_sensor rgb();
  imu_sensor imu();
  // Opening a device reads its factory calibration from the camera ROM.
  // load_profile replaces that calibration with the contents of a profile file.
  void load_profile(const std::string& path);
  bool has_calibration() const;
  const calibration_view& calibration() const;

 private:
  friend class context;
  struct impl;
  explicit device(std::unique_ptr<impl> impl);
  static device from_info(device_info info);
  void set_rom_calibration(calibration_view calibration);
  std::unique_ptr<impl> impl_;
};

class stereo_sensor {
 public:
  stereo_sensor();
  ~stereo_sensor();
  stereo_sensor(stereo_sensor&&) noexcept;
  stereo_sensor& operator=(stereo_sensor&&) noexcept;
  stereo_sensor(const stereo_sensor&) = delete;
  stereo_sensor& operator=(const stereo_sensor&) = delete;

  void configure(const stream_config& cfg);
  void start(frame_callback cb);
  void stop();
  bool streaming() const;
  void set_auto_exposure(bool enable);
  void set_exposure(int value);
  void set_gain(int value);

 private:
  friend class device;
  struct impl;
  explicit stereo_sensor(std::shared_ptr<impl> impl);
  std::shared_ptr<impl> impl_;
};

/** Convert raw GREY side-by-side (+ optional footer row) into stacked L/R mono. */
void layout_side_by_side_to_stack(const std::uint8_t* src, int src_width, int src_height,
                                  int src_stride, const stream_config& cfg,
                                  std::vector<std::uint8_t>& out_stack);

class rgb_sensor {
 public:
  rgb_sensor();
  ~rgb_sensor();
  rgb_sensor(rgb_sensor&&) noexcept;
  rgb_sensor& operator=(rgb_sensor&&) noexcept;
  rgb_sensor(const rgb_sensor&) = delete;
  rgb_sensor& operator=(const rgb_sensor&) = delete;

  void configure(const rgb_config& cfg);
  void start(frame_callback cb);
  void stop();
  bool streaming() const;
  void set_auto_exposure(bool enable);
  void set_exposure(int value);
  void set_gain(int value);

 private:
  friend class device;
  struct impl;
  explicit rgb_sensor(std::shared_ptr<impl> impl);
  std::shared_ptr<impl> impl_;
};

class imu_sensor {
 public:
  imu_sensor();
  ~imu_sensor();
  imu_sensor(imu_sensor&&) noexcept;
  imu_sensor& operator=(imu_sensor&&) noexcept;
  imu_sensor(const imu_sensor&) = delete;
  imu_sensor& operator=(const imu_sensor&) = delete;

  void configure(const imu_config& cfg);
  void start(imu_callback cb);
  void stop();
  bool streaming() const;

 private:
  friend class device;
  struct impl;
  explicit imu_sensor(std::shared_ptr<impl> impl);
  std::shared_ptr<impl> impl_;
};

/** Strip optional footer row, apply optional 180-deg rotation and bilinear Bayer demosaic. */
void layout_bayer_to_rgb(const std::uint8_t* src, int src_width, int src_height,
                         int src_stride, const rgb_config& cfg,
                         std::vector<std::uint8_t>& out_buf);

/** Parse a YUYV 10x120 (2400-byte) rolling-FIFO IMU UVC buffer into chronological SI samples.
 *  Updates last_hw_ticks in-place so repeated calls deduplicate overlapping FIFO entries. */
std::vector<imu_sample> parse_imu_uvc_buffer(const std::uint8_t* data, std::size_t bytes,
                                             std::uint64_t host_timestamp_ns,
                                             std::uint64_t& last_hw_ticks,
                                             const imu_config& cfg = {});

calibration_view load_calibration_file(const std::string& path);
// Decode factory calibration from ROM words indexed by ROM address, starting at address 0.
calibration_view calibration_from_rom_words(const std::vector<std::uint32_t>& words);
bool save_calibration_file(const std::string& path, const calibration_view& cal);
void require_profile_serial(const calibration_view& profile, const std::string& device_serial);

}  // namespace wwc
