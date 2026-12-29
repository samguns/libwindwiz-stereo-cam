// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include <array>
#include <cmath>
#include <cstring>

namespace wwc {
namespace {

// ROM layout observed on FS-VI80-T80M-C. Addresses are word addresses.
constexpr std::uint16_t k_serial_addr = 0x89;
constexpr int k_serial_words = 8;
constexpr std::uint16_t k_camera_count_addr = 0x91;
constexpr std::uint16_t k_first_camera_addr = 0x94;
constexpr std::uint16_t k_camera_stride = 0x20;
constexpr std::uint16_t k_rom_words = 0x100;

// Offsets inside one camera block.
constexpr std::uint16_t k_off_distortion_model = 2;
constexpr std::uint16_t k_off_width = 3;
constexpr std::uint16_t k_off_height = 4;
constexpr std::uint16_t k_off_quat_imu = 6;     // x, y, z, w of rotation from IMU to camera
constexpr std::uint16_t k_off_trans_imu = 10;   // translation from IMU to camera
constexpr std::uint16_t k_off_distortion = 13;  // 4 coefficients
constexpr std::uint16_t k_off_intrinsics = 21;  // fx, fy, cx, cy
constexpr std::uint16_t k_off_timeshift = 29;   // timeshift_cam_imu = t_imu - t_cam, seconds

// Distortion model codes match the vendor enumeration.
constexpr std::uint32_t k_model_none = 0;
constexpr std::uint32_t k_model_kb4 = 1;
constexpr std::uint32_t k_model_radtan = 2;
constexpr std::uint32_t k_model_brown_conrady = 3;
constexpr std::uint32_t k_model_cvbasic = 4;

using Mat3 = std::array<double, 9>;
using Vec3 = std::array<double, 3>;

struct rigid {
  Mat3 R{1, 0, 0, 0, 1, 0, 0, 0, 1};
  Vec3 t{0, 0, 0};
};

std::uint32_t word_at(const std::vector<std::uint32_t>& words, std::size_t addr) {
  if (addr >= words.size()) {
    throw exception(error::io, "camera ROM calibration is incomplete");
  }
  return words[addr];
}

double float_at(const std::vector<std::uint32_t>& words, std::size_t addr) {
  const std::uint32_t bits = word_at(words, addr);
  float value = 0.0f;
  std::memcpy(&value, &bits, sizeof(value));
  if (!std::isfinite(value)) {
    throw exception(error::io, "camera ROM calibration contains a non-finite value");
  }
  return static_cast<double>(value);
}

std::string text_at(const std::vector<std::uint32_t>& words, std::size_t addr, int count) {
  std::string out;
  for (int i = 0; i < count; ++i) {
    const std::uint32_t w = word_at(words, addr + static_cast<std::size_t>(i));
    for (int b = 3; b >= 0; --b) {
      const char c = static_cast<char>((w >> (8 * b)) & 0xFF);
      if (c == '\0') return out;
      out.push_back(c);
    }
  }
  return out;
}

Mat3 mul3(const Mat3& a, const Mat3& b) {
  Mat3 out{};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      for (int k = 0; k < 3; ++k) out[i * 3 + j] += a[i * 3 + k] * b[k * 3 + j];
  return out;
}

Vec3 mul3v(const Mat3& a, const Vec3& v) {
  Vec3 out{};
  for (int i = 0; i < 3; ++i)
    for (int k = 0; k < 3; ++k) out[i] += a[i * 3 + k] * v[k];
  return out;
}

Mat3 transpose3(const Mat3& a) {
  return {a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]};
}

rigid inverse(const rigid& a) {
  rigid out;
  out.R = transpose3(a.R);
  const Vec3 rt = mul3v(out.R, a.t);
  out.t = {-rt[0], -rt[1], -rt[2]};
  return out;
}

// Transform that takes points from frame `from` into frame `to`.
rigid relative(const rigid& to_from_imu, const rigid& from_from_imu) {
  const rigid imu_from_from = inverse(from_from_imu);
  rigid out;
  out.R = mul3(to_from_imu.R, imu_from_from.R);
  const Vec3 rt = mul3v(to_from_imu.R, imu_from_from.t);
  out.t = {rt[0] + to_from_imu.t[0], rt[1] + to_from_imu.t[1], rt[2] + to_from_imu.t[2]};
  return out;
}

std::vector<double> to_matrix4(const rigid& t) {
  return {
      t.R[0], t.R[1], t.R[2], t.t[0],
      t.R[3], t.R[4], t.R[5], t.t[1],
      t.R[6], t.R[7], t.R[8], t.t[2],
      0.0, 0.0, 0.0, 1.0,
  };
}

Mat3 rotation_from_quaternion(double x, double y, double z, double w) {
  const double n = std::sqrt(x * x + y * y + z * z + w * w);
  if (!(n > 0.5) || std::abs(n - 1.0) > 0.05) {
    throw exception(error::io, "camera ROM calibration has an invalid rotation");
  }
  x /= n;
  y /= n;
  z /= n;
  w /= n;
  return {
      1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w),
      2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
      2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y),
  };
}

// Rotation that maps vector t onto [-|t|, 0, 0], as used for stereo rectification.
Mat3 rotation_align_neg_x(Vec3 t) {
  const double n = std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
  if (!(n > 1e-12)) throw exception(error::io, "camera ROM stereo baseline is invalid");
  for (auto& v : t) v /= n;
  const Vec3 target{-1.0, 0.0, 0.0};
  Vec3 axis{t[1] * target[2] - t[2] * target[1], t[2] * target[0] - t[0] * target[2],
            t[0] * target[1] - t[1] * target[0]};
  const double s = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
  const double c = t[0] * target[0] + t[1] * target[1] + t[2] * target[2];
  if (s < 1e-12) {
    if (c > 0.0) return {1, 0, 0, 0, 1, 0, 0, 0, 1};
    return {-1, 0, 0, 0, 1, 0, 0, 0, -1};
  }
  for (auto& v : axis) v /= s;
  const double kx = axis[0], ky = axis[1], kz = axis[2];
  const Mat3 K{0, -kz, ky, kz, 0, -kx, -ky, kx, 0};
  const Mat3 K2 = mul3(K, K);
  Mat3 R{};
  for (int i = 0; i < 9; ++i) {
    R[i] = (i % 4 == 0 ? 1.0 : 0.0) + K[i] * s + K2[i] * (1.0 - c);
  }
  return R;
}

struct rom_camera {
  int width = 0;
  int height = 0;
  std::string distortion_model;
  int distortion_count = 4;
  std::vector<double> D;
  std::vector<double> K;
  rigid cam_from_imu;
  bool has_timeshift = false;
  double timeshift = 0.0;
};

std::string distortion_name(std::uint32_t model, int& count) {
  switch (model) {
    case k_model_kb4:
      count = 4;
      return "equidistant";
    case k_model_cvbasic:
      count = 8;
      return "rational_polynomial";
    case k_model_radtan:
      count = 4;
      return "radtan";
    case k_model_brown_conrady:
    case k_model_none:
      count = 5;
      return "plumb_bob";
    default:
      throw exception(error::io, "camera ROM calibration has an unsupported distortion model");
  }
}

rom_camera read_camera(const std::vector<std::uint32_t>& words, int index) {
  const std::size_t base = k_first_camera_addr + static_cast<std::size_t>(index) * k_camera_stride;
  rom_camera cam;
  cam.width = static_cast<int>(word_at(words, base + k_off_width));
  cam.height = static_cast<int>(word_at(words, base + k_off_height));
  if (cam.width <= 0 || cam.height <= 0 || cam.width > 8192 || cam.height > 8192) {
    throw exception(error::io, "camera ROM calibration has an invalid image size");
  }
  int stored = 4;
  cam.distortion_model = distortion_name(word_at(words, base + k_off_distortion_model), stored);
  // The ROM block stores four distortion coefficients.
  cam.distortion_count = std::min(stored, 4);
  for (int k = 0; k < cam.distortion_count; ++k) {
    cam.D.push_back(float_at(words, base + k_off_distortion + static_cast<std::size_t>(k)));
  }
  if (stored == 5) cam.D.push_back(0.0);

  const double fx = float_at(words, base + k_off_intrinsics);
  const double fy = float_at(words, base + k_off_intrinsics + 1);
  const double cx = float_at(words, base + k_off_intrinsics + 2);
  const double cy = float_at(words, base + k_off_intrinsics + 3);
  if (!(fx > 0.0) || !(fy > 0.0)) {
    throw exception(error::io, "camera ROM calibration has invalid focal lengths");
  }
  cam.K = {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0};

  cam.cam_from_imu.R = rotation_from_quaternion(
      float_at(words, base + k_off_quat_imu), float_at(words, base + k_off_quat_imu + 1),
      float_at(words, base + k_off_quat_imu + 2), float_at(words, base + k_off_quat_imu + 3));
  cam.cam_from_imu.t = {float_at(words, base + k_off_trans_imu),
                        float_at(words, base + k_off_trans_imu + 1),
                        float_at(words, base + k_off_trans_imu + 2)};

  const std::uint32_t shift_word = word_at(words, base + k_off_timeshift);
  const double shift = float_at(words, base + k_off_timeshift);
  if (shift_word != 0xffffffffu && std::isfinite(shift)) {
    cam.has_timeshift = true;
    cam.timeshift = shift;
  }
  return cam;
}

}  // namespace

calibration_view calibration_from_rom_words(const std::vector<std::uint32_t>& words) {
  if (words.size() < k_rom_words) {
    throw exception(error::io, "camera ROM calibration is incomplete");
  }
  const int camera_count = static_cast<int>(word_at(words, k_camera_count_addr));
  if (camera_count < 2 || camera_count > 3) {
    throw exception(error::io, "camera ROM reports an unsupported camera count");
  }

  const rom_camera left = read_camera(words, 0);
  const rom_camera right = read_camera(words, 1);

  calibration_view view;
  view.source = "rom";
  view.device_serial = text_at(words, k_serial_addr, k_serial_words);
  if (view.device_serial.empty()) {
    throw exception(error::io, "camera ROM serial is empty");
  }

  // Stereo calibration is expressed at 640x400, matching profile.json.
  view.width = 640;
  view.height = 400;
  const double sx0 = static_cast<double>(view.width) / left.width;
  const double sy0 = static_cast<double>(view.height) / left.height;
  const double sx1 = static_cast<double>(view.width) / right.width;
  const double sy1 = static_cast<double>(view.height) / right.height;

  eye_calibration eye0;
  eye0.distortion_model = left.distortion_model;
  eye0.D = left.D;
  eye0.K = {left.K[0] * sx0, 0.0, left.K[2] * sx0, 0.0, left.K[4] * sy0, left.K[5] * sy0, 0.0, 0.0, 1.0};

  eye_calibration eye1;
  eye1.distortion_model = right.distortion_model;
  eye1.D = right.D;
  eye1.K = {right.K[0] * sx1, 0.0, right.K[2] * sx1, 0.0, right.K[4] * sy1, right.K[5] * sy1, 0.0, 0.0, 1.0};

  // Right camera relative to left camera.
  const rigid right_from_left = relative(right.cam_from_imu, left.cam_from_imu);
  const Vec3& trans = right_from_left.t;
  const double baseline = std::sqrt(trans[0] * trans[0] + trans[1] * trans[1] + trans[2] * trans[2]);
  const Mat3 R1 = rotation_align_neg_x(trans);
  const Mat3 R0 = mul3(R1, right_from_left.R);
  eye0.R.assign(R0.begin(), R0.end());
  eye1.R.assign(R1.begin(), R1.end());

  const double fx = eye0.K[0], fy = eye0.K[4], cx = eye0.K[2], cy = eye0.K[5];
  eye0.P = {fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0};
  eye1.P = {fx, 0.0, cx, -fx * baseline, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0};
  view.eyes = {eye0, eye1};

  view.has_timeshift_cam_imu[0] = left.has_timeshift;
  view.timeshift_cam_imu[0] = left.timeshift;
  view.has_timeshift_cam_imu[1] = right.has_timeshift;
  view.timeshift_cam_imu[1] = right.timeshift;

  if (camera_count >= 3) {
    const rom_camera rgb = read_camera(words, 2);
    view.has_rgb = true;
    view.rgb.width = rgb.width;
    view.rgb.height = rgb.height;
    view.rgb.distortion_model = rgb.distortion_model;
    view.rgb.K = rgb.K;
    view.rgb.D = rgb.D;
    view.rgb.T_rgb_cam0 = to_matrix4(relative(rgb.cam_from_imu, left.cam_from_imu));
    view.has_timeshift_cam_imu[2] = rgb.has_timeshift;
    view.timeshift_cam_imu[2] = rgb.timeshift;
  }

  view.has_imu_extrinsic = true;
  view.T_cam0_imu = to_matrix4(left.cam_from_imu);
  return view;
}

}  // namespace wwc
