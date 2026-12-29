// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include "device_impl.hpp"

namespace wwc {

device::device() = default;
device::device(std::unique_ptr<impl> impl) : impl_(std::move(impl)) {}
device::~device() = default;
device::device(device&&) noexcept = default;
device& device::operator=(device&&) noexcept = default;

device_info device::info() const {
  if (!impl_) throw exception(error::invalid_argument, "device not open");
  return impl_->info;
}

stereo_sensor device::stereo() {
  if (!impl_) throw exception(error::invalid_argument, "device not open");
  if (impl_->info.stereo_node.empty()) {
    throw exception(error::not_found, "device has no stereo UVC node");
  }
  if (!impl_->stereo_s) {
    auto s = std::make_shared<stereo_sensor::impl>();
    s->info = impl_->info;
    s->self = s;
    impl_->stereo_s = s;
  }
  return stereo_sensor(impl_->stereo_s);
}

rgb_sensor device::rgb() {
  if (!impl_) throw exception(error::invalid_argument, "device not open");
  if (impl_->info.rgb_node.empty()) {
    throw exception(error::not_found, "device has no middle RGB UVC node");
  }
  if (!impl_->rgb_s) {
    auto s = std::make_shared<rgb_sensor::impl>();
    s->info = impl_->info;
    s->self = s;
    impl_->rgb_s = s;
  }
  return rgb_sensor(impl_->rgb_s);
}

imu_sensor device::imu() {
  if (!impl_) throw exception(error::invalid_argument, "device not open");
  if (impl_->info.imu_node.empty()) {
    throw exception(error::not_found, "device has no IMU UVC node");
  }
  if (!impl_->imu_s) {
    auto s = std::make_shared<imu_sensor::impl>();
    s->info = impl_->info;
    s->self = s;
    impl_->imu_s = s;
  }
  return imu_sensor(impl_->imu_s);
}

void device::load_profile(const std::string& path) {
  if (!impl_) throw exception(error::invalid_argument, "device not open");
  auto view = load_calibration_file(path);
  const std::string& usb = impl_->info.serial;
  const std::string& rom = impl_->info.product_serial;
  if (!rom.empty()) {
    const bool rom_match = view.device_serial == rom;
    // The USB serial can be the generic FTDI value shared by several WindWiz cameras,
    // so a profile is accepted only when its factory serial matches this camera.
    if (!rom_match) {
      throw exception(error::profile_mismatch,
                      "profile serial '" + view.device_serial + "' != device '" + rom + "'");
    }
  } else {
    require_profile_serial(view, usb);
  }
  view.source = "profile";
  // A profile file that has no IMU pose or camera-to-IMU time offset keeps those values
  // from the calibration already read for this camera.
  const bool same_device =
      impl_->calibration &&
      (impl_->calibration->device_serial.empty() ||
       impl_->calibration->device_serial == view.device_serial);
  if (same_device && !view.has_imu_extrinsic &&
      impl_->calibration->has_imu_extrinsic && impl_->calibration->T_cam0_imu.size() == 16) {
    view.has_imu_extrinsic = true;
    view.T_cam0_imu = impl_->calibration->T_cam0_imu;
  }
  if (same_device) {
    for (int i = 0; i < 3; ++i) {
      if (!view.has_timeshift_cam_imu[i] && impl_->calibration->has_timeshift_cam_imu[i]) {
        view.has_timeshift_cam_imu[i] = true;
        view.timeshift_cam_imu[i] = impl_->calibration->timeshift_cam_imu[i];
      }
    }
  }
  impl_->calibration = std::move(view);
}

bool device::has_calibration() const {
  return impl_ && impl_->calibration.has_value();
}

const calibration_view& device::calibration() const {
  if (!has_calibration()) throw exception(error::invalid_argument, "no calibration available");
  return *impl_->calibration;
}

void device::set_rom_calibration(calibration_view calibration) {
  if (!impl_) throw exception(error::invalid_argument, "device not open");
  impl_->calibration = std::move(calibration);
}

device device::from_info(device_info info) {
  auto i = std::make_unique<impl>();
  i->info = std::move(info);
  return device(std::move(i));
}

}  // namespace wwc
