// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include "device_impl.hpp"

namespace wwc {
namespace {

constexpr std::uint32_t fourcc_yuyv = detail::fourcc('Y', 'U', 'Y', 'V');
constexpr int k_imu_width = 10;
constexpr int k_imu_height = 120;

}  // namespace

imu_sensor::imu_sensor() = default;
imu_sensor::imu_sensor(std::shared_ptr<impl> impl) : impl_(std::move(impl)) {}
imu_sensor::~imu_sensor() {
  try {
    stop();
  } catch (...) {
  }
}
imu_sensor::imu_sensor(imu_sensor&&) noexcept = default;
imu_sensor& imu_sensor::operator=(imu_sensor&&) noexcept = default;

void imu_sensor::configure(const imu_config& cfg) {
  if (!impl_) throw exception(error::invalid_argument, "imu sensor not bound");
  if (impl_->streaming.load()) throw exception(error::busy, "cannot configure while streaming");
  if (cfg.accel_lsb_per_g <= 0.0 || cfg.gyro_lsb_per_dps <= 0.0) {
    throw exception(error::invalid_argument, "invalid imu_config");
  }
  impl_->cfg = cfg;
}

void imu_sensor::start(imu_callback cb) {
  if (!impl_) throw exception(error::invalid_argument, "imu sensor not bound");
  if (!cb) throw exception(error::invalid_argument, "null imu callback");
  if (impl_->streaming.load()) throw exception(error::busy, "already streaming");
  if (impl_->info.imu_node.empty()) {
    throw exception(error::not_found, "device has no IMU UVC node");
  }

  impl_->capture.open_node(impl_->info.imu_node, k_imu_width, k_imu_height, fourcc_yuyv, 0);
  try {
    impl_->capture.start();
  } catch (const exception&) {
    impl_->capture.close();
    throw;
  }

  impl_->callback = std::move(cb);
  impl_->last_hw_ticks = 0;
  impl_->stop_flag = false;
  impl_->streaming = true;

  auto self = impl_->self.lock();
  impl_->worker = std::thread([self]() {
    if (!self) return;
    while (!self->stop_flag.load()) {
      try {
        double ts = 0.0;
        std::uint64_t seq = 0;
        self->capture.dequeue(self->raw_buf, ts, seq);
        const auto host_ns = static_cast<std::uint64_t>(ts * 1e9);
        auto samples = parse_imu_uvc_buffer(self->raw_buf.data(), self->raw_buf.size(),
                                            host_ns, self->last_hw_ticks, self->cfg);
        for (const auto& s : samples) {
          if (self->stop_flag.load()) break;
          if (self->callback) self->callback(s);
        }
      } catch (const exception&) {
        if (self->stop_flag.load()) break;
        continue;
      }
    }
  });
}

void imu_sensor::stop() {
  if (!impl_) return;
  if (!impl_->streaming.load()) return;
  impl_->stop_flag = true;
  impl_->capture.stop();
  if (impl_->worker.joinable()) impl_->worker.join();
  impl_->capture.close();
  impl_->streaming = false;
  impl_->callback = nullptr;
}

bool imu_sensor::streaming() const {
  return impl_ && impl_->streaming.load();
}

}  // namespace wwc
