// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include "device_impl.hpp"
#include "backend/usb_control.hpp"

namespace wwc {
namespace {

constexpr std::uint32_t fourcc_grey = detail::fourcc('G', 'R', 'E', 'Y');

}  // namespace

rgb_sensor::rgb_sensor() = default;
rgb_sensor::rgb_sensor(std::shared_ptr<impl> impl) : impl_(std::move(impl)) {}
rgb_sensor::~rgb_sensor() {
  try {
    stop();
  } catch (...) {
  }
}
rgb_sensor::rgb_sensor(rgb_sensor&&) noexcept = default;
rgb_sensor& rgb_sensor::operator=(rgb_sensor&&) noexcept = default;

void rgb_sensor::configure(const rgb_config& cfg) {
  if (!impl_) throw exception(error::invalid_argument, "rgb sensor not bound");
  if (impl_->streaming.load()) throw exception(error::busy, "cannot configure while streaming");
  if (cfg.width <= 0 || cfg.height <= 0 || cfg.fps <= 0) {
    throw exception(error::invalid_argument, "invalid rgb_config");
  }
  impl_->cfg = cfg;
}

void rgb_sensor::start(frame_callback cb) {
  if (!impl_) throw exception(error::invalid_argument, "rgb sensor not bound");
  if (!cb) throw exception(error::invalid_argument, "null frame callback");
  if (impl_->streaming.load()) throw exception(error::busy, "already streaming");
  if (impl_->info.rgb_node.empty()) {
    throw exception(error::not_found, "device has no middle RGB UVC node");
  }

  const int w = impl_->cfg.width;
  const int h = impl_->cfg.height;
  // WindWiz middle RGB UVC streams GREY Bayer with +1 footer row (960x541 / 1920x1081).
  try {
    impl_->capture.open_node(impl_->info.rgb_node, w, h + 1, fourcc_grey, impl_->cfg.fps);
  } catch (const exception& e) {
    if (e.code() == error::busy) throw;
    impl_->capture.open_node(impl_->info.rgb_node, w, h, fourcc_grey, impl_->cfg.fps);
  }

  if (impl_->capture.width() < w || impl_->capture.height() < h) {
    const std::string msg = "negotiated RGB size " +
                            std::to_string(impl_->capture.width()) + "x" +
                            std::to_string(impl_->capture.height()) + " < requested " +
                            std::to_string(w) + "x" + std::to_string(h);
    impl_->capture.close();
    throw exception(error::io, msg);
  }

  try {
    impl_->capture.start();
  } catch (const exception&) {
    impl_->capture.close();
    throw;
  }

  impl_->callback = std::move(cb);
  impl_->stop_flag = false;
  impl_->streaming = true;

  auto self = impl_->self.lock();
  impl_->worker = std::thread([self]() {
    if (!self) return;
    const int bpp = (self->cfg.format == pixel_format::bayer8) ? 1 : 3;
    while (!self->stop_flag.load()) {
      try {
        double ts = 0.0;
        std::uint64_t seq = 0;
        self->capture.dequeue(self->raw_plane, ts, seq);
        layout_bayer_to_rgb(self->raw_plane.data(), self->capture.width(),
                            self->capture.height(), self->capture.stride(),
                            self->cfg, self->out_buf);

        video_frame frame;
        frame.width = self->cfg.width;
        frame.height = self->cfg.height;
        frame.stride = self->cfg.width * bpp;
        frame.sequence = seq;
        frame.timestamp_ns = static_cast<std::uint64_t>(ts * 1e9);
        frame.data = self->out_buf.data();
        frame.bytes = self->out_buf.size();

        if (self->callback) self->callback(frame);
      } catch (const exception&) {
        if (self->stop_flag.load()) break;
        continue;
      }
    }
  });
}

void rgb_sensor::stop() {
  if (!impl_) return;
  if (!impl_->streaming.load()) return;
  impl_->stop_flag = true;
  impl_->capture.stop();
  if (impl_->worker.joinable()) impl_->worker.join();
  impl_->capture.close();
  impl_->streaming = false;
  impl_->callback = nullptr;
}

bool rgb_sensor::streaming() const {
  return impl_ && impl_->streaming.load();
}

void rgb_sensor::set_auto_exposure(bool enable) {
  if (!impl_) throw exception(error::invalid_argument, "rgb sensor not bound");
  if (!enable) return;  // Manual exposure is applied directly via USB sensor registers.
  impl_->capture.set_auto_exposure(true);
}

void rgb_sensor::set_exposure(int value) {
  if (!impl_) throw exception(error::invalid_argument, "rgb sensor not bound");
  auto usb = detail::usb_control::open_for_device(impl_->info);
  usb.set_rgb_exposure(value);
}

void rgb_sensor::set_gain(int value) {
  if (!impl_) throw exception(error::invalid_argument, "rgb sensor not bound");
  auto usb = detail::usb_control::open_for_device(impl_->info);
  usb.set_rgb_gain(value);
}

}  // namespace wwc
