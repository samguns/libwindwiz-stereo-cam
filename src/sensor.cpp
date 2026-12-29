// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include "device_impl.hpp"
#include "backend/usb_control.hpp"

namespace wwc {
namespace {

constexpr std::uint32_t fourcc_grey = detail::fourcc('G', 'R', 'E', 'Y');

}  // namespace

stereo_sensor::stereo_sensor() = default;
stereo_sensor::stereo_sensor(std::shared_ptr<impl> impl) : impl_(std::move(impl)) {}
stereo_sensor::~stereo_sensor() {
  try {
    stop();
  } catch (...) {
  }
}
stereo_sensor::stereo_sensor(stereo_sensor&&) noexcept = default;
stereo_sensor& stereo_sensor::operator=(stereo_sensor&&) noexcept = default;

void stereo_sensor::configure(const stream_config& cfg) {
  if (!impl_) throw exception(error::invalid_argument, "sensor not bound");
  if (impl_->streaming.load()) throw exception(error::busy, "cannot configure while streaming");
  if (cfg.eye_width <= 0 || cfg.eye_height <= 0 || cfg.fps <= 0) {
    throw exception(error::invalid_argument, "invalid stream_config");
  }
  impl_->cfg = cfg;
}

void stereo_sensor::start(frame_callback cb) {
  if (!impl_) throw exception(error::invalid_argument, "sensor not bound");
  if (!cb) throw exception(error::invalid_argument, "null frame callback");
  if (impl_->streaming.load()) throw exception(error::busy, "already streaming");

  const int raw_w = impl_->cfg.eye_width * 2;
  const int eye_h = impl_->cfg.eye_height;
  // Negotiate GREY with footer row (height+1) as on Ventuno
  const int try_h = eye_h + 1;

  try {
    impl_->capture.open_node(impl_->info.stereo_node, raw_w, try_h, fourcc_grey, impl_->cfg.fps);
  } catch (const exception& e) {
    if (e.code() == error::busy) throw;
    // Fallback without footer row
    impl_->capture.open_node(impl_->info.stereo_node, raw_w, eye_h, fourcc_grey, impl_->cfg.fps);
  }

  if (impl_->capture.width() < raw_w || impl_->capture.height() < eye_h) {
    const std::string msg = "negotiated stereo size " +
                            std::to_string(impl_->capture.width()) + "x" +
                            std::to_string(impl_->capture.height()) + " < requested " +
                            std::to_string(raw_w) + "x" + std::to_string(eye_h);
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
    while (!self->stop_flag.load()) {
      try {
        double ts = 0;
        std::uint64_t seq = 0;
        self->capture.dequeue(self->raw_plane, ts, seq);
        const int src_w = self->capture.width();
        const int src_h = self->capture.height();
        const int stride = src_w;  // dequeue packs tightly
        layout_side_by_side_to_stack(self->raw_plane.data(), src_w, src_h, stride, self->cfg,
                                     self->stack);

        video_frame frame;
        frame.width = self->cfg.eye_width;
        frame.height = self->cfg.eye_height * 2;
        frame.stride = frame.width;
        frame.sequence = seq;
        frame.timestamp_ns = static_cast<std::uint64_t>(ts * 1e9);
        frame.data = self->stack.data();
        frame.bytes = self->stack.size();

        if (self->callback) self->callback(frame);
      } catch (const exception&) {
        if (self->stop_flag.load()) break;
        // Transient; keep trying briefly
        continue;
      }
    }
  });
}

void stereo_sensor::stop() {
  if (!impl_) return;
  if (!impl_->streaming.load()) return;
  impl_->stop_flag = true;
  impl_->capture.stop();
  if (impl_->worker.joinable()) impl_->worker.join();
  impl_->capture.close();
  impl_->streaming = false;
  impl_->callback = nullptr;
}

bool stereo_sensor::streaming() const {
  return impl_ && impl_->streaming.load();
}

void stereo_sensor::set_auto_exposure(bool enable) {
  if (!impl_) throw exception(error::invalid_argument, "sensor not bound");
  if (!enable) return;  // Manual exposure is applied directly via USB sensor registers.
  impl_->capture.set_auto_exposure(true);
}

void stereo_sensor::set_exposure(int value) {
  if (!impl_) throw exception(error::invalid_argument, "sensor not bound");
  auto usb = detail::usb_control::open_for_device(impl_->info);
  usb.set_stereo_exposure(value);
}

void stereo_sensor::set_gain(int value) {
  if (!impl_) throw exception(error::invalid_argument, "sensor not bound");
  auto usb = detail::usb_control::open_for_device(impl_->info);
  usb.set_stereo_gain(value);
}

}  // namespace wwc
