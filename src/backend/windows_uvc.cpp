// SPDX-License-Identifier: Apache-2.0

#include "uvc_capture.hpp"
#include "frame_rows.hpp"
#include <objbase.h>
#include <initguid.h>
#include "windows_usb.hpp"
#include <ks.h>
#include <ksmedia.h>
#include <ksproxy.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <wrl.h>
#include <mutex>
#include <condition_variable>
#include <chrono>
#include <thread>
#include <memory>

namespace wwc::detail {
namespace {
using Microsoft::WRL::ComPtr;
void check(HRESULT hr, const char* op) {
  if (FAILED(hr)) throw exception(error::io, std::string(op) + " HRESULT " + std::to_string(hr));
}

struct apartment {
  HRESULT hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
  ~apartment() { if (SUCCEEDED(hr)) CoUninitialize(); }
};

struct foundation {
  foundation() { check(MFStartup(MF_VERSION), "MFStartup"); }
  ~foundation() { MFShutdown(); }
};

void initialize() {
  thread_local apartment com;
  if (com.hr != RPC_E_CHANGED_MODE) check(com.hr, "CoInitializeEx");
  static foundation runtime;
}

ComPtr<IMFAttributes> attributes() {
  ComPtr<IMFAttributes> attrs;
  check(MFCreateAttributes(&attrs, 2), "MFCreateAttributes");
  check(attrs->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE,
                       MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID), "video source");
  return attrs;
}

struct devices {
  IMFActivate** list = nullptr;
  UINT32 count = 0;
  ~devices() {
    for (UINT32 i = 0; i < count; ++i) list[i]->Release();
    CoTaskMemFree(list);
  }
};

// Only one read is outstanding. Keep the callback independent of the reader
// so releasing a stopped stream cannot create a COM reference cycle.
class sample_callback final : public Microsoft::WRL::RuntimeClass<
    Microsoft::WRL::RuntimeClassFlags<Microsoft::WRL::ClassicCom>, IMFSourceReaderCallback> {
 public:
  std::mutex mutex;
  std::condition_variable ready;
  bool complete = false;
  bool stopped = false;
  HRESULT status = S_OK;
  DWORD flags = 0;
  double arrival = 0;
  ComPtr<IMFSample> sample;

  STDMETHODIMP OnReadSample(HRESULT hr, DWORD, DWORD f, LONGLONG, IMFSample* value) override {
    std::lock_guard<std::mutex> lock(mutex);
    if (!stopped) {
      arrival = std::chrono::duration<double>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
      status = hr;
      flags = f;
      sample = value;
      complete = true;
      ready.notify_one();
    }
    return S_OK;
  }
  STDMETHODIMP OnFlush(DWORD) override { return S_OK; }
  STDMETHODIMP OnEvent(DWORD, IMFMediaEvent*) override { return S_OK; }
};

constexpr auto grey = fourcc('G','R','E','Y');
constexpr auto yuyv = fourcc('Y','U','Y','V');
constexpr DWORD stream = MF_SOURCE_READER_FIRST_VIDEO_STREAM;
}  // namespace

struct uvc_capture::state {
  ComPtr<IMFMediaSource> source;
  ComPtr<sample_callback> callback = Microsoft::WRL::Make<sample_callback>();
  ComPtr<IMFSourceReader> reader;
  UINT32 row = 0;
  UINT32 pitch = 0;
  uint64_t sequence = 0;

  ~state() {
    // Source Reader owns source shutdown once successfully created.
    if (!reader && source) source->Shutdown();
  }

  void open(const std::string& path) {
    initialize();
    auto attrs = attributes();
    auto link = win_usb::wide_path(path);
    check(attrs->SetString(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK,
                           link.c_str()), "camera path");
    check(MFCreateDeviceSource(attrs.Get(), &source), "open UVC source");
    check(attrs->SetUINT32(MF_READWRITE_DISABLE_CONVERTERS, TRUE), "disable conversion");
    if (!callback) check(E_OUTOFMEMORY, "allocate camera callback");
    check(attrs->SetUnknown(MF_SOURCE_READER_ASYNC_CALLBACK, callback.Get()), "async reader");
    check(MFCreateSourceReaderFromMediaSource(source.Get(), attrs.Get(), &reader), "source reader");
  }

  template<class Visitor>
  void modes(Visitor visit) {
    for (DWORD i = 0; ; ++i) {
      ComPtr<IMFMediaType> type;
      if (FAILED(reader->GetNativeMediaType(stream, i, &type))) break;
      GUID subtype{};
      UINT32 w{}, h{};
      if (FAILED(type->GetGUID(MF_MT_SUBTYPE, &subtype)) ||
          FAILED(MFGetAttributeSize(type.Get(), MF_MT_FRAME_SIZE, &w, &h))) continue;
      auto format = subtype.Data1;
      if (format == fourcc('Y','8',' ',' ') || format == fourcc('Y','8','0','0') ||
          subtype == MFVideoFormat_L8) format = grey;
      if (subtype == MFVideoFormat_YUY2) format = yuyv;
      if ((format == grey || format == yuyv) && visit(type.Get(), w, h, format)) break;
    }
  }
};

std::vector<enumerated_node> enumerate_uvc_nodes(std::uint16_t vid) {
  initialize();
  devices devs;
  auto attrs = attributes();
  check(MFEnumDeviceSources(attrs.Get(), &devs.list, &devs.count), "enumerate cameras");
  std::vector<enumerated_node> result;
  if (vid != 0x0403) return result;
  for (UINT32 i = 0; i < devs.count; ++i) {
    wchar_t link[2048]{};
    if (FAILED(devs.list[i]->GetString(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK,
                                      link, 2048, nullptr))) continue;
    enumerated_node n;
    char path[2048]{};
    if (!WideCharToMultiByte(CP_UTF8, 0, link, -1, path, sizeof(path), nullptr, nullptr)) continue;
    n.path = path;
    n.usb_device_dir = win_usb::parent(link, &n.pid);
    if (n.usb_device_dir.empty()) continue;
    n.bus_info = n.usb_device_dir;
    n.serial = n.bus_info.substr(n.bus_info.rfind('\\') + 1);
    n.vid = vid;
    try {
      uvc_capture::state probe;
      probe.open(n.path);
      probe.modes([&](IMFMediaType*, UINT32 w, UINT32 h, DWORD format) {
        n.width = w;
        n.height = h;
        n.pixelformat = format;
        result.push_back(n);
        return false;
      });
    } catch (const exception&) {
      // An inaccessible interface must not hide other cameras.
    }
  }
  return result;
}

uvc_capture::~uvc_capture() { close(); }

void uvc_capture::open_node(const std::string& path, int w, int h, uint32_t fmt, int fps) {
  close();
  auto next = std::make_shared<state>();
  next->open(path);
  next->modes([&](IMFMediaType* type, UINT32 width, UINT32 height, DWORD format) {
    if (width != UINT32(w) || height != UINT32(h) || fmt != format) return false;
    UINT32 num{}, den{};
    if (fps && SUCCEEDED(MFGetAttributeRatio(type, MF_MT_FRAME_RATE, &num, &den)) &&
        den && (num + den / 2) / den != UINT32(fps)) return false;
    if (FAILED(next->reader->SetCurrentMediaType(stream, nullptr, type))) return false;
    next->row = width * (fmt == yuyv ? 2 : 1);
    next->pitch = MFGetAttributeUINT32(type, MF_MT_DEFAULT_STRIDE, next->row);
    return true;
  });
  if (!next->row) throw exception(error::io, "Requested native UVC format, dimensions or FPS unavailable");
  width_ = w;
  height_ = h;
  bytes_per_line_ = next->row;
  win_ = std::move(next);
}

void uvc_capture::start() {
  if (!win_) throw exception(error::io, "Camera is closed");
  streaming_ = true;
}

void uvc_capture::stop() {
  if (!streaming_.exchange(false)) return;
  auto& cb = *win_->callback.Get();
  std::lock_guard<std::mutex> lock(cb.mutex);
  cb.stopped = true;
  cb.ready.notify_one();
}

void uvc_capture::close() {
  stop();
  win_.reset();
  width_ = height_ = bytes_per_line_ = 0;
}

void uvc_capture::dequeue(std::vector<uint8_t>& plane, double& ts, uint64_t& seq) {
  initialize();
  auto& s = *win_;
  ComPtr<IMFSample> sample;
  DWORD flags{};
  auto& cb = *s.callback.Get();
  auto hr = s.reader->ReadSample(stream, 0, nullptr, nullptr, nullptr, nullptr);
  if (SUCCEEDED(hr)) {
    std::unique_lock<std::mutex> lock(cb.mutex);
    cb.ready.wait(lock, [&] { return cb.complete || cb.stopped; });
    if (cb.stopped) throw exception(error::io, "Camera stopped");
    ts = cb.arrival;
    hr = cb.status;
    flags = cb.flags;
    sample = std::move(cb.sample);
    cb.complete = false;
  }
  if (FAILED(hr) || !sample || (flags & (MF_SOURCE_READERF_ERROR | MF_SOURCE_READERF_ENDOFSTREAM |
                                       MF_SOURCE_READERF_CURRENTMEDIATYPECHANGED))) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    throw exception(error::io, "UVC sample unavailable");
  }
  ComPtr<IMFMediaBuffer> buf;
  check(sample->ConvertToContiguousBuffer(&buf), "sample buffer");
  plane.resize(size_t(s.row) * height_);
  BYTE* data{};
  DWORD length{};
  check(buf->Lock(&data, nullptr, &length), "lock sample");
  const auto pitch = length == plane.size() ? s.row : s.pitch;
  const bool valid = pack_rows(plane.data(), plane.size(), data, length, s.row, pitch, height_);
  buf->Unlock();
  if (!valid) throw exception(error::io, "Invalid raw sample pitch or length");
  seq = s.sequence++;
}

void uvc_capture::set_auto_exposure(bool enable) {
  if (!win_) throw exception(error::invalid_argument, "Camera is closed");
  ComPtr<IKsControl> control;
  check(win_->source.As(&control), "UVC camera controls");
  KSPROPERTY_CAMERACONTROL_S value{};
  value.Property.Set = PROPSETID_VIDCAP_CAMERACONTROL;
  value.Property.Id = KSPROPERTY_CAMERACONTROL_EXPOSURE;
  value.Property.Flags = KSPROPERTY_TYPE_GET;
  ULONG bytes{};
  check(control->KsProperty(&value.Property, sizeof(value), &value, sizeof(value), &bytes),
        "read exposure mode");
  value.Property.Flags = KSPROPERTY_TYPE_SET;
  value.Flags = enable ? KSPROPERTY_CAMERACONTROL_FLAGS_AUTO : KSPROPERTY_CAMERACONTROL_FLAGS_MANUAL;
  check(control->KsProperty(&value.Property, sizeof(value), &value, sizeof(value), &bytes),
        "set exposure mode");
}
}  // namespace wwc::detail
