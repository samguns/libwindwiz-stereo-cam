// SPDX-License-Identifier: Apache-2.0

#include "uvc_capture.hpp"
#include "frame_rows.hpp"

#include <dirent.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cstdio>
#include <cstring>
#include <fstream>

namespace wwc {
namespace detail {
namespace {

constexpr int k_buffer_count = 8;

int xioctl(int fd, unsigned long request, void* arg) {
  int r;
  do {
    r = ioctl(fd, request, arg);
  } while (r == -1 && errno == EINTR);
  return r;
}

bool parse_vid_pid_from_uevent(const std::string& uevent_path, std::uint16_t& vid, std::uint16_t& pid) {
  std::ifstream in(uevent_path);
  if (!in) return false;
  std::string line;
  std::string product;
  while (std::getline(in, line)) {
    if (line.rfind("PRODUCT=", 0) == 0) {
      product = line.substr(8);
      break;
    }
  }
  if (product.empty()) return false;
  // PRODUCT=vid/pid/rev in hex, e.g. 403/6030/600
  unsigned int v = 0, p = 0, rev = 0;
  if (std::sscanf(product.c_str(), "%x/%x/%x", &v, &p, &rev) < 2) return false;
  vid = static_cast<std::uint16_t>(v);
  pid = static_cast<std::uint16_t>(p);
  return true;
}

std::string sysfs_usb_device_dir(const std::string& video_devnode) {
  std::string name = video_devnode;
  auto slash = name.find_last_of('/');
  if (slash != std::string::npos) name = name.substr(slash + 1);
  std::string link = "/sys/class/video4linux/" + name + "/device";
  char resolved[PATH_MAX];
  if (!::realpath(link.c_str(), resolved)) return {};
  return std::string(resolved);
}

std::string find_serial_walking_up(std::string sysfs_path) {
  for (int i = 0; i < 8 && !sysfs_path.empty(); ++i) {
    std::ifstream in(sysfs_path + "/serial");
    if (in) {
      std::string s;
      std::getline(in, s);
      while (!s.empty() && (s.back() == '\n' || s.back() == '\r' || s.back() == ' ')) s.pop_back();
      if (!s.empty()) return s;
    }
    auto pos = sysfs_path.find_last_of('/');
    if (pos == std::string::npos || pos == 0) break;
    sysfs_path = sysfs_path.substr(0, pos);
  }
  return {};
}

}  // namespace

std::vector<enumerated_node> enumerate_uvc_nodes(std::uint16_t vid) {
  std::vector<enumerated_node> out;
  DIR* dir = ::opendir("/sys/class/video4linux");
  if (!dir) return out;
  while (dirent* ent = ::readdir(dir)) {
    std::string name = ent->d_name;
    if (name.rfind("video", 0) != 0) continue;
    std::string path = "/dev/" + name;

    int fd = ::open(path.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) continue;

    v4l2_capability cap{};
    if (xioctl(fd, VIDIOC_QUERYCAP, &cap) < 0) {
      ::close(fd);
      continue;
    }
    const bool capture = (cap.device_caps & V4L2_CAP_VIDEO_CAPTURE) ||
                         (cap.capabilities & V4L2_CAP_VIDEO_CAPTURE);
    if (!capture) {
      ::close(fd);
      continue;
    }

    std::string sysdev = sysfs_usb_device_dir(path);
    std::uint16_t found_vid = 0, found_pid = 0;
    bool id_ok = false;
    if (!sysdev.empty()) {
      id_ok = parse_vid_pid_from_uevent(sysdev + "/uevent", found_vid, found_pid);
      // Interface dirs may need parent
      if (!id_ok) {
        auto pos = sysdev.find_last_of('/');
        if (pos != std::string::npos) {
          id_ok = parse_vid_pid_from_uevent(sysdev.substr(0, pos) + "/uevent", found_vid, found_pid);
        }
      }
    }
    if (!id_ok || found_vid != vid) {
      ::close(fd);
      continue;
    }

    enumerated_node node;
    node.path = path;
    node.bus_info = reinterpret_cast<const char*>(cap.bus_info);
    // Strip interface suffix (e.g. .../2-4/2-4:1.2 -> .../2-4) to group channels per physical USB device.
    node.usb_device_dir = sysdev;
    {
      auto pos = node.usb_device_dir.find_last_of('/');
      if (pos != std::string::npos &&
          node.usb_device_dir.find(':', pos) != std::string::npos) {
        node.usb_device_dir = node.usb_device_dir.substr(0, pos);
      }
    }
    node.card = reinterpret_cast<const char*>(cap.card);
    node.vid = found_vid;
    node.pid = found_pid;
    node.serial = find_serial_walking_up(sysdev);

    v4l2_format fmt{};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(fd, VIDIOC_G_FMT, &fmt) == 0) {
      node.width = static_cast<int>(fmt.fmt.pix.width);
      node.height = static_cast<int>(fmt.fmt.pix.height);
      node.pixelformat = fmt.fmt.pix.pixelformat;
    }
    ::close(fd);
    out.push_back(std::move(node));
  }
  ::closedir(dir);
  return out;
}

uvc_capture::~uvc_capture() { close(); }

void uvc_capture::close() {
  stop();
  for (auto& m : maps_) {
    if (m.start && m.length) ::munmap(m.start, m.length);
  }
  maps_.clear();
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  width_ = height_ = bytes_per_line_ = 0;
}

void uvc_capture::open_node(const std::string& path, int width, int height, std::uint32_t fourcc,
                             int fps) {
  close();
  fd_ = ::open(path.c_str(), O_RDWR | O_NONBLOCK);
  if (fd_ < 0) {
    if (errno == EBUSY) throw exception(error::busy, "stereo node busy: " + path);
    throw exception(error::io, "open " + path + ": " + std::strerror(errno));
  }

  v4l2_capability cap{};
  if (xioctl(fd_, VIDIOC_QUERYCAP, &cap) < 0) {
    close();
    throw exception(error::io, "VIDIOC_QUERYCAP failed");
  }

  v4l2_format fmt{};
  fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  fmt.fmt.pix.width = static_cast<std::uint32_t>(width);
  fmt.fmt.pix.height = static_cast<std::uint32_t>(height);
  fmt.fmt.pix.pixelformat = fourcc;
  fmt.fmt.pix.field = V4L2_FIELD_NONE;
  if (xioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) {
    const int err = errno;
    close();
    if (err == EBUSY) throw exception(error::busy, "video node busy: " + path);
    throw exception(error::io, "VIDIOC_S_FMT failed");
  }
  width_ = static_cast<int>(fmt.fmt.pix.width);
  height_ = static_cast<int>(fmt.fmt.pix.height);
  if (fmt.fmt.pix.pixelformat != fourcc || width_ <= 0 || height_ <= 0) {
    close();
    throw exception(error::io, "Unsupported negotiated V4L2 format");
  }
  bytes_per_line_ = width_ * (fourcc == V4L2_PIX_FMT_YUYV ? 2 : 1);
  source_pitch_ = fmt.fmt.pix.bytesperline ? fmt.fmt.pix.bytesperline : bytes_per_line_;

  if (fps > 0) {
    v4l2_streamparm parm{};
    parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    parm.parm.capture.timeperframe.numerator = 1;
    parm.parm.capture.timeperframe.denominator = static_cast<std::uint32_t>(fps);
    xioctl(fd_, VIDIOC_S_PARM, &parm);  // best-effort
  }

  v4l2_requestbuffers req{};
  req.count = k_buffer_count;
  req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  req.memory = V4L2_MEMORY_MMAP;
  if (xioctl(fd_, VIDIOC_REQBUFS, &req) < 0 || req.count < 2) {
    close();
    throw exception(error::io, "VIDIOC_REQBUFS failed");
  }

  maps_.resize(req.count);
  for (unsigned i = 0; i < req.count; ++i) {
    v4l2_buffer buf{};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = i;
    if (xioctl(fd_, VIDIOC_QUERYBUF, &buf) < 0) {
      close();
      throw exception(error::io, "VIDIOC_QUERYBUF failed");
    }
    maps_[i].length = buf.length;
    maps_[i].start = ::mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, buf.m.offset);
    if (maps_[i].start == MAP_FAILED) {
      maps_[i].start = nullptr;
      close();
      throw exception(error::io, "mmap failed");
    }
  }
}

void uvc_capture::start() {
  if (fd_ < 0) throw exception(error::invalid_argument, "capture not open");
  if (streaming_.load()) return;
  for (unsigned i = 0; i < maps_.size(); ++i) {
    v4l2_buffer buf{};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = i;
    if (xioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
      throw exception(error::io, "VIDIOC_QBUF failed");
    }
  }
  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (xioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
    throw exception(error::io, "VIDIOC_STREAMON failed");
  }
  streaming_.store(true);
}

void uvc_capture::stop() {
  if (fd_ < 0 || !streaming_.exchange(false)) return;
  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  xioctl(fd_, VIDIOC_STREAMOFF, &type);
}

void uvc_capture::dequeue(std::vector<std::uint8_t>& plane, double& timestamp_s,
                           std::uint64_t& frame_number) {
  if (!streaming_.load()) throw exception(error::invalid_argument, "not streaming");

  v4l2_buffer buf{};
  buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  buf.memory = V4L2_MEMORY_MMAP;

  // Wait up to ~2s for a frame, aborting immediately (<=10ms) if stop() is called.
  bool got_frame = false;
  for (int attempt = 0; attempt < 200; ++attempt) {
    if (!streaming_.load()) throw exception(error::io, "stream stopped");
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(fd_, &fds);
    timeval tv{};
    tv.tv_sec = 0;
    tv.tv_usec = 10000;
    int r = ::select(fd_ + 1, &fds, nullptr, nullptr, &tv);
    if (!streaming_.load()) throw exception(error::io, "stream stopped");
    if (r < 0) {
      if (errno == EINTR) continue;
      throw exception(error::io, "select failed");
    }
    if (r == 0) continue;
    if (xioctl(fd_, VIDIOC_DQBUF, &buf) == 0) {
      got_frame = true;
      break;
    }
    if (errno == EAGAIN) continue;
    throw exception(error::io, "VIDIOC_DQBUF failed");
  }
  if (!got_frame) throw exception(error::io, "V4L2 dequeue timed out");
  if (buf.index >= maps_.size()) throw exception(error::io, "bad buffer index");

  const auto& m = maps_[buf.index];
  const std::size_t row_bytes = static_cast<std::size_t>(stride());
  const std::size_t need = static_cast<std::size_t>(height_) * row_bytes;
  plane.resize(need);
  const auto* src = static_cast<const std::uint8_t*>(m.start);
  const auto available = std::min<std::size_t>(m.length, buf.bytesused);
  const bool valid = !(buf.flags & V4L2_BUF_FLAG_ERROR) &&
                     pack_rows(plane.data(), plane.size(), src, available,
                               row_bytes, source_pitch_, height_);

  timestamp_s = buf.timestamp.tv_sec + buf.timestamp.tv_usec * 1e-6;
  frame_number = buf.sequence;

  if (xioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
    throw exception(error::io, "VIDIOC_QBUF requeue failed");
  }
  if (!valid) throw exception(error::io, "Invalid or incomplete V4L2 frame");
}

void uvc_capture::set_auto_exposure(bool enable) {
  if (fd_ < 0) throw exception(error::invalid_argument, "capture not open");
  v4l2_control ctrl{};
  ctrl.id = V4L2_CID_EXPOSURE_AUTO;
  ctrl.value = enable ? V4L2_EXPOSURE_APERTURE_PRIORITY : V4L2_EXPOSURE_MANUAL;
  if (xioctl(fd_, VIDIOC_S_CTRL, &ctrl) < 0) {
    throw exception(error::io, std::string("V4L2_CID_EXPOSURE_AUTO unsupported/failed: ") +
                                   std::strerror(errno));
  }
}

}  // namespace detail
}  // namespace wwc
