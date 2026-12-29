// SPDX-License-Identifier: Apache-2.0

#include "session_io.hpp"

#include <cstring>

namespace wwc_viewer {

namespace {

constexpr char k_magic[8] = {'W', 'W', 'C', 'S', 'E', 'S', 'S', '1'};
constexpr std::uint32_t k_version = 1;

struct file_header {
  char magic[8];
  std::uint32_t version;
  std::uint32_t reserved;
};

struct record_header {
  std::uint32_t type;
  std::uint32_t width;
  std::uint32_t height;
  std::uint32_t payload_bytes;
  std::uint64_t timestamp_ns;
  std::uint64_t sequence;
};

static_assert(sizeof(file_header) == 16, "file_header size");
static_assert(sizeof(record_header) == 32, "record_header size");
static_assert(sizeof(session_imu_payload) == 48, "session_imu_payload size");

}  // namespace

bool session_recorder::open(const std::string& path) {
  std::lock_guard<std::mutex> lk(mu_);
  if (file_.is_open()) file_.close();
  count_ = 0;
  bytes_ = 0;
  path_.clear();

  file_.open(path, std::ios::binary | std::ios::trunc);
  if (!file_) return false;

  file_header hdr{};
  std::memcpy(hdr.magic, k_magic, sizeof(k_magic));
  hdr.version = k_version;
  hdr.reserved = 0;
  file_.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
  if (!file_.good()) {
    file_.close();
    return false;
  }
  bytes_ = sizeof(hdr);
  path_ = path;
  return true;
}

void session_recorder::close() {
  std::lock_guard<std::mutex> lk(mu_);
  if (file_.is_open()) {
    file_.flush();
    file_.close();
  }
}

bool session_recorder::is_open() const noexcept {
  std::lock_guard<std::mutex> lk(mu_);
  return file_.is_open();
}

bool session_recorder::write_record_locked(session_record_type type,
                                           std::uint64_t timestamp_ns,
                                           std::uint64_t sequence,
                                           std::uint32_t width,
                                           std::uint32_t height,
                                           const void* data,
                                           std::uint32_t bytes) {
  if (!file_.is_open() || (bytes > 0 && !data)) return false;
  record_header rh{};
  rh.type = static_cast<std::uint32_t>(type);
  rh.width = width;
  rh.height = height;
  rh.payload_bytes = bytes;
  rh.timestamp_ns = timestamp_ns;
  rh.sequence = sequence;
  file_.write(reinterpret_cast<const char*>(&rh), sizeof(rh));
  if (bytes > 0) {
    file_.write(reinterpret_cast<const char*>(data), static_cast<std::streamsize>(bytes));
  }
  if (!file_.good()) return false;
  ++count_;
  bytes_ += sizeof(rh) + bytes;
  return true;
}

bool session_recorder::write_stereo(std::uint64_t timestamp_ns, std::uint64_t sequence,
                                    int width, int height,
                                    const std::uint8_t* mono8, std::size_t bytes) {
  std::lock_guard<std::mutex> lk(mu_);
  return write_record_locked(session_record_type::stereo, timestamp_ns, sequence,
                             static_cast<std::uint32_t>(width),
                             static_cast<std::uint32_t>(height),
                             mono8, static_cast<std::uint32_t>(bytes));
}

bool session_recorder::write_rgb(std::uint64_t timestamp_ns, std::uint64_t sequence,
                                 int width, int height,
                                 const std::uint8_t* rgb24, std::size_t bytes) {
  std::lock_guard<std::mutex> lk(mu_);
  return write_record_locked(session_record_type::rgb, timestamp_ns, sequence,
                             static_cast<std::uint32_t>(width),
                             static_cast<std::uint32_t>(height),
                             rgb24, static_cast<std::uint32_t>(bytes));
}

bool session_recorder::write_imu(std::uint64_t timestamp_ns, std::uint64_t sequence,
                                 const std::array<double, 3>& accel_mps2,
                                 const std::array<double, 3>& gyro_rads) {
  session_imu_payload p{};
  for (int i = 0; i < 3; ++i) {
    p.accel_mps2[i] = accel_mps2[static_cast<std::size_t>(i)];
    p.gyro_rads[i] = gyro_rads[static_cast<std::size_t>(i)];
  }
  std::lock_guard<std::mutex> lk(mu_);
  return write_record_locked(session_record_type::imu, timestamp_ns, sequence,
                             0, 0, &p, sizeof(p));
}

std::uint64_t session_recorder::record_count() const noexcept {
  std::lock_guard<std::mutex> lk(mu_);
  return count_;
}

std::uint64_t session_recorder::bytes_written() const noexcept {
  std::lock_guard<std::mutex> lk(mu_);
  return bytes_;
}

std::string session_recorder::path() const {
  std::lock_guard<std::mutex> lk(mu_);
  return path_;
}

bool session_player::open(const std::string& path) {
  close();
  file_.open(path, std::ios::binary);
  if (!file_) return false;

  file_header hdr{};
  file_.read(reinterpret_cast<char*>(&hdr), sizeof(hdr));
  if (!file_ || std::memcmp(hdr.magic, k_magic, sizeof(k_magic)) != 0 ||
      hdr.version != k_version) {
    close();
    return false;
  }

  // Build offset index for O(1) random-access seeking
  while (true) {
    const auto pos = file_.tellg();
    if (pos < 0) break;
    record_header rh{};
    file_.read(reinterpret_cast<char*>(&rh), sizeof(rh));
    if (file_.gcount() != static_cast<std::streamsize>(sizeof(rh))) break;
    if (rh.type < 1 || rh.type > 3 || rh.payload_bytes > 64u * 1024u * 1024u) {
      close();
      return false;
    }
    const std::uint64_t payload_off =
        static_cast<std::uint64_t>(pos) + sizeof(rh);
    file_.seekg(static_cast<std::streamoff>(rh.payload_bytes), std::ios::cur);
    if (!file_) break;

    index_entry e;
    e.file_offset = payload_off;
    e.timestamp_ns = rh.timestamp_ns;
    e.sequence = rh.sequence;
    e.type = static_cast<session_record_type>(rh.type);
    e.width = rh.width;
    e.height = rh.height;
    e.payload_bytes = rh.payload_bytes;
    index_.push_back(e);
  }

  if (index_.empty()) {
    close();
    return false;
  }
  file_.clear();
  path_ = path;
  return true;
}

void session_player::close() {
  if (file_.is_open()) file_.close();
  index_.clear();
  path_.clear();
}

double session_player::duration_sec() const noexcept {
  if (index_.size() < 2u) return 0.0;
  const std::uint64_t t0 = index_.front().timestamp_ns;
  const std::uint64_t t1 = index_.back().timestamp_ns;
  if (t1 <= t0) return 0.0;
  return static_cast<double>(t1 - t0) * 1e-9;
}

bool session_player::read_record(std::size_t idx, session_record& out) {
  if (!file_.is_open() || idx >= index_.size()) return false;
  const auto& e = index_[idx];
  file_.clear();
  file_.seekg(static_cast<std::streamoff>(e.file_offset), std::ios::beg);
  if (!file_) return false;

  out.type = e.type;
  out.timestamp_ns = e.timestamp_ns;
  out.sequence = e.sequence;
  out.width = e.width;
  out.height = e.height;
  out.payload.clear();
  out.imu = session_imu_payload{};

  if (e.type == session_record_type::imu) {
    if (e.payload_bytes != sizeof(session_imu_payload)) return false;
    file_.read(reinterpret_cast<char*>(&out.imu), sizeof(session_imu_payload));
    return file_.good();
  }
  out.payload.resize(e.payload_bytes);
  if (e.payload_bytes > 0) {
    file_.read(reinterpret_cast<char*>(out.payload.data()),
               static_cast<std::streamsize>(e.payload_bytes));
    return file_.good();
  }
  return true;
}

}  // namespace wwc_viewer
