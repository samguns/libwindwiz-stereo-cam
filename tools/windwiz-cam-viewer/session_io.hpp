// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

namespace wwc_viewer {

enum class session_record_type : std::uint32_t {
  stereo = 1,
  rgb = 2,
  imu = 3,
};

struct session_imu_payload {
  double accel_mps2[3] = {0.0, 0.0, 0.0};
  double gyro_rads[3] = {0.0, 0.0, 0.0};
};

struct session_record {
  session_record_type type = session_record_type::stereo;
  std::uint64_t timestamp_ns = 0;
  std::uint64_t sequence = 0;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::vector<std::uint8_t> payload;  // mono8 for stereo, rgb24 for rgb
  session_imu_payload imu{};          // populated when type == imu
};

// Thread-safe binary writer for compact native .wwc session recordings.
class session_recorder {
 public:
  session_recorder() = default;
  ~session_recorder() { close(); }

  bool open(const std::string& path);
  void close();
  bool is_open() const noexcept;

  bool write_stereo(std::uint64_t timestamp_ns, std::uint64_t sequence,
                    int width, int height, const std::uint8_t* mono8, std::size_t bytes);
  bool write_rgb(std::uint64_t timestamp_ns, std::uint64_t sequence,
                 int width, int height, const std::uint8_t* rgb24, std::size_t bytes);
  bool write_imu(std::uint64_t timestamp_ns, std::uint64_t sequence,
                 const std::array<double, 3>& accel_mps2,
                 const std::array<double, 3>& gyro_rads);

  std::uint64_t record_count() const noexcept;
  std::uint64_t bytes_written() const noexcept;
  std::string path() const;

 private:
  bool write_record_locked(session_record_type type, std::uint64_t timestamp_ns,
                           std::uint64_t sequence, std::uint32_t width, std::uint32_t height,
                           const void* data, std::uint32_t bytes);

  mutable std::mutex mu_;
  std::ofstream file_;
  std::string path_;
  std::uint64_t count_ = 0;
  std::uint64_t bytes_ = 0;
};

// Indexed binary reader for .wwc session recordings with O(1) random-access seeking.
class session_player {
 public:
  session_player() = default;
  ~session_player() { close(); }

  bool open(const std::string& path);
  void close();
  bool is_open() const noexcept { return file_.is_open() && !index_.empty(); }

  std::size_t record_count() const noexcept { return index_.size(); }
  double duration_sec() const noexcept;
  std::uint64_t start_timestamp_ns() const noexcept {
    return index_.empty() ? 0 : index_.front().timestamp_ns;
  }
  std::uint64_t record_timestamp_ns(std::size_t idx) const noexcept {
    return (idx < index_.size()) ? index_[idx].timestamp_ns : 0;
  }
  const std::string& path() const noexcept { return path_; }

  bool read_record(std::size_t idx, session_record& out);

 private:
  struct index_entry {
    std::uint64_t file_offset = 0;
    std::uint64_t timestamp_ns = 0;
    std::uint64_t sequence = 0;
    session_record_type type = session_record_type::stereo;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::uint32_t payload_bytes = 0;
  };

  std::ifstream file_;
  std::string path_;
  std::vector<index_entry> index_;
};

}  // namespace wwc_viewer
