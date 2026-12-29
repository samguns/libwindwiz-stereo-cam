// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

namespace wwc {

const char* to_string(error e) noexcept {
  switch (e) {
    case error::ok:
      return "ok";
    case error::not_found:
      return "not_found";
    case error::ambiguous:
      return "ambiguous";
    case error::usb_too_slow:
      return "usb_too_slow";
    case error::busy:
      return "busy";
    case error::io:
      return "io";
    case error::profile_mismatch:
      return "profile_mismatch";
    case error::invalid_argument:
      return "invalid_argument";
  }
  return "unknown";
}

exception::exception(error e, const std::string& detail)
    : std::runtime_error(std::string(to_string(e)) + ": " + detail), code_(e) {}

}  // namespace wwc
