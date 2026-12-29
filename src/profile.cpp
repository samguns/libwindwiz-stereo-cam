// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace wwc {
namespace {

struct jval;

using jobject = std::vector<std::pair<std::string, jval>>;
using jarray = std::vector<jval>;

struct jval {
  enum class kind { nil, boolean, number, string, array, object };
  kind k = kind::nil;
  bool b = false;
  double n = 0;
  std::string s;
  jarray a;
  jobject o;
};

class json_parser {
 public:
  explicit json_parser(std::string text) : text_(std::move(text)) {}

  jval parse() {
    skip();
    jval v = parse_value();
    skip();
    if (i_ != text_.size()) fail("trailing data");
    return v;
  }

 private:
  std::string text_;
  std::size_t i_ = 0;

  [[noreturn]] void fail(const char* msg) const {
    throw exception(error::profile_mismatch, std::string("profile json: ") + msg);
  }

  void skip() {
    while (i_ < text_.size() && std::isspace(static_cast<unsigned char>(text_[i_]))) ++i_;
  }

  char peek() {
    skip();
    if (i_ >= text_.size()) fail("unexpected end");
    return text_[i_];
  }

  char get() {
    char c = peek();
    ++i_;
    return c;
  }

  bool match(char c) {
    skip();
    if (i_ < text_.size() && text_[i_] == c) {
      ++i_;
      return true;
    }
    return false;
  }

  jval parse_value() {
    char c = peek();
    if (c == '{') return parse_object();
    if (c == '[') return parse_array();
    if (c == '"') return parse_string();
    if (c == 't' || c == 'f') return parse_bool();
    if (c == 'n') return parse_null();
    if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) return parse_number();
    fail("invalid value");
  }

  jval parse_null() {
    if (text_.compare(i_, 4, "null") != 0) fail("expected null");
    i_ += 4;
    return {};
  }

  jval parse_bool() {
    jval v;
    v.k = jval::kind::boolean;
    if (text_.compare(i_, 4, "true") == 0) {
      i_ += 4;
      v.b = true;
      return v;
    }
    if (text_.compare(i_, 5, "false") == 0) {
      i_ += 5;
      v.b = false;
      return v;
    }
    fail("expected bool");
  }

  jval parse_number() {
    const std::size_t start = i_;
    if (match('-')) {
    }
    if (i_ >= text_.size() || !std::isdigit(static_cast<unsigned char>(text_[i_]))) fail("bad number");
    if (text_[i_] == '0') {
      ++i_;
    } else {
      while (i_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[i_]))) ++i_;
    }
    if (i_ < text_.size() && text_[i_] == '.') {
      ++i_;
      if (i_ >= text_.size() || !std::isdigit(static_cast<unsigned char>(text_[i_]))) fail("bad fraction");
      while (i_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[i_]))) ++i_;
    }
    if (i_ < text_.size() && (text_[i_] == 'e' || text_[i_] == 'E')) {
      ++i_;
      if (i_ < text_.size() && (text_[i_] == '+' || text_[i_] == '-')) ++i_;
      if (i_ >= text_.size() || !std::isdigit(static_cast<unsigned char>(text_[i_]))) fail("bad exponent");
      while (i_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[i_]))) ++i_;
    }
    jval v;
    v.k = jval::kind::number;
    v.n = std::stod(text_.substr(start, i_ - start));
    return v;
  }

  jval parse_string() {
    if (get() != '"') fail("expected string");
    std::string out;
    while (i_ < text_.size()) {
      char c = text_[i_++];
      if (c == '"') {
        jval v;
        v.k = jval::kind::string;
        v.s = std::move(out);
        return v;
      }
      if (c == '\\') {
        if (i_ >= text_.size()) fail("bad escape");
        char e = text_[i_++];
        switch (e) {
          case '"':
          case '\\':
          case '/':
            out.push_back(e);
            break;
          case 'b':
            out.push_back('\b');
            break;
          case 'f':
            out.push_back('\f');
            break;
          case 'n':
            out.push_back('\n');
            break;
          case 'r':
            out.push_back('\r');
            break;
          case 't':
            out.push_back('\t');
            break;
          case 'u':
            if (i_ + 4 > text_.size()) fail("bad unicode escape");
            i_ += 4;  // profile does not need unicode content
            out.push_back('?');
            break;
          default:
            fail("bad escape");
        }
      } else {
        out.push_back(c);
      }
    }
    fail("unterminated string");
  }

  jval parse_array() {
    if (get() != '[') fail("expected array");
    jval v;
    v.k = jval::kind::array;
    skip();
    if (match(']')) return v;
    for (;;) {
      v.a.push_back(parse_value());
      if (match(']')) return v;
      if (!match(',')) fail("expected comma");
    }
  }

  jval parse_object() {
    if (get() != '{') fail("expected object");
    jval v;
    v.k = jval::kind::object;
    skip();
    if (match('}')) return v;
    for (;;) {
      jval key = parse_string();
      if (!match(':')) fail("expected colon");
      v.o.emplace_back(std::move(key.s), parse_value());
      if (match('}')) return v;
      if (!match(',')) fail("expected comma");
    }
  }
};

const jval* obj_get(const jval& o, const char* key) {
  if (o.k != jval::kind::object) return nullptr;
  for (const auto& kv : o.o) {
    if (kv.first == key) return &kv.second;
  }
  return nullptr;
}

std::string require_string(const jval& o, const char* key) {
  const jval* v = obj_get(o, key);
  if (!v || v->k != jval::kind::string) {
    throw exception(error::profile_mismatch, std::string("profile missing string ") + key);
  }
  return v->s;
}

int require_int(const jval& o, const char* key) {
  const jval* v = obj_get(o, key);
  if (!v || v->k != jval::kind::number) {
    throw exception(error::profile_mismatch, std::string("profile missing number ") + key);
  }
  return static_cast<int>(v->n);
}

std::vector<double> require_number_array(const jval& o, const char* key) {
  const jval* v = obj_get(o, key);
  if (!v || v->k != jval::kind::array) {
    throw exception(error::profile_mismatch, std::string("profile missing array ") + key);
  }
  std::vector<double> out;
  out.reserve(v->a.size());
  for (const auto& e : v->a) {
    if (e.k != jval::kind::number) {
      throw exception(error::profile_mismatch, std::string("profile non-number in ") + key);
    }
    out.push_back(e.n);
  }
  return out;
}

eye_calibration parse_eye(const jval& eye) {
  if (eye.k != jval::kind::object) {
    throw exception(error::profile_mismatch, "eye calibration not an object");
  }
  eye_calibration out;
  out.distortion_model = require_string(eye, "distortion_model");
  out.K = require_number_array(eye, "K");
  out.D = require_number_array(eye, "D");
  out.R = require_number_array(eye, "R");
  out.P = require_number_array(eye, "P");
  if (out.K.size() != 9 || out.R.size() != 9 || out.P.size() != 12 || out.D.empty()) {
    throw exception(error::profile_mismatch, "eye calibration arrays incomplete");
  }
  return out;
}

}  // namespace

calibration_view load_calibration_file(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw exception(error::invalid_argument, "cannot open profile: " + path);
  std::ostringstream ss;
  ss << in.rdbuf();
  jval root = json_parser(ss.str()).parse();
  if (root.k != jval::kind::object) {
    throw exception(error::profile_mismatch, "profile root must be an object");
  }

  calibration_view view;
  view.device_serial = require_string(root, "device_serial");
  if (const jval* usb_s = obj_get(root, "usb_serial")) {
    if (usb_s->k != jval::kind::string) {
      throw exception(error::profile_mismatch, "profile usb_serial must be a string");
    }
    view.usb_serial = usb_s->s;
  }
  view.width = require_int(root, "width");
  view.height = require_int(root, "height");
  if (view.device_serial.empty() || view.width <= 0 || view.height <= 0) {
    throw exception(error::profile_mismatch, "profile identity/size invalid");
  }

  const jval* eyes = obj_get(root, "eyes");
  if (!eyes || eyes->k != jval::kind::array || eyes->a.size() < 2) {
    throw exception(error::profile_mismatch, "profile needs two eyes");
  }
  view.eyes.push_back(parse_eye(eyes->a[0]));
  view.eyes.push_back(parse_eye(eyes->a[1]));

  if (const jval* rgb_j = obj_get(root, "rgb")) {
    if (rgb_j->k != jval::kind::object) {
      throw exception(error::profile_mismatch, "profile rgb must be an object");
    }
    rgb_calibration rc;
    rc.width = require_int(*rgb_j, "width");
    rc.height = require_int(*rgb_j, "height");
    if (const jval* dm = obj_get(*rgb_j, "distortion_model")) {
      if (dm->k != jval::kind::string) {
        throw exception(error::profile_mismatch, "profile rgb.distortion_model must be a string");
      }
      rc.distortion_model = dm->s;
    }
    rc.K = require_number_array(*rgb_j, "K");
    rc.D = require_number_array(*rgb_j, "D");
    rc.T_rgb_cam0 = require_number_array(*rgb_j, "T_rgb_cam0");
    if (rc.width <= 0 || rc.height <= 0 || rc.K.size() != 9 || rc.D.size() < 4 ||
        rc.T_rgb_cam0.size() != 16) {
      throw exception(error::profile_mismatch, "profile rgb calibration fields incomplete");
    }
    view.has_rgb = true;
    view.rgb = std::move(rc);
  }

  if (const jval* imu_j = obj_get(root, "T_cam0_imu")) {
    if (imu_j->k != jval::kind::array) {
      throw exception(error::profile_mismatch, "profile T_cam0_imu must be an array");
    }
    view.T_cam0_imu = require_number_array(root, "T_cam0_imu");
    if (view.T_cam0_imu.size() != 16) {
      throw exception(error::profile_mismatch, "profile T_cam0_imu must contain 16 values");
    }
    for (double value : view.T_cam0_imu) {
      if (!std::isfinite(value)) {
        throw exception(error::profile_mismatch, "profile T_cam0_imu contains a non-finite value");
      }
    }
    view.has_imu_extrinsic = true;
  }

  if (const jval* shift_j = obj_get(root, "timeshift_cam_imu")) {
    if (shift_j->k != jval::kind::object) {
      throw exception(error::profile_mismatch, "profile timeshift_cam_imu must be an object");
    }
    const char* keys[3] = {"cam0", "cam1", "cam2"};
    for (int i = 0; i < 3; ++i) {
      const jval* value = obj_get(*shift_j, keys[i]);
      if (!value) continue;
      if (value->k != jval::kind::number || !std::isfinite(value->n)) {
        throw exception(error::profile_mismatch,
                        std::string("profile timeshift_cam_imu.") + keys[i] + " must be a finite number");
      }
      view.has_timeshift_cam_imu[i] = true;
      view.timeshift_cam_imu[i] = value->n;
    }
  }
  return view;
}

void write_json_string(std::ostream& out, const std::string& s) {
  out << '"';
  for (unsigned char c : s) {
    if (c == '"' || c == '\\') {
      out << '\\' << static_cast<char>(c);
    } else if (c < 0x20) {
      char buf[8];
      std::snprintf(buf, sizeof(buf), "\\u%04x", c);
      out << buf;
    } else {
      out << static_cast<char>(c);
    }
  }
  out << '"';
}

void write_json_value(std::ostream& out, const jval& value, int indent) {
  const std::string pad(static_cast<std::size_t>(indent), ' ');
  const std::string child_pad(static_cast<std::size_t>(indent + 2), ' ');
  switch (value.k) {
    case jval::kind::nil:
      out << "null";
      break;
    case jval::kind::boolean:
      out << (value.b ? "true" : "false");
      break;
    case jval::kind::number:
      out.precision(17);
      out << value.n;
      break;
    case jval::kind::string:
      write_json_string(out, value.s);
      break;
    case jval::kind::array:
      if (value.a.empty()) {
        out << "[]";
        break;
      }
      out << "[";
      for (std::size_t i = 0; i < value.a.size(); ++i) {
        if (i > 0) out << ", ";
        write_json_value(out, value.a[i], indent);
      }
      out << "]";
      break;
    case jval::kind::object:
      if (value.o.empty()) {
        out << "{}";
        break;
      }
      out << "{\n";
      for (std::size_t i = 0; i < value.o.size(); ++i) {
        out << child_pad;
        write_json_string(out, value.o[i].first);
        out << ": ";
        write_json_value(out, value.o[i].second, indent + 2);
        if (i + 1 < value.o.size()) out << ",";
        out << "\n";
      }
      out << pad << "}";
      break;
  }
}

bool is_written_profile_key(const std::string& key) {
  return key == "device_serial" || key == "usb_serial" || key == "width" || key == "height" ||
         key == "eyes" || key == "rgb" || key == "T_cam0_imu" || key == "timeshift_cam_imu";
}

// Fields in an existing profile that this library does not write, such as T_base_camera.
jobject preserved_profile_fields(const std::string& path) {
  std::ifstream in(path);
  if (!in) return {};
  std::ostringstream ss;
  ss << in.rdbuf();
  try {
    jval root = json_parser(ss.str()).parse();
    if (root.k != jval::kind::object) return {};
    jobject kept;
    for (const auto& kv : root.o) {
      if (!is_written_profile_key(kv.first)) kept.push_back(kv);
    }
    return kept;
  } catch (const exception&) {
    return {};
  }
}

bool save_calibration_file(const std::string& path, const calibration_view& cal) {
  if (path.empty() || cal.eyes.size() < 2 || cal.width <= 0 || cal.height <= 0) return false;
  const jobject preserved = preserved_profile_fields(path);
  std::ostringstream out;

  auto write_str = [&](const std::string& s) {
    out << '"';
    for (char c : s) {
      if (c == '"' || c == '\\') out << '\\';
      out << c;
    }
    out << '"';
  };
  auto write_arr = [&](const std::vector<double>& v) {
    out << '[';
    out.precision(17);
    for (std::size_t i = 0; i < v.size(); ++i) {
      if (i > 0) out << ", ";
      out << v[i];
    }
    out << ']';
  };

  out << "{\n";
  out << "  \"device_serial\": "; write_str(cal.device_serial); out << ",\n";
  if (!cal.usb_serial.empty()) {
    out << "  \"usb_serial\": "; write_str(cal.usb_serial); out << ",\n";
  }
  out << "  \"width\": " << cal.width << ",\n";
  out << "  \"height\": " << cal.height << ",\n";
  out << "  \"eyes\": [\n";
  for (std::size_t e = 0; e < 2; ++e) {
    const auto& eye = cal.eyes[e];
    out << "    {\n";
    out << "      \"distortion_model\": "; write_str(eye.distortion_model); out << ",\n";
    out << "      \"K\": "; write_arr(eye.K); out << ",\n";
    out << "      \"D\": "; write_arr(eye.D); out << ",\n";
    out << "      \"R\": "; write_arr(eye.R); out << ",\n";
    out << "      \"P\": "; write_arr(eye.P); out << "\n";
    out << "    }" << (e == 0 ? "," : "") << "\n";
  }
  out << "  ]";
  if (cal.has_rgb && cal.rgb.width > 0 && cal.rgb.height > 0 &&
      cal.rgb.K.size() == 9 && cal.rgb.D.size() >= 4 && cal.rgb.T_rgb_cam0.size() == 16) {
    out << ",\n  \"rgb\": {\n";
    out << "    \"width\": " << cal.rgb.width << ",\n";
    out << "    \"height\": " << cal.rgb.height << ",\n";
    out << "    \"distortion_model\": "; write_str(cal.rgb.distortion_model); out << ",\n";
    out << "    \"K\": "; write_arr(cal.rgb.K); out << ",\n";
    out << "    \"D\": "; write_arr(cal.rgb.D); out << ",\n";
    out << "    \"T_rgb_cam0\": "; write_arr(cal.rgb.T_rgb_cam0); out << "\n";
    out << "  }";
  }
  // Transform from the IMU frame to the unrectified left stereo camera (cam0).
  if (cal.has_imu_extrinsic && cal.T_cam0_imu.size() == 16) {
    out << ",\n  \"T_cam0_imu\": "; write_arr(cal.T_cam0_imu);
  }
  // Timestamp offset between each camera and the IMU, in seconds: t_imu - t_cam.
  if (cal.has_timeshift_cam_imu[0] || cal.has_timeshift_cam_imu[1] || cal.has_timeshift_cam_imu[2]) {
    const char* keys[3] = {"cam0", "cam1", "cam2"};
    out << ",\n  \"timeshift_cam_imu\": {";
    out.precision(17);
    bool first = true;
    for (int i = 0; i < 3; ++i) {
      if (!cal.has_timeshift_cam_imu[i]) continue;
      if (!first) out << ",";
      out << "\n    \"" << keys[i] << "\": " << cal.timeshift_cam_imu[i];
      first = false;
    }
    out << "\n  }";
  }
  for (const auto& kv : preserved) {
    out << ",\n  ";
    write_json_string(out, kv.first);
    out << ": ";
    write_json_value(out, kv.second, 2);
  }
  out << "\n}\n";
  if (!out) return false;

  const std::string temporary = path + ".tmp";
  {
    std::ofstream file(temporary, std::ios::trunc);
    if (!file) return false;
    file << out.str();
    file.flush();
    if (!file) {
      file.close();
      std::error_code ignored;
      std::filesystem::remove(temporary, ignored);
      return false;
    }
  }
  std::error_code ec;
  std::filesystem::rename(temporary, path, ec);
  if (ec) {
    std::error_code ignored;
    std::filesystem::remove(temporary, ignored);
    return false;
  }
  return true;
}

void require_profile_serial(const calibration_view& profile, const std::string& device_serial) {
  if (device_serial.empty()) {
    throw exception(error::profile_mismatch, "device serial unavailable for profile match");
  }
  if (profile.device_serial == device_serial) return;
  if (!profile.usb_serial.empty() && profile.usb_serial == device_serial) return;
  throw exception(error::profile_mismatch,
                  "profile serial '" + profile.device_serial + "' != device '" + device_serial + "'");
}

}  // namespace wwc
