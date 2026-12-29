// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#define CHECK(cond)                                                          \
  do {                                                                       \
    if (!(cond)) {                                                           \
      std::cerr << "FAIL [" << __LINE__ << "]: " << #cond << std::endl;      \
      std::exit(1);                                                          \
    }                                                                        \
  } while (0)

static std::string write_temp(const std::string& name, const std::string& body) {
  const std::string path = "./" + name;
  std::ofstream out(path);
  out << body;
  return path;
}

static const char* k_good = R"json({
  "device_serial": "ABC123",
  "width": 640,
  "height": 400,
  "eyes": [
    {
      "distortion_model": "plumb_bob",
      "K": [1,0,0, 0,1,0, 0,0,1],
      "D": [0,0,0,0,0],
      "R": [1,0,0, 0,1,0, 0,0,1],
      "P": [1,0,0,0, 0,1,0,0, 0,0,1,0]
    },
    {
      "distortion_model": "plumb_bob",
      "K": [1,0,0, 0,1,0, 0,0,1],
      "D": [0,0,0,0,0],
      "R": [1,0,0, 0,1,0, 0,0,1],
      "P": [1,0,0,0, 0,1,0,0, 0,0,1,0]
    }
  ]
})json";

int main() {
  {
    auto path = write_temp("wwc_profile_good.json", k_good);
    auto view = wwc::load_calibration_file(path);
    CHECK(view.device_serial == "ABC123");
    CHECK(view.width == 640);
    CHECK(view.height == 400);
    CHECK(view.eyes.size() == 2);
    wwc::require_profile_serial(view, "ABC123");
  }

  {
    auto path = write_temp("wwc_profile_good.json", k_good);
    auto view = wwc::load_calibration_file(path);
    bool threw = false;
    try {
      wwc::require_profile_serial(view, "OTHER");
    } catch (const wwc::exception& e) {
      threw = true;
      CHECK(e.code() == wwc::error::profile_mismatch);
    }
    CHECK(threw);
  }

  {
    auto path = write_temp("wwc_profile_bad.json", R"json({"device_serial":"X"})json");
    bool threw = false;
    try {
      wwc::load_calibration_file(path);
    } catch (const wwc::exception& e) {
      threw = true;
      CHECK(e.code() == wwc::error::profile_mismatch);
    }
    CHECK(threw);
  }

  {
    auto path = write_temp("wwc_profile_one_eye.json", R"json({
      "device_serial": "ABC123",
      "width": 640,
      "height": 400,
      "eyes": [{
        "distortion_model": "plumb_bob",
        "K": [1,0,0,0,1,0,0,0,1],
        "D": [0],
        "R": [1,0,0,0,1,0,0,0,1],
        "P": [1,0,0,0,0,1,0,0,0,0,1,0]
      }]
    })json");
    bool threw = false;
    try {
      wwc::load_calibration_file(path);
    } catch (const wwc::exception& e) {
      threw = true;
      CHECK(e.code() == wwc::error::profile_mismatch);
    }
    CHECK(threw);
  }

  {
    // Ventuno case: factory ROM serial in profile vs generic FTDI iSerial 000000000001
    auto path = write_temp("wwc_profile_ventuno.json", R"json({
      "device_serial": "3500000261990088",
      "width": 640,
      "height": 400,
      "eyes": [
        {"distortion_model":"plumb_bob","K":[1,0,0,0,1,0,0,0,1],"D":[0],"R":[1,0,0,0,1,0,0,0,1],"P":[1,0,0,0,0,1,0,0,0,0,1,0]},
        {"distortion_model":"plumb_bob","K":[1,0,0,0,1,0,0,0,1],"D":[0],"R":[1,0,0,0,1,0,0,0,1],"P":[1,0,0,0,0,1,0,0,0,0,1,0]}
      ]
    })json");
    auto view = wwc::load_calibration_file(path);

    // A generic FTDI iSerial that differs from the profile serial is refused.
    bool threw = false;
    try {
      wwc::require_profile_serial(view, "000000000001");
    } catch (const wwc::exception& e) {
      threw = true;
      CHECK(e.code() == wwc::error::profile_mismatch);
    }
    CHECK(threw);

    for (const char* bad : {"OTHER_SERIAL", ""}) {
      bool bad_threw = false;
      try {
        wwc::require_profile_serial(view, bad);
      } catch (const wwc::exception& e) {
        bad_threw = true;
        CHECK(e.code() == wwc::error::profile_mismatch);
      }
      CHECK(bad_threw);
    }
  }

  {
    // Optional usb_serial field matches the USB serial
    auto path = write_temp("wwc_profile_usb_serial.json", R"json({
      "device_serial": "3500000261990088",
      "usb_serial": "000000000001",
      "width": 640,
      "height": 400,
      "eyes": [
        {"distortion_model":"plumb_bob","K":[1,0,0,0,1,0,0,0,1],"D":[0],"R":[1,0,0,0,1,0,0,0,1],"P":[1,0,0,0,0,1,0,0,0,0,1,0]},
        {"distortion_model":"plumb_bob","K":[1,0,0,0,1,0,0,0,1],"D":[0],"R":[1,0,0,0,1,0,0,0,1],"P":[1,0,0,0,0,1,0,0,0,0,1,0]}
      ]
    })json");
    auto view = wwc::load_calibration_file(path);
    CHECK(view.usb_serial == "000000000001");
    wwc::require_profile_serial(view, "000000000001");
  }

  {
    // Factory ROM product_serial matches even when USB iSerial is generic
    auto path = write_temp("wwc_profile_rom_serial.json", R"json({
      "device_serial": "3500000261990088",
      "width": 640,
      "height": 400,
      "eyes": [
        {"distortion_model":"plumb_bob","K":[1,0,0,0,1,0,0,0,1],"D":[0],"R":[1,0,0,0,1,0,0,0,1],"P":[1,0,0,0,0,1,0,0,0,0,1,0]},
        {"distortion_model":"plumb_bob","K":[1,0,0,0,1,0,0,0,1],"D":[0],"R":[1,0,0,0,1,0,0,0,1],"P":[1,0,0,0,0,1,0,0,0,0,1,0]}
      ]
    })json");
    wwc::device_info info;
    info.serial = "000000000001";
    info.product_serial = "3500000261990088";
    info.usb_speed_mbps = 5000.0;
    info.stereo_node = "/dev/video2";
    wwc::context ctx;
    auto dev = ctx.open(info);
    dev.load_profile(path);
    CHECK(dev.has_calibration());
    CHECK(dev.calibration().device_serial == "3500000261990088");

    info.product_serial = "9999999999999999";
    auto bad_dev = ctx.open(info);
    bool threw = false;
    try {
      bad_dev.load_profile(path);
    } catch (const wwc::exception& e) {
      threw = true;
      CHECK(e.code() == wwc::error::profile_mismatch);
    }
    CHECK(threw);
  }

  {
    // Optional factory RGB calibration block
    auto path = write_temp("wwc_profile_rgb.json", R"json({
      "device_serial": "3500000261990088",
      "width": 640,
      "height": 400,
      "eyes": [
        {"distortion_model":"equidistant","K":[232,0,318,0,232,207,0,0,1],"D":[0,0,0,0],
         "R":[1,0,0,0,1,0,0,0,1],"P":[232,0,318,0,0,232,207,0,0,0,1,0]},
        {"distortion_model":"equidistant","K":[230,0,312,0,230,204,0,0,1],"D":[0,0,0,0],
         "R":[1,0,0,0,1,0,0,0,1],"P":[232,0,318,-18.6,0,232,207,0,0,0,1,0]}
      ],
      "rgb": {
        "width": 1920,
        "height": 1080,
        "distortion_model": "radtan",
        "K": [688.75,0,960.93,0,688.03,518.41,0,0,1],
        "D": [0.05,-0.032,-0.00037,0.000007],
        "T_rgb_cam0": [1,0,0,-0.04, 0,1,0,0, 0,0,1,0, 0,0,0,1]
      }
    })json");
    auto view = wwc::load_calibration_file(path);
    CHECK(view.has_rgb);
    CHECK(view.rgb.width == 1920);
    CHECK(view.rgb.height == 1080);
    CHECK(view.rgb.distortion_model == "radtan");
    CHECK(view.rgb.K.size() == 9);
    CHECK(view.rgb.D.size() == 4);
    CHECK(view.rgb.T_rgb_cam0.size() == 16);

    // Round-trip save_calibration_file -> load_calibration_file
    const std::string saved_path = "./wwc_profile_rgb_saved.json";
    CHECK(wwc::save_calibration_file(saved_path, view));
    auto reloaded = wwc::load_calibration_file(saved_path);
    CHECK(reloaded.device_serial == view.device_serial);
    CHECK(reloaded.width == view.width && reloaded.height == view.height);
    CHECK(reloaded.eyes.size() == 2 && reloaded.has_rgb);
    CHECK(reloaded.rgb.width == 1920 && reloaded.rgb.height == 1080);
    CHECK(reloaded.rgb.T_rgb_cam0.size() == 16);
    CHECK(!reloaded.has_imu_extrinsic);

    // The IMU pose is written to and read from a profile file.
    view.has_imu_extrinsic = true;
    view.T_cam0_imu = {
        -0.999900579452515, 0.008200635202229, -0.011476464569569, -0.002479279646650,
        -0.008501983247697, -0.999613761901855, 0.026460302993655, 0.014983795583248,
        -0.011255039833486, 0.026555243879557, 0.999583959579468, -0.023467274382710,
        0.0, 0.0, 0.0, 1.0};
    const std::string imu_saved_path = "./wwc_profile_imu_saved.json";
    CHECK(wwc::save_calibration_file(imu_saved_path, view));
    auto imu_reloaded = wwc::load_calibration_file(imu_saved_path);
    CHECK(imu_reloaded.has_imu_extrinsic);
    CHECK(imu_reloaded.T_cam0_imu.size() == 16);
    for (std::size_t i = 0; i < 16; ++i) {
      CHECK(imu_reloaded.T_cam0_imu[i] == view.T_cam0_imu[i]);
    }
    CHECK(imu_reloaded.has_rgb);
    CHECK(!imu_reloaded.has_timeshift_cam_imu[0]);

    // Camera-to-IMU timestamp offsets are written to and read from a profile file.
    view.has_timeshift_cam_imu[0] = true;
    view.has_timeshift_cam_imu[1] = true;
    view.has_timeshift_cam_imu[2] = true;
    view.timeshift_cam_imu[0] = -0.004520097747445;
    view.timeshift_cam_imu[1] = -0.004518947098404;
    view.timeshift_cam_imu[2] = 0.0;
    const std::string shift_saved_path = "./wwc_profile_timeshift_saved.json";
    CHECK(wwc::save_calibration_file(shift_saved_path, view));
    auto shift_reloaded = wwc::load_calibration_file(shift_saved_path);
    for (int i = 0; i < 3; ++i) {
      CHECK(shift_reloaded.has_timeshift_cam_imu[i]);
      CHECK(shift_reloaded.timeshift_cam_imu[i] == view.timeshift_cam_imu[i]);
    }
    CHECK(shift_reloaded.has_imu_extrinsic);
    CHECK(shift_reloaded.T_cam0_imu == view.T_cam0_imu);
    CHECK(shift_reloaded.has_rgb);

    // Saving over an existing profile keeps fields the library does not write.
    const std::string mount_path = "./wwc_profile_mount_saved.json";
    {
      std::ofstream mount(mount_path);
      mount << R"json({
        "device_serial": "3500000261990088",
        "T_base_camera": [0, 0, 1, 0.1287, -1, 0, 0, 0.04, 0, -1, 0, 0.063, 0, 0, 0, 1],
        "extrinsic_verified": true,
        "source": "factory_profile",
        "width": 640,
        "height": 400
      })json";
    }
    CHECK(wwc::save_calibration_file(mount_path, view));
    std::ifstream saved(mount_path);
    std::stringstream saved_text;
    saved_text << saved.rdbuf();
    const std::string text = saved_text.str();
    CHECK(text.find("\"T_base_camera\"") != std::string::npos);
    CHECK(text.find("0.1287") != std::string::npos);
    CHECK(text.find("\"extrinsic_verified\": true") != std::string::npos);
    CHECK(text.find("\"source\": \"factory_profile\"") != std::string::npos);
    auto mount_reloaded = wwc::load_calibration_file(mount_path);
    CHECK(mount_reloaded.has_imu_extrinsic);
    CHECK(mount_reloaded.has_timeshift_cam_imu[0]);
    CHECK(mount_reloaded.device_serial == view.device_serial);
  }

  std::cout << "test_profile ok\n";
  return 0;
}
