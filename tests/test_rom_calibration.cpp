// SPDX-License-Identifier: Apache-2.0

#include "windwiz_cam/windwiz_cam.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

#define CHECK(cond)                                                          \
  do {                                                                       \
    if (!(cond)) {                                                           \
      std::cerr << "FAIL [" << __LINE__ << "]: " << #cond << std::endl;      \
      std::exit(1);                                                          \
    }                                                                        \
  } while (0)

static bool near(double a, double b, double tol = 1e-6) { return std::fabs(a - b) <= tol; }

static bool near_vec(const std::vector<double>& a, const std::vector<double>& b, double tol) {
  if (a.size() != b.size()) return false;
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (!near(a[i], b[i], tol)) {
      std::cerr << "  index " << i << ": " << a[i] << " vs " << b[i] << "\n";
      return false;
    }
  }
  return true;
}

// ROM words 0x000..0x0ff read from WindWiz FS-VI80-T80M-C, serial 3500000261990088.
static const std::vector<std::uint32_t> k_rom = {
    0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u,
    0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u,
    0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u,
    0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u,
    0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u,
    0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u,
    0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u,
    0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u,
    0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u,
    0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u, 0x44444444u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x1a1a1a1au, 0x1a1a1a1au, 0x1a1a1a1au,
    0x1a1a1a1au, 0x1a1a1a1au, 0x1a1a1a1au, 0x1a1a1a1au, 0x1a1a1a1au, 0x1a1a1a1au, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000001u, 0x00000002u, 0x00000005u, 0x6a5b3cc4u, 0xffffffffu, 0x46532d56u, 0x4938302du, 0x5438304du,
    0x2d430000u, 0x33353030u, 0x30303032u, 0x36313939u, 0x30303838u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000003u, 0x00000001u, 0xffffffffu, 0x00000000u, 0x00000001u, 0x00000001u, 0x00000280u,
    0x00000190u, 0xffffffffu, 0xbbba3ccbu, 0x3c592d19u, 0x3f7ff89du, 0xbb88d7e1u, 0xbb227b69u, 0x3c757e98u,
    0xbcc03e71u, 0x3d24b7e2u, 0x3d827fb1u, 0xbd74e374u, 0x3cafa42du, 0xffffffffu, 0xffffffffu, 0xffffffffu,
    0xffffffffu, 0x436875efu, 0x43688b07u, 0x439f2db4u, 0x434f7c10u, 0xffffffffu, 0xffffffffu, 0xffffffffu,
    0xffffffffu, 0xbb941d54u, 0xffffffffu, 0xffffffffu, 0x00000001u, 0x00000001u, 0x00000001u, 0x00000280u,
    0x00000190u, 0xffffffffu, 0xbc781fb3u, 0x3c7aa872u, 0x3f7ff05du, 0xbb72e7a3u, 0xbda88499u, 0x3c72abefu,
    0xbccea6a0u, 0x3d4dc635u, 0x3d11e0a2u, 0xbc907c80u, 0x394b008cu, 0xffffffffu, 0xffffffffu, 0xffffffffu,
    0xffffffffu, 0x4366d814u, 0x4366f6f0u, 0x439c388du, 0x434cccdfu, 0xffffffffu, 0xffffffffu, 0xffffffffu,
    0xffffffffu, 0xbb9413adu, 0xffffffffu, 0xffffffffu, 0x00000002u, 0x00000001u, 0x00000002u, 0x00000780u,
    0x00000438u, 0xffffffffu, 0xbc00a5c6u, 0x3c2dd1f4u, 0x3f7ffa3fu, 0xba9cbf94u, 0xbd2e1a65u, 0x3c79f37au,
    0xbcb0c39eu, 0x3d4cfac2u, 0xbd0405c9u, 0xb9c043f4u, 0x36edf18du, 0xffffffffu, 0xffffffffu, 0xffffffffu,
    0xffffffffu, 0x442c3035u, 0x442c01f6u, 0x44703bacu, 0x44019a58u, 0xffffffffu, 0xffffffffu, 0xffffffffu,
    0xffffffffu, 0x00000000u, 0xffffffffu, 0xffffffffu, 0x3f7d70bau, 0x23583b9eu, 0x3f12c6abu, 0x31d0203eu,
    0x3f4a6c5au, 0x7020980du, 0x3ee158fbu, 0x599ba20au, 0x44816000u, 0xffffffffu, 0xffffffffu, 0xffffffffu,
};

int main() {
  const auto cal = wwc::calibration_from_rom_words(k_rom);
  CHECK(cal.source == "rom");
  CHECK(cal.device_serial == "3500000261990088");
  CHECK(cal.width == 640 && cal.height == 400);
  CHECK(cal.eyes.size() == 2);

  // Values from /home/arduino/ventuno-host/run/windwiz/profile.json for the same camera.
  CHECK(cal.eyes[0].distortion_model == "equidistant");
  CHECK(near_vec(cal.eyes[0].K,
                 {232.46067810058594, 0, 318.3570556640625, 0, 232.54307556152344, 207.484619140625, 0, 0, 1},
                 1e-6));
  CHECK(near_vec(cal.eyes[0].D,
                 {0.040214426815509796, 0.06372011452913284, -0.05978722870349884, 0.021440589800477028},
                 1e-8));
  CHECK(near_vec(cal.eyes[0].R,
                 {0.9999973048374495, 0.0016585101431499058, 0.0016864077076858724,
                  -0.0016652807867238001, 0.9999905797900757, 0.004020767512555271,
                  -0.0016797220146394043, -0.004023567406745255, 0.9999904991057702},
                 1e-6));
  CHECK(near_vec(cal.eyes[0].P,
                 {232.46067810058594, 0, 318.3570556640625, 0, 0, 232.54307556152344, 207.484619140625, 0,
                  0, 0, 1, 0},
                 1e-6));

  CHECK(cal.eyes[1].distortion_model == "equidistant");
  CHECK(near_vec(cal.eyes[1].K,
                 {230.84405517578125, 0, 312.4418029785156, 0, 230.964599609375, 204.80027770996094, 0, 0, 1},
                 1e-6));
  CHECK(near_vec(cal.eyes[1].D,
                 {0.050237853080034256, 0.03561461716890335, -0.01763749122619629, 0.00019359792349860072},
                 1e-8));
  CHECK(near_vec(cal.eyes[1].R,
                 {0.9997866804840253, 0.0009926086894650322, 0.020630275197464337,
                  -0.0009926086894650322, 0.9999995073114447, -1.0239987408107389e-05,
                  -0.020630275197464337, -1.0239987408107389e-05, 0.9997871731725806},
                 1e-6));
  CHECK(near_vec(cal.eyes[1].P,
                 {232.46067810058594, 0, 318.3570556640625, -18.661554005752805, 0, 232.54307556152344,
                  207.484619140625, 0, 0, 0, 1, 0},
                 1e-6));

  CHECK(cal.has_rgb);
  CHECK(cal.rgb.width == 1920 && cal.rgb.height == 1080);
  CHECK(cal.rgb.distortion_model == "radtan");
  CHECK(near_vec(cal.rgb.K,
                 {688.7532348632812, 0, 960.932373046875, 0, 688.0306396484375, 518.41162109375, 0, 0, 1},
                 1e-6));
  CHECK(near_vec(cal.rgb.D, {0.050043828785419, -0.032232079654932, -0.000366717227735, 7.091270618e-06}, 1e-8));
  CHECK(near_vec(cal.rgb.T_rgb_cam0,
                 {0.9999732499839927, 0.005860628077428549, -0.004408794265754114, -0.04021770598909012,
                  -0.005884108378628998, 0.9999685971514046, -0.005331584844511802, 0.00013277196501221375,
                  0.004377411176511109, 0.005357379112210792, 0.9999761415287071, 0.0018196406701514256,
                  0, 0, 0, 1},
                 1e-6));

  CHECK(cal.has_imu_extrinsic);
  CHECK(cal.T_cam0_imu.size() == 16);
  // Vendor dump cam0 T_cam_imu translation.
  CHECK(near(cal.T_cam0_imu[3], -0.002479279646650, 1e-7));
  CHECK(near(cal.T_cam0_imu[7], 0.014983795583248, 1e-7));
  CHECK(near(cal.T_cam0_imu[11], -0.023467274382710, 1e-7));
  CHECK(near(cal.T_cam0_imu[0], -0.999900579452515, 1e-6));

  // Vendor dump timeshift_cam_imu for cam0, cam1, and cam2.
  CHECK(cal.has_timeshift_cam_imu[0] && cal.has_timeshift_cam_imu[1] && cal.has_timeshift_cam_imu[2]);
  CHECK(near(cal.timeshift_cam_imu[0], -0.004520097747445, 1e-9));
  CHECK(near(cal.timeshift_cam_imu[1], -0.004518947098404, 1e-9));
  CHECK(near(cal.timeshift_cam_imu[2], 0.0, 1e-12));

  {
    auto stereo_only = k_rom;
    stereo_only[0x91] = 2;
    const auto two = wwc::calibration_from_rom_words(stereo_only);
    CHECK(!two.has_rgb);
    CHECK(two.eyes.size() == 2);
    CHECK(two.has_timeshift_cam_imu[0] && two.has_timeshift_cam_imu[1]);
    CHECK(!two.has_timeshift_cam_imu[2]);
  }
  {
    auto bad = k_rom;
    bad[0x91] = 0;
    bool threw = false;
    try {
      wwc::calibration_from_rom_words(bad);
    } catch (const wwc::exception&) {
      threw = true;
    }
    CHECK(threw);
  }
  {
    auto bad = k_rom;
    bad[0xa9] = 0xffffffffu;
    bool threw = false;
    try {
      wwc::calibration_from_rom_words(bad);
    } catch (const wwc::exception&) {
      threw = true;
    }
    CHECK(threw);
  }
  {
    bool threw = false;
    try {
      wwc::calibration_from_rom_words(std::vector<std::uint32_t>(16, 0));
    } catch (const wwc::exception&) {
      threw = true;
    }
    CHECK(threw);
  }

  std::cout << "test_rom_calibration ok\n";
  return 0;
}
