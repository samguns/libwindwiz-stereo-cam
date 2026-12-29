// SPDX-License-Identifier: Apache-2.0

#include "i18n.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <unordered_map>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace wwc_viewer {
namespace {

language g_language = language::en;
bool g_cjk_font_available = false;

std::string to_lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return s;
}

bool starts_with(const std::string& s, const char* prefix) {
  const std::string p(prefix);
  return s.size() >= p.size() && s.compare(0, p.size(), p) == 0;
}

const std::unordered_map<std::string, const char*>& zh_table() {
  static const std::unordered_map<std::string, const char*> table = {
      {"+  Add Source (%zu available)", "+  添加设备（%zu 个可用）"},
      {"Load Recorded Sequence", "加载录像"},
      {"Recorded Sequence", "录像回放"},
      {"Remove selected device from current view\n(can be restored by clicking Add Source)",
       "从当前视图移除所选设备\n（可通过“添加设备”恢复）"},
      {"No WindWiz Device", "未发现 WindWiz 设备"},
      {"Connect USB 3.0 camera", "请连接 USB 3.0 相机"},
      {"Refresh", "刷新"},
      {"Device & Calibration...", "设备与标定..."},
      {"Stereo Module", "双目模组"},
      {"RGB Camera", "RGB 相机"},
      {"Motion Module", "运动模组"},
      {"Depth & Cloud", "深度与点云"},
      {"RGB Color & Bayer", "RGB 色彩与拜耳"},
      {"Bayer Order", "拜耳排列"},
      {"Rotate 180", "旋转 180°"},
      {"WB R", "白平衡 R"},
      {"WB G", "白平衡 G"},
      {"WB B", "白平衡 B"},
      {"Auto White Balance (1-shot)", "自动白平衡（单次）"},
      {"Calibration Profile", "标定配置"},
      {"Load Profile", "加载配置"},
      {"Exposure & Gain", "曝光与增益"},
      {"Stereo Exposure", "双目曝光"},
      {"Stereo Gain", "双目增益"},
      {"RGB Exposure", "RGB 曝光"},
      {"RGB Gain", "RGB 增益"},
      {"Depth Controls", "深度控制"},
      {"Preset", "预设"},
      {"Default", "默认"},
      {"High Accuracy", "高精度"},
      {"High Density", "高密度"},
      {"Fast", "快速"},
      {"Apply", "应用"},
      {"Save", "保存"},
      {"Load", "加载"},
      {"Half-Res Fast Depth (50 Hz)", "半分辨率快速深度 (50 Hz)"},
      {"Runs SGBM at half resolution (320x200) for ~5-10 ms real-time 50 Hz depth. Uncheck for full 640x400 pixel depth.",
       "以半分辨率 (320x200) 运行 SGBM，约 5–10 ms，可实时 50 Hz 深度。取消勾选则使用完整 640x400 像素深度。"},
      {"Disparity Range", "视差范围"},
      {"Stereo search range in pixels (multiple of 16). Larger values see closer objects but use more CPU.",
       "立体匹配搜索范围（像素，16 的倍数）。数值越大可看到更近的物体，但更耗 CPU。"},
      {"Block Size", "块大小"},
      {"Stereo matching window size (odd px). Smaller = sharper edges; larger = smoother depth.",
       "立体匹配窗口大小（奇数像素）。越小边缘越锐利，越大深度越平滑。"},
      {"Uniqueness", "唯一性"},
      {"Minimum match confidence (%) to accept a depth pixel. Higher = fewer false matches, more holes.",
       "接受深度像素所需的最低匹配置信度 (%)。越高误匹配越少，空洞越多。"},
      {"Speckle Filter", "斑点滤波"},
      {"Removes isolated depth noise blobs smaller than this many pixels (0 = off).",
       "去除小于该像素数的孤立深度噪点（0 = 关闭）。"},
      {"Edge Smoothing (WLS)", "边缘平滑 (WLS)"},
      {"Weighted Least Squares edge-preserving disparity filter.", "加权最小二乘保边视差滤波。"},
      {"Min Distance (m)", "最近距离 (m)"},
      {"Discard 3D points & mesh vertices closer than this distance from the camera.",
       "丢弃比该距离更靠近相机的三维点和网格顶点。"},
      {"Max Distance (m)", "最远距离 (m)"},
      {"Discard 3D points & mesh vertices farther than this distance from the camera.",
       "丢弃比该距离更远离相机的三维点和网格顶点。"},
      {"Voxel Downsample", "体素降采样"},
      {"(Points mode)", "（点云模式）"},
      {"Downsample the 3D point cloud onto a uniform 3D grid (applies in Points mode & PLY export).",
       "将三维点云降采样到均匀网格（用于点云模式和 PLY 导出）。"},
      {"Voxel Size (m)", "体素大小 (m)"},
      {"3D grid cell size in meters for Voxel Downsample.", "体素降采样的三维网格边长（米）。"},
      {"Latency: %.1f ms  ·  Mesh: %.1fk tris", "延迟: %.1f ms  ·  网格: %.1fk 三角面"},
      {"Latency: %.1f ms  ·  Points: %zu", "延迟: %.1f ms  ·  点数: %zu"},
      {"Post-Processing", "后处理"},
      {"1. Threshold Filter", "1. 阈值滤波"},
      {"Min Depth (m)", "最小深度 (m)"},
      {"Max Depth (m)", "最大深度 (m)"},
      {"2. Spatial (Edge-Preserving)", "2. 空间滤波（保边）"},
      {"Smooth Alpha##sp", "平滑 Alpha##sp"},
      {"Edge Delta (m)##sp", "边缘阈值 (m)##sp"},
      {"Iterations##sp", "迭代次数##sp"},
      {"3. Temporal (EMA)", "3. 时间滤波 (EMA)"},
      {"Smooth Alpha##tp", "平滑 Alpha##tp"},
      {"Depth Delta (m)##tp", "深度阈值 (m)##tp"},
      {"Persistence##tp", "持续帧数##tp"},
      {"4. Hole Filling", "4. 空洞填充"},
      {"None", "无"},
      {"Nearest Left", "左侧最近"},
      {"Farthest Around", "周围最远"},
      {"Nearest Around", "周围最近"},
      {"Fill Mode", "填充模式"},
      {"3D RGB Texture Alignment", "3D RGB 纹理对齐"},
      {"Factory RGB calibration active (radtan)", "已启用出厂 RGB 标定 (radtan)"},
      {"Manual Alignment Override", "手动对齐覆盖"},
      {"No RGB calibration in profile (manual)", "配置中无 RGB 标定（手动）"},
      {"RGB fx scale", "RGB fx 比例"},
      {"RGB tx (mm)", "RGB tx (mm)"},
      {"RGB ty (mm)", "RGB ty (mm)"},
      {"RGB tz (mm)", "RGB tz (mm)"},
      {"Depth disabled (build with WINDWIZ_CAM_BUILD_DEPTH=ON)",
       "深度已禁用（请使用 WINDWIZ_CAM_BUILD_DEPTH=ON 构建）"},
      {"Display & Snapshot", "显示与截图"},
      {"Depth Colormap", "深度伪彩"},
      {"Depth Auto Range", "深度自动范围"},
      {"Observed Range: %.2f m .. %.2f m", "观测范围: %.2f m .. %.2f m"},
      {"Color Min (m)", "颜色最小 (m)"},
      {"Color Max (m)", "颜色最大 (m)"},
      {"Rectified Epipolar Lines", "校正极线"},
      {"3D Point Size", "3D 点大小"},
      {"Reset 3D Camera", "重置 3D 相机"},
      {"Reset 2D Zoom", "重置 2D 缩放"},
      {"Save Snapshot", "保存截图"},
      {"Saved %d file(s): %s_*", "已保存 %d 个文件: %s_*"},
      {"Record & Playback (.wwc)", "录制与回放 (.wwc)"},
      {"Record", "录制"},
      {"Timestamped Rec", "带时间戳录制"},
      {"Stop Recording", "停止录制"},
      {"Load Playback", "加载回放"},
      {"Pause", "暂停"},
      {"Play", "播放"},
      {"Loop", "循环"},
      {"Close", "关闭"},
      {"Timeline", "时间轴"},
      {"Rec", "录制"},
      {"Stop Rec", "停止录制"},
      {"REC %llu (%.1f MB)", "录制 %llu (%.1f MB)"},
      {"REC %.1f MB", "录制 %.1f MB"},
      {"t = %.2f / %.2f s  (rec %d/%d)", "时间 %.2f / %.2f s  (记录 %d/%d)"},
      {"Reset Zoom", "重置缩放"},
      {"Reset 3D", "重置 3D"},
      {"Left Mono", "左目灰度"},
      {"Flat", "平面着色"},
      {"RGB Texture", "RGB 纹理"},
      {"Resume", "继续"},
      {"Mesh", "网格面"},
      {"Points", "点云"},
      {"Grid", "网格"},
      {"Frustum", "视锥"},
      {"Axes", "坐标轴"},
      {"Ruler", "测距"},
      {"Clear", "清除"},
      {"POV", "第一人称"},
      {"Top", "俯视"},
      {"Side", "侧视"},
      {"Connect a WindWiz camera or add a source.", "请连接 WindWiz 相机或添加设备。"},
      {"Ruler: %.3f m  (dx=%+.3f, dy=%+.3f, dz=%+.3f)  |  %s  ·  %zu pts%s",
       "测距: %.3f m  (dx=%+.3f, dy=%+.3f, dz=%+.3f)  |  %s  ·  %zu 点%s"},
      {"Ruler: click %s in 3D  |  %zu pts  |  dist=%.2f m%s",
       "测距: 在 3D 中点击%s  |  %zu 点  |  距离=%.2f m%s"},
      {"Point A", "点 A"},
      {"Point B", "点 B"},
      {"  [PAUSED]", "  [已暂停]"},
      {"L-Drag: Orbit  ·  R/M-Drag: Pan  ·  Wheel: Zoom  ·  Dbl-Click: Focus  ·  1-4/R: Views   |   Mesh  ·  %.1fk tris  ·  d=%.2fm%s",
       "左键拖动: 旋转  ·  右/中键拖动: 平移  ·  滚轮: 缩放  ·  双击: 聚焦  ·  1-4/R: 视角   |   网格  ·  %.1fk 三角面  ·  d=%.2fm%s"},
      {"L-Drag: Orbit  ·  R/M-Drag: Pan  ·  Wheel: Zoom  ·  Dbl-Click: Focus  ·  1-4/R: Views   |   Points  ·  %zu pts  ·  d=%.2fm%s",
       "左键拖动: 旋转  ·  右/中键拖动: 平移  ·  滚轮: 缩放  ·  双击: 聚焦  ·  1-4/R: 视角   |   点云  ·  %zu 点  ·  d=%.2fm%s"},
      {"Waiting for frames...", "等待图像..."},
      {"Max", "放大"},
      {"Enable one or more streams in the left panel to begin.", "请在左侧面板开启一路或多路数据流。"},
      {"Stereo L/R", "双目 左/右"},
      {"Middle RGB", "中间 RGB"},
      {"Depth", "深度"},
      {"Rectified (L | R)", "校正 (左 | 右)"},
      {"IMU (6-Axis)", "IMU（六轴）"},
      {"Rate: %.0f Hz | Samples: %llu | |a|=%.2f m/s^2", "频率: %.0f Hz | 采样: %llu | |a|=%.2f m/s^2"},
      {"Accel (m/s^2): X=%+.2f  Y=%+.2f  Z=%+.2f", "加速度 (m/s^2): X=%+.2f  Y=%+.2f  Z=%+.2f"},
      {"Gyro (rad/s):  X=%+.3f  Y=%+.3f  Z=%+.3f", "角速度 (rad/s):  X=%+.3f  Y=%+.3f  Z=%+.3f"},
      {"(%d, %d): invalid", "(%d, %d): 无效"},
      {"CAMERA CALIBRATION", "相机标定"},
      {"Load...", "加载..."},
      {"Save As...", "另存为..."},
      {"Restore", "恢复"},
      {"Loaded profile from disk", "已从磁盘加载配置"},
      {"Saved calibration to ", "已保存标定到 "},
      {"Failed to save calibration file", "保存标定文件失败"},
      {"Restored original values", "已恢复原始数值"},
      {"No calibration is available. The calibration is read from the connected camera's ROM. "
       "To use a profile file instead, enter its profile.json path above and click Load...",
       "当前没有可用标定。标定从已连接相机的 ROM 读取。"
       "若要改用配置文件，请在上方输入 profile.json 路径并点击“加载...”。"},
      {"Device S/N: %s   ·   Stereo: %dx%d   ·   Models: %s / %s",
       "设备序列号: %s   ·   双目: %dx%d   ·   模型: %s / %s"},
      {"Left Stereo Camera (cam0)", "左目相机 (cam0)"},
      {"Left (cam0) Intrinsics (K0):", "左目 (cam0) 内参 (K0):"},
      {"Left (cam0) Distortion (D0):", "左目 (cam0) 畸变 (D0):"},
      {"World to Left (cam0) Rotation:", "世界坐标系到左目 (cam0) 旋转:"},
      {"Right Stereo Camera (cam1)", "右目相机 (cam1)"},
      {"Right (cam1) Intrinsics (K1):", "右目 (cam1) 内参 (K1):"},
      {"Right (cam1) Distortion (D1):", "右目 (cam1) 畸变 (D1):"},
      {"World to Right (cam1) Rotation:", "世界坐标系到右目 (cam1) 旋转:"},
      {"RGB Camera (cam2): %dx%d  [%s]", "RGB 相机 (cam2): %dx%d  [%s]"},
      {"RGB (cam2) Intrinsics (K_rgb):", "RGB (cam2) 内参 (K_rgb):"},
      {"RGB (cam2) Distortion (D_rgb):", "RGB (cam2) 畸变 (D_rgb):"},
      {"Left (cam0) to RGB Rotation:", "左目 (cam0) 到 RGB 旋转:"},
      {"Left (cam0) to RGB Trans (m):", "左目 (cam0) 到 RGB 平移 (m):"},
      {"IMU to Left (cam0) Rotation:", "IMU 到左目 (cam0) 旋转:"},
      {"IMU to Left (cam0) Trans (m):", "IMU 到左目 (cam0) 平移 (m):"},
      {"This calibration has no IMU pose.", "该标定不含 IMU 位姿。"},
      {"Timestamp offset: timeshift_cam_imu = t_imu - t_cam",
       "时间偏移: timeshift_cam_imu = t_imu - t_cam"},
      {"Left (cam0) timeshift (s):", "左目 (cam0) 时间偏移 (s):"},
      {"Right (cam1) timeshift (s):", "右目 (cam1) 时间偏移 (s):"},
      {"RGB (cam2) timeshift (s):", "RGB (cam2) 时间偏移 (s):"},
      {"This calibration has no camera-to-IMU timestamp offset.", "该标定不含相机到 IMU 的时间偏移。"},
      {"Rectified Resolution:", "校正分辨率:"},
      {"Focal Length (fx, fy):", "焦距 (fx, fy):"},
      {"Principal Point (cx, cy):", "主点 (cx, cy):"},
      {"Stereo Baseline (m):", "双目基线 (m):"},
      {"I know what I'm doing", "我了解操作风险"},
      {"Cancel", "取消"},
      {"Write Profile", "写入配置"},
      {"Applied calibration live", "已实时应用标定"},
      {"Wrote profile & applied live", "已写入配置并实时应用"},
      {"Failed to write profile file", "写入配置文件失败"},
      {"Unsupported language. Available languages: English, Simplified Chinese.",
       "不支持的语言。可用语言：English、简体中文。"},
      {"Chinese text cannot be displayed fully on this host.", "此主机无法完整显示中文。"},
      {"Applied ", "已应用 "},
      {"Saved: ", "已保存: "},
      {"Failed to save preset JSON", "保存预设 JSON 失败"},
      {"Loaded: ", "已加载: "},
      {"Failed to load preset JSON", "加载预设 JSON 失败"},
      {"Demo mode active", "演示模式已启用"},
      {"No WindWiz device found", "未发现 WindWiz 设备"},
      {"Found %s device(s)", "发现 %s 个设备"},
      {"Discovery error: ", "发现设备失败: "},
      {"Profile error: ", "配置错误: "},
      {"Open error: ", "打开失败: "},
      {"Demo profile loaded", "已加载演示配置"},
      {"Loaded profile: ", "已加载配置: "},
      {"Stereo error: ", "双目错误: "},
      {"RGB error: ", "RGB 错误: "},
      {"IMU error: ", "IMU 错误: "},
      {" — reverted to ", " — 已恢复为 "},
      {" produced no frames on this firmware — reverted to ",
       " 在此固件上未产生图像 — 已恢复为 "},
      {"Demo stereo exposure/gain updated", "已更新演示双目曝光/增益"},
      {"Start Stereo stream before adjusting exposure/gain", "请先开启双目数据流再调节曝光/增益"},
      {"Stereo exposure/gain applied", "已应用双目曝光/增益"},
      {"Stereo exposure/gain error: ", "双目曝光/增益错误: "},
      {"Demo RGB exposure/gain updated", "已更新演示 RGB 曝光/增益"},
      {"Start RGB stream before adjusting exposure/gain", "请先开启 RGB 数据流再调节曝光/增益"},
      {"RGB exposure/gain applied", "已应用 RGB 曝光/增益"},
      {"RGB exposure/gain error: ", "RGB 曝光/增益错误: "},
      {"Recording to ", "正在录制到 "},
      {"Failed to open recording: ", "无法打开录制文件: "},
      {"Recorded ", "已录制 "},
      {" record(s) to ", " 条记录到 "},
      {"Failed to open playback file: ", "无法打开回放文件: "},
      {"Playback loaded: ", "已加载回放: "},
      {" records)", " 条记录)"},
      {"Playback closed", "回放已关闭"},
      {"Hot-plug: WindWiz camera disconnected", "热插拔: WindWiz 相机已断开"},
      {"Hot-plug: detected ", "热插拔: 检测到 "},
      {" WindWiz device(s)", " 台 WindWiz 设备"},
      {"Applied live calibration", "已实时应用标定"},
      {"Calibration apply error: ", "应用标定失败: "},
      {"Depth config error: ", "深度配置错误: "},
      {"Depth skipped: ", "已跳过深度: "},
      {"S/N %s  ·  FW %s", "序列号 %s  ·  固件 %s"},
      {"S/N %s", "序列号 %s"},
      {"S/N ", "序列号 "},
      {"port ", "端口 "},
      {"Session##wwc", "会话##wwc"},
      {"Grayscale", "灰度"},
      {"Hot", "热力"},
      {"Cold", "冷色"},
      {"Profile path is empty", "配置路径为空"},
      {"invalid_argument: ", "参数无效: "},
      {"cannot open profile: ", "无法打开配置: "},
      {"profile root must be an object", "配置根节点必须是对象"},
  };
  return table;
}

std::string replace_all(std::string s, const std::string& from, const std::string& to) {
  if (from.empty()) return s;
  std::size_t pos = 0;
  while ((pos = s.find(from, pos)) != std::string::npos) {
    s.replace(pos, from.size(), to);
    pos += to.size();
  }
  return s;
}

}  // namespace

void set_language(language lang) { g_language = lang; }

language current_language() { return g_language; }

const char* tr(const char* english) {
  if (!english) return "";
  if (g_language == language::en) return english;
  const auto& table = zh_table();
  const auto it = table.find(english);
  return it == table.end() ? english : it->second;
}

std::string tr_id(const char* english, const char* stable_id) {
  std::string out = tr(english);
  out += "###";
  out += stable_id ? stable_id : "";
  return out;
}

std::string translate_status(const std::string& english) {
  if (g_language == language::en || english.empty()) return english;

  const auto& table = zh_table();
  const auto exact = table.find(english);
  if (exact != table.end()) return exact->second;

  if (starts_with(english, "Applied ")) {
    return std::string(tr("Applied ")) + tr(english.c_str() + 8);
  }

  std::string out = english;
  static constexpr const char* k_prefixes[] = {
      "Discovery error: ",
      "Profile error: ",
      "Open error: ",
      "Loaded profile: ",
      "Stereo error: ",
      "RGB error: ",
      "IMU error: ",
      "Stereo exposure/gain error: ",
      "RGB exposure/gain error: ",
      "Recording to ",
      "Failed to open recording: ",
      "Failed to open playback file: ",
      "Playback loaded: ",
      "Calibration apply error: ",
      "Depth config error: ",
      "Depth skipped: ",
      "Saved calibration to ",
      "Saved: ",
      "Loaded: ",
  };
  for (const char* prefix : k_prefixes) {
    if (starts_with(out, prefix)) {
      out.replace(0, std::char_traits<char>::length(prefix), tr(prefix));
      break;
    }
  }

  if (starts_with(english, "Saved ") && english.find(" file(s): ") != std::string::npos) {
    const auto mid = english.find(" file(s): ");
    const std::string n = english.substr(6, mid - 6);
    const std::string prefix = english.substr(mid + 10);
    std::string path = prefix;
    if (path.size() >= 2 && path.compare(path.size() - 2, 2, "_*") == 0) path.resize(path.size() - 2);
    char buf[320];
    std::snprintf(buf, sizeof(buf), tr("Saved %d file(s): %s_*"), std::atoi(n.c_str()), path.c_str());
    return buf;
  }
  if (starts_with(english, "Found ") && english.size() > 16 &&
      english.compare(english.size() - 10, 10, " device(s)") == 0) {
    const std::string n = english.substr(6, english.size() - 16);
    char buf[64];
    std::snprintf(buf, sizeof(buf), tr("Found %s device(s)"), n.c_str());
    return buf;
  }
  out = replace_all(out, "invalid_argument: ", tr("invalid_argument: "));
  out = replace_all(out, "cannot open profile: ", tr("cannot open profile: "));
  out = replace_all(out, "profile root must be an object", tr("profile root must be an object"));
  if (starts_with(english, "Recorded ") && english.find(" record(s) to ") != std::string::npos) {
    out = english;
    out.replace(0, 9, tr("Recorded "));
    out = replace_all(out, " record(s) to ", tr(" record(s) to "));
    return out;
  }
  if (starts_with(english, "Hot-plug: detected ") &&
      english.find(" WindWiz device(s)") != std::string::npos) {
    out = english;
    out.replace(0, std::char_traits<char>::length("Hot-plug: detected "), tr("Hot-plug: detected "));
    out = replace_all(out, " WindWiz device(s)", tr(" WindWiz device(s)"));
    return out;
  }
  if (starts_with(english, "Playback loaded: ")) {
    out = replace_all(out, " records)", tr(" records)"));
  }
  if (english.find(" produced no frames on this firmware — reverted to ") != std::string::npos) {
    out = replace_all(english, " produced no frames on this firmware — reverted to ",
                      tr(" produced no frames on this firmware — reverted to "));
    if (starts_with(english, "Stereo ")) out.replace(0, 7, "双目 ");
    return out;
  }
  if (english.find(" — reverted to ") != std::string::npos) {
    out = replace_all(out, " — reverted to ", tr(" — reverted to "));
  }
  return out;
}

bool parse_language_token(const std::string& token, language& out) {
  const std::string t = to_lower(token);
  if (t == "en" || t == "english" || t == "en-us" || t == "en_us") {
    out = language::en;
    return true;
  }
  if (t == "zh" || t == "zh-cn" || t == "zh_cn" || t == "chinese" || t == "zh-hans" ||
      t == "zh_hans") {
    out = language::zh;
    return true;
  }
  return false;
}

language language_from_locale(const std::string& locale) {
  const std::string t = to_lower(locale);
  if (t.empty() || t == "c" || t == "posix") return language::en;
  if (starts_with(t, "zh_tw") || starts_with(t, "zh-tw") || starts_with(t, "zh_hk") ||
      starts_with(t, "zh-hk") || starts_with(t, "zh_mo") || starts_with(t, "zh-mo") ||
      starts_with(t, "zh_hant") || starts_with(t, "zh-hant")) {
    return language::en;
  }
  if (starts_with(t, "zh")) return language::zh;
  return language::en;
}

language detect_system_language() {
#ifdef _WIN32
  const LANGID id = GetUserDefaultUILanguage();
  if (PRIMARYLANGID(id) == LANG_CHINESE) {
    const WORD sub = SUBLANGID(id);
    if (sub == SUBLANG_CHINESE_SIMPLIFIED || sub == SUBLANG_CHINESE_SINGAPORE) {
      return language::zh;
    }
  }
  return language::en;
#else
  const char* keys[] = {"LC_ALL", "LC_MESSAGES", "LANG"};
  for (const char* key : keys) {
    const char* value = std::getenv(key);
    if (!value || value[0] == '\0') continue;
    const std::string locale = to_lower(value);
    if (locale == "c" || locale == "posix" || starts_with(locale, "c.") ||
        starts_with(locale, "posix.")) {
      continue;
    }
    return language_from_locale(value);
  }
  return language::en;
#endif
}

std::string language_preference_path() {
#ifdef _WIN32
  const char* appdata = std::getenv("APPDATA");
  std::filesystem::path base = appdata && appdata[0] ? appdata : ".";
  return (base / "windwiz-cam-viewer" / "language").string();
#else
  const char* xdg = std::getenv("XDG_CONFIG_HOME");
  if (xdg && xdg[0] != '\0') {
    return (std::filesystem::path(xdg) / "windwiz-cam-viewer" / "language").string();
  }
  const char* home = std::getenv("HOME");
  std::filesystem::path base = home && home[0] ? home : ".";
  return (base / ".config" / "windwiz-cam-viewer" / "language").string();
#endif
}

bool load_language_preference(language& out, const std::string& path) {
  const std::string file = path.empty() ? language_preference_path() : path;
  std::ifstream in(file);
  if (!in) return false;
  std::string token;
  in >> token;
  return parse_language_token(token, out);
}

bool save_language_preference(language lang, const std::string& path) {
  const std::string file = path.empty() ? language_preference_path() : path;
  std::error_code ec;
  std::filesystem::create_directories(std::filesystem::path(file).parent_path(), ec);
  std::ofstream out(file, std::ios::trunc);
  if (!out) return false;
  out << language_code(lang) << '\n';
  return static_cast<bool>(out);
}

language resolve_startup_language(const language_request& req, bool* unsupported_out) {
  if (unsupported_out) *unsupported_out = false;
  if (req.specified) {
    language parsed = language::en;
    if (parse_language_token(req.raw, parsed)) return parsed;
    if (unsupported_out) *unsupported_out = true;
    return language::en;
  }
  language saved = language::en;
  if (load_language_preference(saved)) return saved;
  return detect_system_language();
}

const char* language_code(language lang) { return lang == language::zh ? "zh" : "en"; }

void set_cjk_font_available(bool available) { g_cjk_font_available = available; }

bool cjk_font_available() { return g_cjk_font_available; }

}  // namespace wwc_viewer
