// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstdint>
#include <ctime>
#include <deque>
#include <string>
#include <vector>

namespace wwc_viewer {

struct rgb8 {
  std::uint8_t r = 0;
  std::uint8_t g = 0;
  std::uint8_t b = 0;
};

struct point3f {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
};

enum class depth_colormap_mode : int {
  turbo = 0,
  jet = 1,
  grayscale = 2,
  hot = 3,
  cold = 4,
};

const char* depth_colormap_name(depth_colormap_mode mode) noexcept;

// Map normalized depth t in [0, 1] (0 = near, 1 = far) to an RGB8 color.
rgb8 depth_colormap_turbo(float t) noexcept;
rgb8 depth_colormap(float t, depth_colormap_mode mode) noexcept;

// Colorize a float32 depth map (meters, 0 = invalid -> black) into tightly packed RGB24.
void colorize_depth_rgb24(const float* depth_m, int width, int height,
                          float min_m, float max_m,
                          std::vector<std::uint8_t>& out_rgb24,
                          depth_colormap_mode mode = depth_colormap_mode::turbo);

// Convert mono8 (w x h) to RGB24 for uniform OpenGL upload.
void mono8_to_rgb24(const std::uint8_t* mono, int width, int height,
                    std::vector<std::uint8_t>& out_rgb24);

// Convert vertically stacked stereo mono8 (eye_w x 2*eye_h) to side-by-side RGB24 (2*eye_w x eye_h).
void stacked_mono8_to_side_by_side_rgb24(const std::uint8_t* stacked, int eye_w, int eye_h,
                                         std::vector<std::uint8_t>& out_rgb24);

// Gray-world white balance gain estimation anchored at g = 1.0 (clamped to [0.5, 3.0]).
bool estimate_gray_world_wb(const std::uint8_t* rgb24, int width, int height,
                            float& out_r, float& out_g, float& out_b) noexcept;

// Compute min/max valid (> 0 and finite) depth in meters. Returns false if no valid pixels.
bool compute_depth_min_max(const float* depth_m, int width, int height,
                           float& out_min_m, float& out_max_m) noexcept;

// Sample depth at normalized UV in [0, 1] x [0, 1]. Returns 0.0f if invalid or out of bounds.
float sample_depth_at_uv(const float* depth_m, int width, int height,
                         float u, float v, int& out_x, int& out_y) noexcept;

// Sample mono8 or RGB24 pixel at normalized UV in [0, 1] x [0, 1]. Returns false if out of bounds.
bool sample_mono_at_uv(const std::uint8_t* mono, int width, int height,
                       float u, float v, int& out_x, int& out_y,
                       std::uint8_t& out_val) noexcept;
bool sample_rgb_at_uv(const std::uint8_t* rgb24, int width, int height,
                      float u, float v, int& out_x, int& out_y,
                      rgb8& out_val) noexcept;

// Dynamic 2D grid layout for N active stream tiles.
struct grid_layout {
  int cols = 1;
  int rows = 1;
  float tile_w = 0.0f;
  float tile_h = 0.0f;
};

grid_layout compute_grid_layout(int tile_count, float avail_w, float avail_h,
                                float gap = 10.0f) noexcept;

// Per-tile 2D zoom/pan state (zoom in [1.0, 8.0], pan_u/pan_v = top-left UV).
struct tile_view_state {
  float zoom = 1.0f;
  float pan_u = 0.0f;
  float pan_v = 0.0f;

  void reset() noexcept;
  void apply_zoom(float wheel_delta, float anchor_u = 0.5f, float anchor_v = 0.5f) noexcept;
  void apply_pan(float du_screen, float dv_screen) noexcept;
  void uv_bounds(float& u0, float& v0, float& u1, float& v1) const noexcept;
  void screen_to_image_uv(float su, float sv, float& iu, float& iv) const noexcept;
};

// Rolling-window stream rate tracker (FPS / Hz).
class rate_tracker {
 public:
  explicit rate_tracker(double window_sec = 1.0) noexcept : window_sec_(window_sec) {}

  void record(double now_sec);
  double hz(double now_sec) const noexcept;
  void reset() noexcept { stamps_.clear(); }

 private:
  double window_sec_ = 1.0;
  std::deque<double> stamps_;
};

// Timestamped snapshot prefix: "<out_dir>/windwiz_YYYYMMDD_HHMMSS".
std::string format_snapshot_prefix(const std::string& out_dir, std::time_t now);

// Draw horizontal epipolar guide lines on an RGB24 buffer in-place.
void draw_epipolar_lines_rgb24(std::uint8_t* rgb24, int width, int height,
                               int step_px = 40) noexcept;

enum class camera_preset : int {
  pov = 0,
  top = 1,
  side = 2,
  three_quarter = 3,
};

struct orbit_camera {
  float yaw_rad = 0.0f;
  float pitch_rad = -0.18f;
  float distance = 2.8f;
  std::array<float, 3> target = {0.0f, 0.0f, 1.8f};

  // Smooth transition goals (set by set_preset / reset / zoom; lerped in update())
  float goal_yaw_rad = 0.0f;
  float goal_pitch_rad = -0.18f;
  float goal_distance = 2.8f;
  std::array<float, 3> goal_target = {0.0f, 0.0f, 1.8f};
  bool animating = false;

  void reset() noexcept;
  void set_preset(camera_preset preset) noexcept;
  void focus_on(const point3f& p) noexcept;
  void orbit(float dx_px, float dy_px) noexcept;
  void pan(float dx_px, float dy_px) noexcept;
  void zoom(float wheel_delta) noexcept;
  // Advance smooth camera animation; returns true if still moving.
  bool update(float dt_sec) noexcept;

  // Column-major 4x4 view-projection matrix for OpenGL.
  std::array<float, 16> view_proj_matrix(float aspect,
                                         float fov_y_rad = 1.0471975f,
                                         float z_near = 0.05f,
                                         float z_far = 50.0f) const noexcept;
};

// 3D point cloud coloring modes.
enum class cloud_color_mode : int {
  depth_colormap = 0,
  left_mono_texture = 1,
  flat = 2,
  rgb_texture = 3,
};

// Tightly packed 16-byte interleaved vertex for OpenGL VBO rendering.
struct colored_point3f {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  std::uint8_t r = 255;
  std::uint8_t g = 255;
  std::uint8_t b = 255;
  std::uint8_t a = 255;
};
static_assert(sizeof(colored_point3f) == 16, "colored_point3f must be 16 bytes");

// Build interleaved VBO vertices from a 3D point cloud.
// In left_mono_texture mode, points are projected into rect_left_mono8 (rect_w x rect_h).
// In rgb_texture mode, points are projected into aligned_rgb24 (rect_w x rect_h x 3).
void build_colored_pointcloud(const std::vector<point3f>& points,
                              cloud_color_mode mode,
                              depth_colormap_mode cmap_mode,
                              float min_m, float max_m,
                              const std::uint8_t* rect_left_mono8,
                              int rect_w, int rect_h,
                              float fx, float fy, float cx, float cy,
                              std::vector<colored_point3f>& out_vertices,
                              const std::uint8_t* aligned_rgb24 = nullptr);

// Build a continuous triangle mesh (vertices + GL_TRIANGLES indices) directly from a rectified
// depth map (width x height), culling triangles across depth discontinuities so foreground and
// background objects remain cleanly separated without stretched rubber-sheet artifacts.
void build_depth_mesh(const float* depth_m, int width, int height,
                      cloud_color_mode mode,
                      depth_colormap_mode cmap_mode,
                      float cmap_min_m, float cmap_max_m,
                      float clip_min_m, float clip_max_m,
                      const std::uint8_t* rect_left_mono8,
                      const std::uint8_t* aligned_rgb24,
                      float fx, float fy, float cx, float cy,
                      int step,
                      std::vector<colored_point3f>& out_vertices,
                      std::vector<std::uint32_t>& out_indices);

// Generate 3D line-segment pairs (2 endpoints per segment) for a horizontal XZ floor grid
// at y = y_level_m (in OpenCV optical coordinates where +Y is down, +Z is forward).
void build_floor_grid_lines(float half_extent_m, float step_m,
                            float y_level_m, float z_center_m,
                            std::vector<point3f>& out_lines);

// Generate 3D line-segment pairs for a camera frustum wireframe in optical coordinates (+Z forward).
void build_frustum_lines(float near_m, float far_m,
                         float hfov_rad, float vfov_rad,
                         std::vector<point3f>& out_lines);

// Project a 3D point through a column-major 4x4 VP matrix to top-left screen coordinates.
bool project_point_to_screen(const point3f& p,
                             const std::array<float, 16>& vp,
                             float vp_x, float vp_y, float vp_w, float vp_h,
                             float& out_sx, float& out_sy, float& out_ndc_z) noexcept;

// Screen-space nearest-point picker within max_radius_px (breaks ties by closest depth).
bool pick_nearest_point_3d(const std::vector<point3f>& points,
                           const std::array<float, 16>& vp,
                           float vp_x, float vp_y, float vp_w, float vp_h,
                           float mouse_x, float mouse_y,
                           float max_radius_px,
                           std::size_t& out_index) noexcept;

// Euclidean distance in meters between two 3D points.
float distance_3d(const point3f& a, const point3f& b) noexcept;

// Snapshot writers (returns true on success).
bool write_pgm(const std::string& path, const std::uint8_t* mono, int w, int h);
bool write_ppm(const std::string& path, const std::uint8_t* rgb24, int w, int h);
bool write_ply(const std::string& path, const std::vector<point3f>& points);

// Synthetic --demo frame generators.
void generate_demo_stereo(int eye_w, int eye_h, double t_sec,
                          std::vector<std::uint8_t>& out_stacked_mono8);
void generate_demo_rgb(int w, int h, double t_sec,
                       std::vector<std::uint8_t>& out_rgb24);
void generate_demo_depth_and_cloud(int w, int h, double t_sec,
                                   std::vector<float>& out_depth_m,
                                   std::vector<point3f>& out_cloud);

}  // namespace wwc_viewer
