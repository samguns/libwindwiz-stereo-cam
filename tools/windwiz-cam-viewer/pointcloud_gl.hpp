// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "viewer_utils.hpp"

#include <GLFW/glfw3.h>

#include <cstddef>
#include <vector>

namespace wwc_viewer {

struct pointcloud_scene_options {
  bool show_grid = true;
  bool show_frustum = true;
  bool show_axes = true;
  bool show_pivot = false;
  bool render_mesh = false;
  point3f pivot{};
  float point_size = 2.0f;
  float frustum_hfov_rad = 1.15f;
  float frustum_vfov_rad = 0.78f;
  bool has_ruler_a = false;
  bool has_ruler_b = false;
  point3f ruler_a{};
  point3f ruler_b{};
};

// VBO/EBO-backed OpenGL 3D point cloud & solid depth mesh renderer + scene aids.
// Resolves OpenGL VBO entrypoints via glfwGetProcAddress to avoid extra loader dependencies,
// falling back cleanly to client-side vertex arrays if VBO functions are unavailable.
class pointcloud_renderer {
 public:
  void destroy() noexcept {
    if (vbo_ != 0 && fn_delete_buffers_) {
      fn_delete_buffers_(1, &vbo_);
      vbo_ = 0;
    }
    if (ibo_ != 0 && fn_delete_buffers_) {
      fn_delete_buffers_(1, &ibo_);
      ibo_ = 0;
    }
    vbo_capacity_bytes_ = 0;
    ibo_capacity_bytes_ = 0;
    vbo_count_ = 0;
    ibo_count_ = 0;
  }

  void upload(const std::vector<colored_point3f>& vertices) {
    ensure_vbo_procs();
    vbo_count_ = static_cast<GLsizei>(vertices.size());
    ibo_count_ = 0;
    cpu_indices_fallback_.clear();
    if (vbo_count_ == 0) {
      cpu_fallback_.clear();
      return;
    }
    if (has_vbo_) {
      if (vbo_ == 0) {
        fn_gen_buffers_(1, &vbo_);
      }
      const std::size_t bytes = vertices.size() * sizeof(colored_point3f);
      fn_bind_buffer_(k_gl_array_buffer, vbo_);
      if (bytes > vbo_capacity_bytes_) {
        fn_buffer_data_(k_gl_array_buffer, static_cast<std::ptrdiff_t>(bytes),
                        vertices.data(), k_gl_dynamic_draw);
        vbo_capacity_bytes_ = bytes;
      } else {
        fn_buffer_sub_data_(k_gl_array_buffer, 0, static_cast<std::ptrdiff_t>(bytes),
                            vertices.data());
      }
      fn_bind_buffer_(k_gl_array_buffer, 0);
    } else {
      cpu_fallback_ = vertices;
    }
  }

  void upload_mesh(const std::vector<colored_point3f>& vertices,
                   const std::vector<std::uint32_t>& indices) {
    upload(vertices);
    ibo_count_ = static_cast<GLsizei>(indices.size());
    if (ibo_count_ == 0 || vbo_count_ == 0) {
      cpu_indices_fallback_.clear();
      return;
    }
    if (has_vbo_) {
      if (ibo_ == 0) {
        fn_gen_buffers_(1, &ibo_);
      }
      const std::size_t bytes = indices.size() * sizeof(std::uint32_t);
      fn_bind_buffer_(k_gl_element_array_buffer, ibo_);
      if (bytes > ibo_capacity_bytes_) {
        fn_buffer_data_(k_gl_element_array_buffer, static_cast<std::ptrdiff_t>(bytes),
                        indices.data(), k_gl_dynamic_draw);
        ibo_capacity_bytes_ = bytes;
      } else {
        fn_buffer_sub_data_(k_gl_element_array_buffer, 0, static_cast<std::ptrdiff_t>(bytes),
                            indices.data());
      }
      fn_bind_buffer_(k_gl_element_array_buffer, 0);
    } else {
      cpu_indices_fallback_ = indices;
    }
  }

  void render(int fb_x, int fb_y, int fb_w, int fb_h,
              const orbit_camera& cam,
              const pointcloud_scene_options& opts) {
    if (fb_w <= 0 || fb_h <= 0) return;

    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glEnable(GL_SCISSOR_TEST);
    glScissor(fb_x, fb_y, fb_w, fb_h);
    glViewport(fb_x, fb_y, fb_w, fb_h);

    glClearColor(0.07f, 0.085f, 0.11f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // Subtle RealSense-style dark slate vertical gradient backdrop
    glDisable(GL_DEPTH_TEST);
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glBegin(GL_QUADS);
    glColor3f(0.065f, 0.080f, 0.105f); glVertex2f(-1.0f, -1.0f); glVertex2f(1.0f, -1.0f);
    glColor3f(0.110f, 0.135f, 0.175f); glVertex2f(1.0f, 1.0f);   glVertex2f(-1.0f, 1.0f);
    glEnd();
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_LINE_SMOOTH);
    glHint(GL_LINE_SMOOTH_HINT, GL_NICEST);

    const float aspect = static_cast<float>(fb_w) / static_cast<float>(fb_h);
    const auto vp = cam.view_proj_matrix(aspect);

    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadMatrixf(vp.data());
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();

    // 1. Floor grid (1 m spacing at y = +0.5 m below optical axis)
    if (opts.show_grid) {
      if (grid_lines_.empty()) {
        build_floor_grid_lines(5.0f, 1.0f, 0.5f, 3.0f, grid_lines_);
      }
      glLineWidth(1.0f);
      glColor4f(0.32f, 0.39f, 0.48f, 0.45f);
      glEnableClientState(GL_VERTEX_ARRAY);
      glVertexPointer(3, GL_FLOAT, sizeof(point3f), grid_lines_.data());
      glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(grid_lines_.size()));
      glDisableClientState(GL_VERTEX_ARRAY);
    }

    // 2. Camera frustum wireframe (origin -> 0.5 m optical plane)
    if (opts.show_frustum) {
      build_frustum_lines(0.08f, 0.50f, opts.frustum_hfov_rad, opts.frustum_vfov_rad,
                          frustum_lines_);
      glLineWidth(1.5f);
      glColor4f(0.0f, 0.66f, 0.91f, 0.85f);
      glEnableClientState(GL_VERTEX_ARRAY);
      glVertexPointer(3, GL_FLOAT, sizeof(point3f), frustum_lines_.data());
      glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(frustum_lines_.size()));
      glDisableClientState(GL_VERTEX_ARRAY);
    }

    // 3. Coordinate axes gizmo at camera origin (0.3 m)
    if (opts.show_axes) {
      glLineWidth(2.0f);
      glBegin(GL_LINES);
      glColor3f(0.95f, 0.28f, 0.28f); glVertex3f(0, 0, 0); glVertex3f(0.3f, 0, 0);
      glColor3f(0.28f, 0.92f, 0.42f); glVertex3f(0, 0, 0); glVertex3f(0, 0.3f, 0);
      glColor3f(0.18f, 0.62f, 1.0f);  glVertex3f(0, 0, 0); glVertex3f(0, 0, 0.3f);
      glEnd();
    }

    // 3b. Subtle 3D orbit pivot indicator while orbiting/panning
    if (opts.show_pivot) {
      const float s = 0.06f;
      const auto& p = opts.pivot;
      glLineWidth(1.5f);
      glBegin(GL_LINES);
      glColor4f(0.0f, 0.78f, 1.0f, 0.85f);
      glVertex3f(p.x - s, p.y, p.z); glVertex3f(p.x + s, p.y, p.z);
      glVertex3f(p.x, p.y - s, p.z); glVertex3f(p.x, p.y + s, p.z);
      glVertex3f(p.x, p.y, p.z - s); glVertex3f(p.x, p.y, p.z + s);
      glEnd();
    }

    // 4. Solid depth mesh or Point cloud (VBO/EBO or client array fallback)
    if (vbo_count_ > 0) {
      glEnableClientState(GL_VERTEX_ARRAY);
      glEnableClientState(GL_COLOR_ARRAY);
      const bool draw_mesh = (opts.render_mesh && ibo_count_ > 0);
      if (has_vbo_ && vbo_ != 0) {
        fn_bind_buffer_(k_gl_array_buffer, vbo_);
        glVertexPointer(3, GL_FLOAT, sizeof(colored_point3f),
                        reinterpret_cast<const void*>(offsetof(colored_point3f, x)));
        glColorPointer(3, GL_UNSIGNED_BYTE, sizeof(colored_point3f),
                       reinterpret_cast<const void*>(offsetof(colored_point3f, r)));
        if (draw_mesh && ibo_ != 0) {
          fn_bind_buffer_(k_gl_element_array_buffer, ibo_);
          glDrawElements(GL_TRIANGLES, ibo_count_, GL_UNSIGNED_INT, nullptr);
          fn_bind_buffer_(k_gl_element_array_buffer, 0);
        } else {
          glPointSize(opts.point_size);
          glDrawArrays(GL_POINTS, 0, vbo_count_);
        }
        fn_bind_buffer_(k_gl_array_buffer, 0);
      } else if (!cpu_fallback_.empty()) {
        glVertexPointer(3, GL_FLOAT, sizeof(colored_point3f), &cpu_fallback_[0].x);
        glColorPointer(3, GL_UNSIGNED_BYTE, sizeof(colored_point3f), &cpu_fallback_[0].r);
        if (draw_mesh && !cpu_indices_fallback_.empty()) {
          glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(cpu_indices_fallback_.size()),
                         GL_UNSIGNED_INT, cpu_indices_fallback_.data());
        } else {
          glPointSize(opts.point_size);
          glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(cpu_fallback_.size()));
        }
      }
      glDisableClientState(GL_COLOR_ARRAY);
      glDisableClientState(GL_VERTEX_ARRAY);
    }

    // 5. Optional 2-point 3D distance ruler overlay
    if (opts.has_ruler_a) {
      glDisable(GL_DEPTH_TEST);
      glPointSize(10.0f);
      glBegin(GL_POINTS);
      glColor3f(1.0f, 0.90f, 0.15f);
      glVertex3f(opts.ruler_a.x, opts.ruler_a.y, opts.ruler_a.z);
      if (opts.has_ruler_b) {
        glColor3f(1.0f, 0.45f, 0.15f);
        glVertex3f(opts.ruler_b.x, opts.ruler_b.y, opts.ruler_b.z);
      }
      glEnd();
      if (opts.has_ruler_b) {
        glLineWidth(2.5f);
        glBegin(GL_LINES);
        glColor3f(1.0f, 0.85f, 0.20f);
        glVertex3f(opts.ruler_a.x, opts.ruler_a.y, opts.ruler_a.z);
        glVertex3f(opts.ruler_b.x, opts.ruler_b.y, opts.ruler_b.z);
        glEnd();
      }
      glEnable(GL_DEPTH_TEST);
    }

    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    glPopAttrib();
  }

 private:
  static constexpr GLenum k_gl_array_buffer = 0x8892;
  static constexpr GLenum k_gl_element_array_buffer = 0x8893;
  static constexpr GLenum k_gl_dynamic_draw = 0x88E8;

  using pfn_gen_buffers = void (*)(GLsizei, GLuint*);
  using pfn_delete_buffers = void (*)(GLsizei, const GLuint*);
  using pfn_bind_buffer = void (*)(GLenum, GLuint);
  using pfn_buffer_data = void (*)(GLenum, std::ptrdiff_t, const void*, GLenum);
  using pfn_buffer_sub_data = void (*)(GLenum, std::ptrdiff_t, std::ptrdiff_t, const void*);

  void ensure_vbo_procs() noexcept {
    if (procs_checked_) return;
    procs_checked_ = true;
    fn_gen_buffers_ = reinterpret_cast<pfn_gen_buffers>(glfwGetProcAddress("glGenBuffers"));
    fn_delete_buffers_ = reinterpret_cast<pfn_delete_buffers>(glfwGetProcAddress("glDeleteBuffers"));
    fn_bind_buffer_ = reinterpret_cast<pfn_bind_buffer>(glfwGetProcAddress("glBindBuffer"));
    fn_buffer_data_ = reinterpret_cast<pfn_buffer_data>(glfwGetProcAddress("glBufferData"));
    fn_buffer_sub_data_ =
        reinterpret_cast<pfn_buffer_sub_data>(glfwGetProcAddress("glBufferSubData"));
    has_vbo_ = (fn_gen_buffers_ && fn_delete_buffers_ && fn_bind_buffer_ &&
                fn_buffer_data_ && fn_buffer_sub_data_);
  }

  bool procs_checked_ = false;
  bool has_vbo_ = false;
  pfn_gen_buffers fn_gen_buffers_ = nullptr;
  pfn_delete_buffers fn_delete_buffers_ = nullptr;
  pfn_bind_buffer fn_bind_buffer_ = nullptr;
  pfn_buffer_data fn_buffer_data_ = nullptr;
  pfn_buffer_sub_data fn_buffer_sub_data_ = nullptr;

  GLuint vbo_ = 0;
  GLuint ibo_ = 0;
  std::size_t vbo_capacity_bytes_ = 0;
  std::size_t ibo_capacity_bytes_ = 0;
  GLsizei vbo_count_ = 0;
  GLsizei ibo_count_ = 0;
  std::vector<colored_point3f> cpu_fallback_;
  std::vector<std::uint32_t> cpu_indices_fallback_;
  std::vector<point3f> grid_lines_;
  std::vector<point3f> frustum_lines_;
};

}  // namespace wwc_viewer
