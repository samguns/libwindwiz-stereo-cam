// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <GLFW/glfw3.h>

#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F
#endif

#include <cstdint>

namespace wwc_viewer {

class gl_texture {
 public:
  gl_texture() = default;
  ~gl_texture() { destroy(); }
  gl_texture(const gl_texture&) = delete;
  gl_texture& operator=(const gl_texture&) = delete;

  void upload_rgb24(const std::uint8_t* rgb24, int w, int h) {
    if (!rgb24 || w <= 0 || h <= 0) return;
    if (id_ == 0) {
      glGenTextures(1, &id_);
      glBindTexture(GL_TEXTURE_2D, id_);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    } else {
      glBindTexture(GL_TEXTURE_2D, id_);
    }
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    if (w != width_ || h != height_) {
      glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, w, h, 0, GL_RGB, GL_UNSIGNED_BYTE, rgb24);
      width_ = w;
      height_ = h;
    } else {
      glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, rgb24);
    }
    glBindTexture(GL_TEXTURE_2D, 0);
  }

  void destroy() {
    if (id_ != 0) {
      glDeleteTextures(1, &id_);
      id_ = 0;
    }
    width_ = 0;
    height_ = 0;
  }

  GLuint id() const noexcept { return id_; }
  int width() const noexcept { return width_; }
  int height() const noexcept { return height_; }
  bool valid() const noexcept { return id_ != 0 && width_ > 0 && height_ > 0; }

 private:
  GLuint id_ = 0;
  int width_ = 0;
  int height_ = 0;
};

}  // namespace wwc_viewer
