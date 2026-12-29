// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <string>

namespace wwc_viewer {

enum class language { en, zh };

struct language_request {
  bool specified = false;
  std::string raw;
};

void set_language(language lang);
language current_language();

// Lookup by the English operator string. Missing Chinese entries fall back to English.
const char* tr(const char* english);
std::string tr_id(const char* english, const char* stable_id);
std::string translate_status(const std::string& english);

bool parse_language_token(const std::string& token, language& out);
language language_from_locale(const std::string& locale);
language detect_system_language();

std::string language_preference_path();
bool load_language_preference(language& out, const std::string& path = {});
bool save_language_preference(language lang, const std::string& path = {});

language resolve_startup_language(const language_request& req, bool* unsupported_out = nullptr);
const char* language_code(language lang);

void set_cjk_font_available(bool available);
bool cjk_font_available();

}  // namespace wwc_viewer
