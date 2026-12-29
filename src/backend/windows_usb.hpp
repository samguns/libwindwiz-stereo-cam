// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <charconv>
#include <windows.h>
#include <objbase.h>
#include <cfgmgr32.h>
#include <devpkey.h>
#include <string>
#include <cstdint>

namespace wwc::detail::win_usb {
inline std::wstring wide_path(const std::string& path) {
  std::wstring result(path.size(), L' ');
  result.resize(MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, path.data(),
                                    int(path.size()), result.data(), int(result.size())));
  return result;
}

// Resolve both camera and vendor interfaces to the physical composite parent.
inline std::string parent(const std::wstring& link, std::uint16_t* product = nullptr) {
  char id[MAX_DEVICE_ID_LEN]{};
  DEVPROPTYPE type{};
  wchar_t instance[MAX_DEVICE_ID_LEN]{};
  ULONG size = sizeof(instance);
  if (CM_Get_Device_Interface_PropertyW(link.c_str(), &DEVPKEY_Device_InstanceId,
      &type, reinterpret_cast<PBYTE>(instance), &size, 0) != CR_SUCCESS) return {};
  DEVINST dev{};
  if (CM_Locate_DevNodeW(&dev, instance, 0) != CR_SUCCESS) return {};
  for (int i = 0; i < 4; ++i) {
    if (CM_Get_Device_IDA(dev, id, MAX_DEVICE_ID_LEN, 0) != CR_SUCCESS) break;
    constexpr char prefix[] = "USB\\VID_0403&PID_";
    constexpr auto offset = sizeof(prefix) - 1;
    if (_strnicmp(id, prefix, offset) == 0 && id[offset + 4] == '\\') {
      std::uint16_t pid{};
      const auto end = id + offset + 4;
      const auto parsed = std::from_chars(id + offset, end, pid, 16);
      if (parsed.ec != std::errc{} || parsed.ptr != end) return {};
      if (product) *product = pid;
      return id;
    }
    DEVINST next{};
    if (CM_Get_Parent(&next, dev, 0) != CR_SUCCESS) break;
    dev = next;
  }
  return {};
}
}  // namespace wwc::detail::win_usb
