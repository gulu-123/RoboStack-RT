#pragma once
#include <sys/statvfs.h>

#include <cstdint>
#include <filesystem>
#include <system_error>
namespace robostack::blackbox {
/// Available bytes for an unprivileged writer, excluding reserved blocks.
inline std::uint64_t available(const std::filesystem::path& path) {
  struct statvfs s {};
  if (::statvfs(path.c_str(), &s))
    throw std::system_error(errno, std::generic_category(), "statvfs");
  return static_cast<std::uint64_t>(s.f_bavail) * s.f_frsize;
}
/// Never remove a previous incident to make room.
inline bool enough(std::uint64_t bytes, std::uint64_t floor = 1ULL << 30) {
  return bytes >= floor;
}
}  // namespace robostack::blackbox
