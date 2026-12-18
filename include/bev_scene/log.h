#pragma once

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>

namespace bev_scene {
namespace log {

enum Level { kDebug = 0, kInfo = 1, kWarn = 2, kError = 3 };

inline int threshold()
{
  static const int level = [] {
    const char* e = std::getenv("BEV_SCENE_LOG_LEVEL");
    if (!e) return (int)kInfo;
    if (!std::strcmp(e, "debug")) return (int)kDebug;
    if (!std::strcmp(e, "warn")) return (int)kWarn;
    if (!std::strcmp(e, "error")) return (int)kError;
    return (int)kInfo;
  }();
  return level;
}

inline bool enabled(int level) { return level >= threshold(); }

inline std::FILE* stream(int level) { return level >= kWarn ? stderr : stdout; }

inline const char* prefix(int level)
{
  static const char* p[] = {"[DEBUG] ", "[ INFO] ", "[ WARN] ", "[ERROR] "};
  return p[level];
}

}  // namespace log
}  // namespace bev_scene

#define BEV_LOG_IMPL_(level, ...)                                                         \
  do {                                                                                   \
    if (::bev_scene::log::enabled(level)) {                                                \
      std::FILE* bev_log_f_ = ::bev_scene::log::stream(level);                              \
      std::fputs(::bev_scene::log::prefix(level), bev_log_f_);                              \
      std::fprintf(bev_log_f_, __VA_ARGS__);                                              \
      std::fputc('\n', bev_log_f_);                                                       \
    }                                                                                    \
  } while (0)

#define BEV_LOG_DEBUG(...) BEV_LOG_IMPL_(::bev_scene::log::kDebug, __VA_ARGS__)
#define BEV_LOG_INFO(...)  BEV_LOG_IMPL_(::bev_scene::log::kInfo, __VA_ARGS__)
#define BEV_LOG_WARN(...)  BEV_LOG_IMPL_(::bev_scene::log::kWarn, __VA_ARGS__)
#define BEV_LOG_ERROR(...) BEV_LOG_IMPL_(::bev_scene::log::kError, __VA_ARGS__)
