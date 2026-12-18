// Minimal thread-safe console logging.
#pragma once

#include <sstream>
#include <string>

namespace g2 {

enum class LogLevel { kDebug = 0, kInfo = 1, kWarn = 2, kError = 3 };

void setLogLevel(LogLevel level);
LogLevel logLevel();
void logMessage(LogLevel level, const std::string& message);

}  // namespace g2

#define G2_LOG_IMPL(level, expr)                         \
  do {                                                   \
    if (static_cast<int>(level) >= static_cast<int>(::g2::logLevel())) { \
      std::ostringstream g2_log_os__;                    \
      g2_log_os__ << expr;                               \
      ::g2::logMessage(level, g2_log_os__.str());        \
    }                                                    \
  } while (0)

#define G2_DEBUG(expr) G2_LOG_IMPL(::g2::LogLevel::kDebug, expr)
#define G2_INFO(expr) G2_LOG_IMPL(::g2::LogLevel::kInfo, expr)
#define G2_WARN(expr) G2_LOG_IMPL(::g2::LogLevel::kWarn, expr)
#define G2_ERROR(expr) G2_LOG_IMPL(::g2::LogLevel::kError, expr)
