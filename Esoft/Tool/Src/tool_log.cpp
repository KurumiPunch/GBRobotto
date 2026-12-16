#include "tool_log.hpp"

#include <cstdarg>
#include <cstdio>

void Logger::Printf(const char* fmt, ...)
{
    char buf[160];

    va_list args;
    va_start(args, fmt);
    const int len = std::vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if (len <= 0)
    {
        return;
    }

    const uint16_t send_len = (len >= static_cast<int>(sizeof(buf)))
                                ? static_cast<uint16_t>(sizeof(buf) - 1U)
                                : static_cast<uint16_t>(len);
    uart_.SendBlocking(reinterpret_cast<const uint8_t*>(buf), send_len, 1000U);
}
