/**
 * @file    tool_log.cpp
 * @brief   Logger 实现：栈上格式化后用 Uart::SendBlocking 阻塞发送。
 */

#include "tool_log.hpp"

#include <cstdarg>
#include <cstdio>

/**
 * @brief 格式化并发送调试文本。
 * @param fmt printf 风格的格式字符串。
 * @param ... 按格式字符串填充的可变参数。
 * @note 改变：写入 uart_ 的发送，栈缓冲最长 159 字节，超长截断，阻塞发送超时 1000 ms。
 */
void Logger::Printf(const char* fmt, ...)
{
    char buf[160]; /* 栈上缓冲，不跨任务共享；最大发送长度 = sizeof(buf) - 1 */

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
