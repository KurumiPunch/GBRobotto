/**
 * @file    tool_log.cpp
 * @author  KurumiPunch
 * @brief   Logger 实现：栈上格式化后用 Uart::SendBlocking 阻塞发送。
 * @provides 提供的接口：Logger::Printf() 的实现。
 * @boundary 职责边界：只负责栈上 vsnprintf 格式化并调用 Uart::SendBlocking 发送，超长截断；不做日志分级、缓冲或异步发送。
 * @deps    依赖关系：tool_log.hpp、<cstdarg>、<cstdio>。
 * @usage   使用方法：由 Logger 的使用者通过头文件接口调用 Printf()；底层调用 Uart::SendBlocking，超长内容截断到 159 字节。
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
    /* 实现：准备栈上格式化缓冲区。改变：只分配局部 buf，不修改持久状态。 */
    char buf[160]; /* 栈上缓冲，不跨任务共享；最大发送长度 = sizeof(buf) - 1 */

    /* 实现：收集可变参数并按 printf 格式写入 buf。改变：局部 buf 与格式化长度 len。 */
    va_list args;
    va_start(args, fmt);
    const int len = std::vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    /* 实现：格式化失败或空串时直接返回。改变：无。 */
    if (len <= 0)
    {
        return;
    }

    /* 实现：把超长内容截断到缓冲区上限并阻塞发送。改变：写入 uart_ 的发送缓冲与串口发送状态。 */
    const uint16_t send_len =
        (len >= static_cast<int>(sizeof(buf))) ? static_cast<uint16_t>(sizeof(buf) - 1U) : static_cast<uint16_t>(len);
    uart_.SendBlocking(reinterpret_cast<const uint8_t*>(buf), send_len, 1000U);
}
