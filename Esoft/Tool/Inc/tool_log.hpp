/**
 * @file    tool_log.hpp
 * @author  KurumiPunch
 * @brief   调试文本输出工具：把格式化字符串交给指定 Uart 阻塞发送。
 * @provides 提供的接口：Logger 类的构造函数和 Printf() 变参格式化输出接口。
 * @boundary 职责边界：只负责把调试文本格式化后通过指定 Uart 阻塞发送；不做接收、协议解析、队列缓存或串口初始化。
 * @deps    依赖关系：bsp_uart_rtos.hpp。
 * @usage   使用方法：在需要调试文本输出的位置构造 Logger 对象并注入串口（如 Logger log(uart);），然后调用 log.Printf(...)；输出是阻塞发送，适合低频日志，不适合高频实时波形。
 */

#ifndef __TOOL_LOG_HPP
#define __TOOL_LOG_HPP

#include "bsp_uart_rtos.hpp"

/** @brief 调试文本输出。 */
class Logger
{
public:
    /**
     * @brief 构造并绑定输出串口。
     * @param uart 调试文本输出使用的串口对象。
     * @note 改变：保存 Uart 引用，不发送数据。
     */
    explicit Logger(Uart& uart)
        : uart_(uart)
    {
    }

    /**
     * @brief 格式化并阻塞发送调试文本。
     * @param fmt printf 风格的格式字符串。
     * @param ... 按格式字符串填充的可变参数。
     * @note 改变：写入 uart_ 的发送，栈缓冲最长 159 字节，超长截断。
     */
    void Printf(const char* fmt, ...);

private:
    Uart& uart_;
};

#endif  // __TOOL_LOG_HPP
