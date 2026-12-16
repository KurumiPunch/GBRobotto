#ifndef __TOOL_LOG_HPP
#define __TOOL_LOG_HPP

#include "bsp_uart_rtos.hpp"

/**
 * @brief 调试口文本输出。
 * @note 输出目标在构造时显式注入，不在内部引用任何全局串口。
 */
class Logger
{
public:
    explicit Logger(Uart& uart)
        : uart_(uart)
    {
    }

    /**
     * @brief 格式化并阻塞发送一行调试文本。
     * @warning 会阻塞到 UART 发送完成，不能在中断里调用。
     */
    void Printf(const char* fmt, ...);

private:
    Uart& uart_;
};

#endif  // __TOOL_LOG_HPP
