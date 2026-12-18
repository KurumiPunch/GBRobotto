/**
 * @file    task_1_ibus.cpp
 * @author  KurumiPunch
 * @brief   题 1：iBus 接收并打印通道值。
 * @provides 提供的接口：Task1_Ibus() 的定义。
 * @boundary 职责边界：只负责从 g_ibus_uart 取帧、解码并限频打印通道值；不初始化串口、不创建队列、不处理控制命令。
 * @deps    依赖关系：tasks/task_1_ibus.hpp、cmsis_os.h、board.hpp、ibus_decoder.hpp、tool_log.hpp。
 * @usage   使用方法：在调度循环中按任务号调用 Task1_Ibus()；调用前需已初始化板级对象并启动 iBus 串口接收队列。
 */

#include "tasks/task_1_ibus.hpp"

#include "cmsis_os.h"

#include "board.hpp"
#include "ibus_decoder.hpp"
#include "tool_log.hpp"

namespace
{
IbusDecoder s_ibus;

/**
 * @brief 获取题 1 使用的共享调试日志对象。
 * @note 改变：首次调用时在 g_uart 上构造静态 Logger。
 */
Logger& GetLogger(void)
{
    /* 实现：首次调用时在 g_uart 上构造调试日志对象。改变：静态局部对象初始化一次，后续复用。 */
    static Logger s_logger(g_uart);
    return s_logger;
}
}  // namespace

/**
 * @brief 题 1：iBus 接收并打印通道值。
 * @note 改变：清空 g_ibus_uart 队列并更新 s_ibus 解析状态与有效帧计数；有新帧时每 200 ms 通过 Logger 打印 14 路通道。
 */
void Task1_Ibus(void)
{
    /* 实现：取出 iBus 串口队列中的所有帧并逐帧解析。改变：更新 s_ibus 的缓冲区、通道值和有效帧计数。 */
    Uart::Frame frame{};
    while (g_ibus_uart.Receive(frame))
    {
        s_ibus.Feed(frame.data, frame.length);
    }

    /* 实现：限制打印频率为最多每 200 ms 一次。改变：满足间隔时更新 s_last_print_tick。 */
    static uint32_t s_last_print_tick = 0U;
    static uint32_t s_last_frame_count = 0U;
    const uint32_t now = osKernelGetTickCount();
    if ((now - s_last_print_tick) < 200U)
    {
        return;
    }
    s_last_print_tick = now;

    /* 实现：仅在解析到新的有效帧时打印。改变：有新帧时更新 s_last_frame_count。 */
    const uint32_t count = s_ibus.FrameCount();
    if (count == s_last_frame_count)
    {
        return;
    }
    s_last_frame_count = count;

    /* 实现：把有效帧计数和 14 路通道值格式化成文本输出。改变：阻塞写入 g_uart 发送缓冲。 */
    GetLogger().Printf("iBUS #%lu: %u %u %u %u %u %u %u %u %u %u %u %u %u %u\r\n", static_cast<unsigned long>(count),
                       static_cast<unsigned>(s_ibus.Channel(0)), static_cast<unsigned>(s_ibus.Channel(1)),
                       static_cast<unsigned>(s_ibus.Channel(2)), static_cast<unsigned>(s_ibus.Channel(3)),
                       static_cast<unsigned>(s_ibus.Channel(4)), static_cast<unsigned>(s_ibus.Channel(5)),
                       static_cast<unsigned>(s_ibus.Channel(6)), static_cast<unsigned>(s_ibus.Channel(7)),
                       static_cast<unsigned>(s_ibus.Channel(8)), static_cast<unsigned>(s_ibus.Channel(9)),
                       static_cast<unsigned>(s_ibus.Channel(10)), static_cast<unsigned>(s_ibus.Channel(11)),
                       static_cast<unsigned>(s_ibus.Channel(12)), static_cast<unsigned>(s_ibus.Channel(13)));
}
