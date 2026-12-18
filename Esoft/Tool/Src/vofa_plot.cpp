/**
 * @file    vofa_plot.cpp
 * @author  KurumiPunch
 * @brief   VOFA+ JustFloat 组帧与发送。
 * @provides 提供的接口：Vofa_SendFloats() 的实现。
 * @boundary 职责边界：只负责把浮点数组和 JustFloat 帧尾拼装后阻塞发送；不负责数据采集和通道数配置。
 * @deps    依赖关系：vofa_plot.hpp、<cstring>。
 * @usage   使用方法：由调用方通过 vofa_plot.hpp 调用 Vofa_SendFloats()；每次调用会阻塞发送，建议在低频监视周期内使用，不要在中断中调用。
 */

#include "vofa_plot.hpp"

#include <cstring>

namespace
{
constexpr uint8_t kMaxVofaChannels = 8U;
constexpr uint8_t kVofaTail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};
}

/**
 * @brief 组帧并发送浮点通道数据。
 * @param uart 数据发送使用的串口对象。
 * @param values 浮点通道值数组首地址。
 * @param count 通道数量，最多 8 个。
 * @note 改变：最多 8 通道拷贝进栈帧并追加 00 00 80 7F 帧尾，阻塞写入 uart（超时 1000 ms）。
 */
void Vofa_SendFloats(Uart& uart, const float* values, uint8_t count)
{
    /* 最多 8 通道 */
    /* 实现：把通道数限制在 kMaxVofaChannels 内。改变：局部 count。 */
    if (count > kMaxVofaChannels)
    {
        count = kMaxVofaChannels;
    }

    /* 实现：在栈上创建帧缓冲并计算浮点载荷长度。改变：局部 frame 与 payload_len。 */
    uint8_t frame[(kMaxVofaChannels * sizeof(float)) + sizeof(kVofaTail)];
    const uint16_t payload_len = static_cast<uint16_t>(count * sizeof(float));

    /* 实现：拷贝浮点通道数据并在帧尾追加 JustFloat 结束符。改变：局部 frame 内容。 */
    std::memcpy(frame, values, payload_len);
    std::memcpy(&frame[payload_len], kVofaTail, sizeof(kVofaTail));

    /* 实现：把整帧数据阻塞写入指定串口。改变：uart 的发送缓冲与串口发送状态。 */
    uart.SendBlocking(frame, static_cast<uint16_t>(payload_len + sizeof(kVofaTail)), 1000U);
}
