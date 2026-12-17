/**
 * @file    vofa_plot.cpp
 * @brief   VOFA+ JustFloat 组帧与发送。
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
    if (count > kMaxVofaChannels)
    {
        count = kMaxVofaChannels;
    }

    uint8_t frame[(kMaxVofaChannels * sizeof(float)) + sizeof(kVofaTail)];
    const uint16_t payload_len = static_cast<uint16_t>(count * sizeof(float));

    std::memcpy(frame, values, payload_len);
    std::memcpy(&frame[payload_len], kVofaTail, sizeof(kVofaTail));

    uart.SendBlocking(frame, static_cast<uint16_t>(payload_len + sizeof(kVofaTail)), 1000U);
}
