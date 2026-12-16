/**
 * @file    ibus_decoder.hpp
 * @brief   iBus 遥控协议解码（纯逻辑，不依赖硬件，可在 PC 上单独测试）。
 *
 * 32 字节一帧：0x20 0x40 + 14 个 16 位小端通道 + 两字节校验和。
 * 它只负责“字节流 → 通道值”，不知道这些字节来自哪个串口。
 */

#ifndef __IBUS_DECODER_HPP
#define __IBUS_DECODER_HPP

#include <cstdint>

class IbusDecoder
{
public:
    static constexpr uint8_t kChannelCount = 14U;
    static constexpr uint8_t kFrameBytes = 32U;

    /**
     * @brief 喂入一段刚收到的字节，按 iBus 帧头/校验和切出有效帧。
     * @param data 数据起始地址
     * @param size 字节数
     * @return 本次至少解析出一帧有效数据时返回 true
     * @note 按字节累积，一帧被拆成多段送进来也能拼回来。
     */
    bool Feed(const uint8_t* data, uint16_t size);

    /**
     * @brief 取最近一次有效帧的通道值，典型范围 1000~2000。
     * @param index 通道号 0~13
     */
    uint16_t Channel(uint8_t index) const { return channels_[index]; }

    /**
     * @brief 已解析的有效帧数，可用来判断遥控链路是否在刷新。
     */
    uint32_t FrameCount() const { return frame_count_; }

private:
    bool ParseFrame();

    uint8_t buffer_[kFrameBytes] = {};
    uint8_t index_ = 0U;
    uint16_t channels_[kChannelCount] = {};
    uint32_t frame_count_ = 0U;
};

#endif  // __IBUS_DECODER_HPP
