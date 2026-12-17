/**
 * @file    ibus_decoder.cpp
 * @brief   iBus 协议解码实现。
 */

#include "ibus_decoder.hpp"

namespace
{
constexpr uint8_t kHeader0 = 0x20U;
constexpr uint8_t kHeader1 = 0x40U;
constexpr uint8_t kChecksumOffset = 30U;
constexpr uint16_t kChecksumInit = 0xFFFFU;
}  // namespace

/**
 * @brief 喂入一段字节，按帧头与校验和解析有效帧。
 * @param data 待解析的字节缓冲区首地址。
 * @param size 缓冲区内的字节数。
 * @note 改变：更新 buffer_/index_；有效帧更新 channels_ 与 frame_count_，并返回是否至少解析出一帧。
 */
bool IbusDecoder::Feed(const uint8_t* data, uint16_t size)
{
    bool parsed = false;

    for (uint16_t i = 0U; i < size; ++i)
    {
        const uint8_t byte = data[i];
        if (index_ == 0U)
        {
            if (byte == kHeader0)
            {
                buffer_[index_++] = byte;
            }
        }
        else if (index_ == 1U)
        {
            if (byte == kHeader1)
            {
                buffer_[index_++] = byte;
            }
            else if (byte != kHeader0)
            {
                index_ = 0U;
            }
        }
        else
        {
            buffer_[index_++] = byte;
            if (index_ >= kFrameBytes)
            {
                if (ParseFrame())
                {
                    parsed = true;
                }
                index_ = 0U;
            }
        }
    }

    return parsed;
}

/**
 * @brief 校验并提取缓冲区中的一帧数据。
 * @note 改变：校验通过时更新 channels_、frame_count_ 并返回 true；失败时不更新。
 */
bool IbusDecoder::ParseFrame()
{
    uint16_t sum = kChecksumInit;
    for (uint8_t i = 2U; i < kChecksumOffset; ++i)
    {
        sum = static_cast<uint16_t>(sum - buffer_[i]);
    }

    const uint16_t expect =
        static_cast<uint16_t>(buffer_[kChecksumOffset]) |
        static_cast<uint16_t>(static_cast<uint16_t>(buffer_[kChecksumOffset + 1U]) << 8U);
    if (sum != expect)
    {
        return false;
    }

    for (uint8_t i = 0U; i < kChannelCount; ++i)
    {
        channels_[i] = static_cast<uint16_t>(buffer_[2U + i * 2U]) |
                       static_cast<uint16_t>(static_cast<uint16_t>(buffer_[3U + i * 2U]) << 8U);
    }
    ++frame_count_;
    return true;
}
