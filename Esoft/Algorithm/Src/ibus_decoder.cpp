/**
 * @file    ibus_decoder.cpp
 * @author  KurumiPunch
 * @brief   iBus 协议解码实现。
 * @provides 提供的接口：IbusDecoder::Feed() 与私有 IbusDecoder::ParseFrame() 的实现（Channel()/FrameCount() 为头文件内联）。
 * @boundary 职责边界：只负责 iBus 字节流状态机、校验和验证和通道值提取；不做串口收发和任务调度。
 * @deps    依赖关系：ibus_decoder.hpp。
 * @usage   使用方法：由 IbusDecoder 的使用者通过头文件接口调用 Feed() 触发；无需直接调用 ParseFrame()；
 *          输入应为连续字节流，帧格式为 0x20 0x40 + 14 路小端通道 + 校验和。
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
    /* 实现：记录本批次是否解析到至少一帧有效数据。改变：只初始化局部 parsed。 */
    bool parsed = false;

    /* 实现：逐字节扫描输入数据并推进帧状态机。改变：循环索引 i；后续会更新 buffer_/index_。 */
    for (uint16_t i = 0U; i < size; ++i)
    {
        const uint8_t byte = data[i];
        /* 实现：等待帧头第一个字节 0x20。改变：匹配时写入 buffer_[0] 并把 index_ 推进到 1。 */
        if (index_ == 0U)
        {
            if (byte == kHeader0)
            {
                buffer_[index_++] = byte;
            }
        }
        /* 实现：等待帧头第二个字节 0x40；遇到 0x20 则重置后继续等。改变：index_ 与 buffer_[1]。 */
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
        /* 实现：收满 32 字节后尝试解析一帧；解析完清空帧索引。改变：buffer_/index_，有效时由 ParseFrame 更新通道与计数。 */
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

    /* 实现：返回本批次是否至少解析出一帧有效帧。改变：无，只返回局部 parsed。 */
    return parsed;
}

/**
 * @brief 校验并提取缓冲区中的一帧数据。
 * @note 改变：校验通过时更新 channels_、frame_count_ 并返回 true；失败时不更新。
 */
bool IbusDecoder::ParseFrame()
{
    /* 实现：从第 3 字节到第 30 字节累加并计算校验和。改变：局部 sum，不修改成员。 */
    uint16_t sum = kChecksumInit;
    for (uint8_t i = 2U; i < kChecksumOffset; ++i)
    {
        sum = static_cast<uint16_t>(sum - buffer_[i]);
    }

    /* 实现：读取帧尾两字节的期望校验和并比较。改变：仅局部 expect；校验失败时返回 false 且不更新成员。 */
    const uint16_t expect = static_cast<uint16_t>(buffer_[kChecksumOffset]) |
                            static_cast<uint16_t>(static_cast<uint16_t>(buffer_[kChecksumOffset + 1U]) << 8U);
    if (sum != expect)
    {
        return false;
    }

    /* 实现：把 14 路通道按小端顺序提取到 channels_，并累加有效帧计数。改变：channels_ 与 frame_count_。 */
    for (uint8_t i = 0U; i < kChannelCount; ++i)
    {
        channels_[i] = static_cast<uint16_t>(buffer_[2U + i * 2U]) |
                       static_cast<uint16_t>(static_cast<uint16_t>(buffer_[3U + i * 2U]) << 8U);
    }
    ++frame_count_;
    return true;
}
