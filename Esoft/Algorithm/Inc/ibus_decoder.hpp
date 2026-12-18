/**
 * @file    ibus_decoder.hpp
 * @author  KurumiPunch
 * @brief   iBus 遥控协议解码（32 字节帧，纯逻辑）。
 * @provides 提供的接口：IbusDecoder 类的 kChannelCount、kFrameBytes、Feed()、Channel()、FrameCount() 接口。
 * @boundary 职责边界：只负责 32 字节 iBus 帧的头识别、校验和计算和 14 路通道提取；不依赖 UART、队列和硬件。
 * @deps    依赖关系：<cstdint>。
 * @usage   使用方法：在需要解析 iBus 字节流的代码中创建 IbusDecoder 对象，收到数据块后调用 Feed(data, len)，
 *          再通过 Channel(0..13) 与 FrameCount() 读取结果；不依赖硬件，可独立测试或复用。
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
     * @brief 喂入一段字节，按帧头与校验和解析有效帧。
     * @param data 待解析的字节缓冲区首地址。
     * @param size 缓冲区内的字节数。
     * @note 改变：更新 buffer_ 与 index_；解析到有效帧时更新 channels_、frame_count_ 并返回 true。
     */
    bool Feed(const uint8_t* data, uint16_t size);

    /**
     * @brief 读取最近一次有效帧的通道值。
     * @param index 通道下标，范围 0–13。
     * @note 无，只读返回。
     */
    uint16_t Channel(uint8_t index) const { return channels_[index]; }

    /**
     * @brief 返回已解析的有效帧数。
     * @note 无，只读返回。
     */
    uint32_t FrameCount() const { return frame_count_; }

private:
    /**
     * @brief 校验并提取缓冲区中的一帧数据。
     * @note 改变：校验通过时更新 channels_、frame_count_ 并返回 true；失败时不更新并返回 false。
     */
    bool ParseFrame();

    uint8_t buffer_[kFrameBytes] = {};
    uint8_t index_ = 0U;
    uint16_t channels_[kChannelCount] = {};
    uint32_t frame_count_ = 0U;
};

#endif  // __IBUS_DECODER_HPP
