/**
 * @file    bsp_uart_rtos.hpp
 * @author  KurumiPunch
 * @brief   串口：DMA + 空闲中断收帧，按帧投递到队列。
 * @provides 提供的接口：kUartFrameBytes、Uart::Frame、Uart 类的构造函数以及 Init()/Service()/Send()/SendBlocking()/Receive()/OnRxEvent()/Handle() 接口。
 * @boundary 职责边界：只封装单路 UART 的 DMA 空闲中断收帧、队列投递和收发操作；不做协议解析、不配置引脚与时钟。
 * @deps    依赖关系：<cstdint>、stm32f4xx_hal.h、cmsis_os2.h。
 * @usage   使用方法：在需要串口收发的代码中用 UART_HandleTypeDef* 构造 Uart；调用 Init(queue) 绑定接收队列后即可用 Receive()/Send()/SendBlocking()；
 *          HAL 接收事件回调中需先匹配 Handle() 再调用 OnRxEvent()。
 */

#ifndef __BSP_UART_RTOS_H__
#define __BSP_UART_RTOS_H__

#include <cstdint>

#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"

/** 单帧最大字节数。 */
constexpr uint16_t kUartFrameBytes = 32;

/** @brief 一路串口收发封装。 */
class Uart
{
public:
    /**
     * @brief 构造串口对象，只保存句柄。
     * @param huart 底层 UART 句柄，后续收发都通过该外设进行。
     * @note 改变：保存 huart 指针，不启动外设。
     */
    constexpr Uart(UART_HandleTypeDef* huart)
        : huart_(huart)
    {
    }

    /** @brief 一帧接收数据。 */
    struct Frame
    {
        uint8_t length;
        uint8_t data[kUartFrameBytes];
    };

    /**
     * @brief 绑定接收队列并启动 DMA 空闲接收。
     * @param rx_queue 接收帧队列句柄，收到的帧会投递到该队列。
     * @note 改变：rx_queue_ 指向 rx_queue，并启动 32 字节 DMA 空闲接收。
     */
    void Init(osMessageQueueId_t rx_queue);

    /**
     * @brief 接收通道自愈：接收状态空闲时重新挂上 DMA 空闲接收。
     * @note 改变：仅当 huart_->RxState 为 READY 时重启 32 字节 DMA 接收；其他状态不做修改。
     */
    void Service(void);

    /**
     * @brief 通过 DMA 发送一段字节。
     * @param data 待发送数据的首地址。
     * @param size 要发送的字节数。
     * @note 改变：启动一次 DMA 发送，不阻塞等待完成。
     */
    void Send(const uint8_t* data, uint16_t size);

    /**
     * @brief 阻塞发送一段字节。
     * @param data 待发送数据的首地址。
     * @param size 要发送的字节数。
     * @param timeout_ms 阻塞等待发送完成的最大时间，单位 ms。
     * @note 改变：阻塞发送数据，直到发送完成或超时。
     */
    void SendBlocking(const uint8_t* data, uint16_t size, uint32_t timeout_ms);

    /**
     * @brief 从接收队列取一帧。
     * @param frame 接收帧的输出缓冲区，取到帧时写入。
     * @note 改变：取到帧时写入 frame 并返回 true，队列为空时不修改 frame 并返回 false。
     */
    bool Receive(Frame& frame);

    /**
     * @brief 接收事件处理，将整帧放入队列并重启接收。
     * @param size 本次回调收到的字节数，作为帧长度写入队列。
     * @note 改变：忽略半传输事件；有效帧写入队列并重挂 DMA 接收。
     */
    void OnRxEvent(uint16_t size);

    /**
     * @brief 返回底层 UART 句柄。
     * @note 无，只读返回。
     */
    UART_HandleTypeDef* Handle(void) const { return huart_; }

private:
    UART_HandleTypeDef* huart_;
    osMessageQueueId_t rx_queue_ = nullptr;
    uint8_t rx_buf_[kUartFrameBytes] = {};
};

#endif
