/**
 * @file    bsp_uart_rtos.cpp
 * @brief   串口 DMA 收发实现。
 */

#include "bsp_uart_rtos.hpp"
#include "cstring"

/**
 * @brief 绑定接收队列并启动 DMA 空闲接收。
 * @param rx_queue 接收帧队列句柄，收到的帧会投递到该队列。
 * @note 改变：rx_queue_ 指向 rx_queue，启动 32 字节 DMA 空闲接收。
 */
void Uart::Init(osMessageQueueId_t rx_queue)
{
    rx_queue_ = rx_queue;
    HAL_UARTEx_ReceiveToIdle_DMA(huart_, rx_buf_, kUartFrameBytes);
}

/**
 * @brief 通过 DMA 发送一段字节。
 * @param data 待发送数据的首地址。
 * @param size 要发送的字节数。
 * @note 改变：启动一次 DMA 发送。
 */
void Uart::Send(const uint8_t* data, uint16_t size)
{
    HAL_UART_Transmit_DMA(huart_, data, size);
}

/**
 * @brief 阻塞发送一段字节。
 * @param data 待发送数据的首地址。
 * @param size 要发送的字节数。
 * @param timeout_ms 阻塞等待发送完成的最大时间，单位 ms。
 * @note 改变：阻塞发送，直到完成或超时。
 */
void Uart::SendBlocking(const uint8_t* data, uint16_t size, uint32_t timeout_ms)
{
    HAL_UART_Transmit(huart_, data, size, timeout_ms);
}

/**
 * @brief 从接收队列取一帧。
 * @param frame 接收帧的输出缓冲区，取到帧时写入。
 * @note 改变：成功时写入 frame 并返回 true，队列为空时返回 false。
 */
bool Uart::Receive(Frame& frame)
{
    return osMessageQueueGet(rx_queue_, &frame, nullptr, 0U) == osOK;
}

/**
 * @brief 接收事件处理：忽略半传输，整帧入队并重启接收。
 * @param size 本次回调收到的字节数，作为帧长度写入队列。
 * @note 改变：忽略 DMA 半传输；有效帧拷贝进队列，并重挂 32 字节 DMA 接收。
 */
void Uart::OnRxEvent(uint16_t size)
{
    /* 忽略 DMA 半传输回调，等整帧收完 */
    if (HAL_UARTEx_GetRxEventType(huart_) == HAL_UART_RXEVENT_HT)
    {
        return;
    }

    /* 整帧入队后重启接收 */
    Frame frame{};
    frame.length = static_cast<uint8_t>(size);
    std::memcpy(frame.data, rx_buf_, size);

    osMessageQueuePut(rx_queue_, &frame, 0, 0);
    HAL_UARTEx_ReceiveToIdle_DMA(huart_, rx_buf_, kUartFrameBytes);
}
