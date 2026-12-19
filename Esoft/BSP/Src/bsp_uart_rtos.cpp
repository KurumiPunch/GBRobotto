/**
 * @file    bsp_uart_rtos.cpp
 * @author  KurumiPunch
 * @brief   串口 DMA 收发实现。
 * @provides 提供的接口：Uart::Init/Service/Send/SendBlocking/Receive/OnRxEvent 的实现。
 * @boundary 职责边界：只负责 HAL UART/DMA 收发、空闲事件成帧和消息队列读写；不解释帧内容，不管理业务队列的生命周期。
 * @deps    依赖关系：bsp_uart_rtos.hpp、<cstring>，并通过头文件使用 HAL 与 CMSIS-RTOS2。
 * @usage   使用方法：由 Uart 的使用者通过头文件接口间接调用；构造后先 Init(queue)，HAL 接收回调经 Handle() 匹配后进入 OnRxEvent()；
 *          使用前需为对应串口开启 DMA 接收（Normal 模式）和全局中断。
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
    /* 实现：保存接收队列句柄，供中断回调投递帧。改变：rx_queue_。 */
    rx_queue_ = rx_queue;
    /* 实现：启动 32 字节 DMA 空闲接收。改变：huart_ 的接收状态与 DMA 通道。 */
    HAL_UARTEx_ReceiveToIdle_DMA(huart_, rx_buf_, kUartFrameBytes);
}

/**
 * @brief 接收通道自愈：接收状态空闲时重新挂上 DMA 空闲接收。
 * @note 改变：仅当 huart_->RxState 为 READY 时重启 32 字节 DMA 接收；其他状态不做修改。
 */
void Uart::Service(void)
{
    /* 实现：回调里重挂 DMA 时可能因发送占用 HAL Lock 失败，这里补挂。改变：huart_ 的接收状态与 DMA。 */
    if (huart_->RxState == HAL_UART_STATE_READY)
    {
        HAL_UARTEx_ReceiveToIdle_DMA(huart_, rx_buf_, kUartFrameBytes);
    }
}

/**
 * @brief 通过 DMA 发送一段字节。
 * @param data 待发送数据的首地址。
 * @param size 要发送的字节数。
 * @note 改变：启动一次 DMA 发送。
 */
void Uart::Send(const uint8_t* data, uint16_t size)
{
    /* 实现：通过 DMA 启动一次异步发送。改变：串口发送状态与 DMA 通道，不阻塞等待。 */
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
    /* 实现：以轮询方式阻塞发送指定字节数。改变：发送寄存器与串口发送状态。 */
    HAL_UART_Transmit(huart_, data, size, timeout_ms);
}

/**
 * @brief 从接收队列取一帧。
 * @param frame 接收帧的输出缓冲区，取到帧时写入。
 * @note 改变：成功时写入 frame 并返回 true，队列为空时返回 false。
 */
bool Uart::Receive(Frame& frame)
{
    /* 实现：非阻塞从消息队列取一帧。改变：取到帧时写 frame，不修改串口硬件。 */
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
    /* 实现：把接收缓冲和长度封装成帧并投递到队列。改变：frame 局部缓冲和 rx_queue_ 队列。 */
    Frame frame{};
    frame.length = static_cast<uint8_t>(size);
    std::memcpy(frame.data, rx_buf_, size);

    osMessageQueuePut(rx_queue_, &frame, 0, 0);
    /* 实现：重新挂上 32 字节 DMA 空闲接收，准备下一帧。改变：串口接收状态与 DMA 指针。 */
    HAL_UARTEx_ReceiveToIdle_DMA(huart_, rx_buf_, kUartFrameBytes);
}
