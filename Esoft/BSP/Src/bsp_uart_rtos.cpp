#include "bsp_uart_rtos.hpp"
#include "cstring"

void Uart::Init()
{
    HAL_UARTEx_ReceiveToIdle_DMA(huart_, rx_buf_, kUartFrameBytes);
}

void Uart::Send(const uint8_t* data, uint16_t size)
{
    HAL_UART_Transmit_DMA(huart_, data, size);
}

void Uart::SendBlocking(const uint8_t* data, uint16_t size, uint32_t timeout_ms)
{
    HAL_UART_Transmit(huart_, data, size, timeout_ms);
}

bool Uart::Receive(Frame& frame)
{
    return osMessageQueueGet(rx_queue_, &frame, nullptr, 0U) == osOK;
}

void Uart::OnRxEvent(uint16_t size)
{
    // 忽略 DMA 半传输（HT）回调：此时一帧还没收完，等 TC 或 IDLE 再取整帧
    if (HAL_UARTEx_GetRxEventType(huart_) == HAL_UART_RXEVENT_HT)
    {
        return;
    }

    Frame frame{};
    frame.length = static_cast<uint8_t>(size);
    std::memcpy(frame.data, rx_buf_, size);

    osMessageQueuePut(rx_queue_, &frame, 0, 0);
    HAL_UARTEx_ReceiveToIdle_DMA(huart_, rx_buf_, kUartFrameBytes);
}
