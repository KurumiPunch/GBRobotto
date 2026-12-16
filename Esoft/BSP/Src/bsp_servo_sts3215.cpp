//
// Created by Administrator on 2026/12/11.
//

#include "bsp_servo_sts3215.hpp"

constexpr uint8_t id1 = 0x00;

void Servo::Init()
{
    ID_ = id1;
    tx_buf_[2] = ID_;
    SetAngle(0);
}
void Servo::SetAngle(uint8_t angle)
{
    tx_buf_[6] = angle & 0xFF;
    tx_buf_[7] = (angle >> 8) & 0xFF;
    tx_buf_[8] = ~(tx_buf_[2] + tx_buf_[3] + tx_buf_[4] + tx_buf_[5] + tx_buf_[6] + tx_buf_[7]) & 0xFF;
    HAL_UART_Transmit_DMA(huart_, tx_buf_, 9);
}
