/**
 * @file    bsp_servo_sts3215.cpp
 * @brief   STS3215 总线舵机实现。
 */

#include "bsp_servo_sts3215.hpp"

constexpr uint8_t id1 = 0x00;

/**
 * @brief 初始化舵机 ID 并转到初始角度。
 * @note 改变：ID_ 设为 0，tx_buf_ 的 ID 字节更新为 0，并调用 SetAngle(0) 发送控制帧。
 */
void Servo::Init()
{
    ID_ = id1;
    tx_buf_[2] = ID_;
    SetAngle(0);
}

/**
 * @brief 写入角度并发送一帧控制报文。
 * @note 改变：更新 tx_buf_ 的角度字节和校验和，启动 9 字节 DMA 发送。
 */
void Servo::SetAngle(uint8_t angle)
{
    tx_buf_[6] = angle & 0xFF;
    tx_buf_[7] = (angle >> 8) & 0xFF;
    tx_buf_[8] =
        ~(tx_buf_[2] + tx_buf_[3] + tx_buf_[4] + tx_buf_[5] + tx_buf_[6] + tx_buf_[7]) & 0xFF;
    HAL_UART_Transmit_DMA(huart_, tx_buf_, 9);
}
