/**
 * @file    bsp_servo_sts3215.hpp
 * @brief   STS3215 总线舵机。
 */

#ifndef ESOFT_BSP_SERVO_STS3215_HPP
#define ESOFT_BSP_SERVO_STS3215_HPP
#include "stm32f4xx_hal.h"

/** @brief 单个 STS3215 舵机。 */
class Servo
{
public:
    /**
     * @brief 构造舵机对象。
     * @note 改变：保存舵机 ID 和串口句柄，不发送数据。
     */
    Servo(UART_HandleTypeDef* huart, uint8_t ID)
        : ID_(ID),
          huart_(huart)
    {
    }

    /**
     * @brief 初始化舵机 ID 并转到初始角度。
     * @note 改变：ID_ 设为 0，更新报文 ID 字节，并发送角度 0 的控制帧。
     */
    void Init();

    /**
     * @brief 写入角度并发送控制报文。
     * @note 改变：更新 tx_buf_ 角度字节与校验和，启动一次 9 字节 DMA 发送。
     */
    void SetAngle(uint8_t angle);

private:
    uint8_t ID_;
    UART_HandleTypeDef* huart_;
    uint8_t angle_;
    uint8_t tx_buf_[9] = {0xFF, 0xFF, 0x00, 0x05, 0x03, 0x2A, 0x00, 0x00, 0x00};
};
#endif
