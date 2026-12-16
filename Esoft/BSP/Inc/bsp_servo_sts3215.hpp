//
// Created by Administrator on 2026/12/11.
//

#ifndef ESOFT_BSP_SERVO_STS3215_HPP
#define ESOFT_BSP_SERVO_STS3215_HPP
#include "stm32f4xx_hal.h"
class Servo
{
public:
    Servo(UART_HandleTypeDef* huart,uint8_t ID)
    : ID_(ID),
      huart_(huart)
      {
      }
    void Init();
    void SetAngle(uint8_t angle);
private:
    uint8_t ID_;
    UART_HandleTypeDef* huart_;
    uint8_t angle_;
    uint8_t tx_buf_[9] = {0xFF, 0xFF, 0x00, 0x05, 0x03, 0x2A, 0x00, 0x00, 0x00};
};
#endif
