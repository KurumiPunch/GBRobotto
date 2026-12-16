#ifndef __BSP_MOTOR_DC_HPP
#define __BSP_MOTOR_DC_HPP

#include "tim.h"

/* speed 的量程：-kMotorDcSpeedMax .. +kMotorDcSpeedMax */
constexpr int32_t kMotorDcSpeedMax = 1000;

class MotorDc
{
public:
    constexpr MotorDc(TIM_HandleTypeDef* htim, uint32_t channel, GPIO_TypeDef* port,
                      uint16_t fwd_pin, uint16_t rev_pin)
        : htim_(htim),
          channel_(channel),
          port_(port),
          fwd_pin_(fwd_pin),
          rev_pin_(rev_pin)
    {
    }

    /* 启动 PWM 通道并置为停止。必须先于任何 SetSpeed 调用 */
    void Init(void);

    /* speed > 0 正转，< 0 反转，== 0 停止（coast） */
    void SetSpeed(int32_t speed);

private:
    TIM_HandleTypeDef* htim_;
    uint32_t channel_;
    GPIO_TypeDef* port_;
    uint16_t fwd_pin_;
    uint16_t rev_pin_;
};

#endif  // __BSP_MOTOR_DC_HPP
