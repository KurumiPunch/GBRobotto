#include "bsp_motor_dc.hpp"

void MotorDc::Init(void)
{
    /* CubeMX 只做 HAL_TIM_PWM_Init，通道必须显式 Start 才会有波形 */
    HAL_TIM_PWM_Start(htim_, channel_);

    HAL_GPIO_WritePin(port_, fwd_pin_, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(port_, rev_pin_, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(htim_, channel_, 0U);
}

void MotorDc::SetSpeed(int32_t speed)
{
    if (speed > kMotorDcSpeedMax)
    {
        speed = kMotorDcSpeedMax;
    }
    else if (speed < -kMotorDcSpeedMax)
    {
        speed = -kMotorDcSpeedMax;
    }

    /* 先定方向再给占空比：两个方向脚不会同时为高，不会出现直通 */
    if (speed > 0)
    {
        HAL_GPIO_WritePin(port_, fwd_pin_, GPIO_PIN_SET);
        HAL_GPIO_WritePin(port_, rev_pin_, GPIO_PIN_RESET);
    }
    else if (speed < 0)
    {
        HAL_GPIO_WritePin(port_, fwd_pin_, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(port_, rev_pin_, GPIO_PIN_SET);
        speed = -speed;
    }
    else
    {
        HAL_GPIO_WritePin(port_, fwd_pin_, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(port_, rev_pin_, GPIO_PIN_RESET);
    }

    /* 实时取 ARR，避免 CubeMX 改了 PWM 频率后这里的换算失配 */
    const uint32_t period = (uint32_t)__HAL_TIM_GET_AUTORELOAD(htim_) + 1U;
    const uint32_t compare = (uint32_t)speed * period / (uint32_t)kMotorDcSpeedMax;

    __HAL_TIM_SET_COMPARE(htim_, channel_, compare);
}
