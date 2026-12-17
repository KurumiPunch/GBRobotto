/**
 * @file    bsp_motor_dc.cpp
 * @brief   直流电机 PWM 与方向脚控制实现。
 */

#include "bsp_motor_dc.hpp"

/**
 * @brief 启动 PWM 通道并置为停止。
 * @note 改变：启动 TIM PWM 通道，方向脚置低，比较值写入 0。
 */
void MotorDc::Init(void)
{
    /* CubeMX 只做 HAL_TIM_PWM_Init，通道必须显式 Start 才会有波形 */
    HAL_TIM_PWM_Start(htim_, channel_);

    HAL_GPIO_WritePin(port_, fwd_pin_, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(port_, rev_pin_, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(htim_, channel_, 0U);
}

/**
 * @brief 写入速度指令，正负决定方向，幅值线性映射占空比。
 * @param speed 速度指令，符号表示方向，绝对值范围 0–1000。
 * @note 改变：限幅 ±1000；设置正转/反转/停止方向脚；写入对应 PWM 比较值。
 */
void MotorDc::SetSpeed(int32_t speed)
{
    /* 限幅在换算占空比之前：调用方传任意值，不越界也不产生反向直通 */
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
