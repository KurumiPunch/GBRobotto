/**
 * @file    bsp_motor_dc.cpp
 * @author  KurumiPunch
 * @brief   直流电机 PWM 与方向脚控制实现。
 * @provides 提供的接口：MotorDc::MotorDc()、MotorDc::Init()、MotorDc::SetSpeed() 的实现。
 * @boundary 职责边界：只负责启动 PWM 通道、设置方向脚电平和换算比较值；不负责 PID、编码器和外设时钟/引脚初始化。
 * @deps    依赖关系：bsp_motor_dc.hpp（含 stm32f4xx_hal.h 的 TIM/GPIO 类型）。
 * @usage   使用方法：由 MotorDc 的使用者通过头文件接口调用；先构造并 Init()，之后调用 SetSpeed()。
 *          使用前需将对应定时器配为 PWM 输出、方向脚配为 GPIO 输出。
 */

#include "bsp_motor_dc.hpp"

/**
 * @brief 构造，只保存定时器、通道和方向引脚。
 * @param htim PWM 定时器句柄。
 * @param channel PWM 通道。
 * @param port 方向脚所在 GPIO 端口。
 * @param fwd_pin 正转方向脚引脚号。
 * @param rev_pin 反转方向脚引脚号。
 * @note 改变：保存句柄和引脚配置，不启动 PWM。
 */
MotorDc::MotorDc(TIM_HandleTypeDef* htim, uint32_t channel, GPIO_TypeDef* port, uint16_t fwd_pin, uint16_t rev_pin)
    : htim_(htim),
      channel_(channel),
      port_(port),
      fwd_pin_(fwd_pin),
      rev_pin_(rev_pin)
{
}

/**
 * @brief 启动 PWM 通道并置为停止。
 * @note 改变：启动 TIM PWM 通道，方向脚置低，比较值写入 0。
 */
void MotorDc::Init(void)
{
    /* CubeMX 只做 HAL_TIM_PWM_Init，通道必须显式 Start 才会有波形 */
    /* 实现：启动指定 PWM 通道。改变：htim_ 的通道输出使能。 */
    HAL_TIM_PWM_Start(htim_, channel_);

    /* 实现：把正反转方向脚拉低并写 0 占空比。改变：GPIO 引脚电平与 TIM 比较寄存器。 */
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
    /* 实现：把速度指令限制在 ±kMotorDcSpeedMax。改变：局部 speed。 */
    if (speed > kMotorDcSpeedMax)
    {
        speed = kMotorDcSpeedMax;
    }
    else if (speed < -kMotorDcSpeedMax)
    {
        speed = -kMotorDcSpeedMax;
    }

    /* 先定方向再给占空比：两个方向脚不会同时为高，不会出现直通 */
    /* 实现：按速度符号设置正转/反转/停止方向脚。改变：fwd_pin_、rev_pin_ 电平；负速度取绝对值用于占空比。 */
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
    /* 实现：读取当前 ARR 计算周期，把 0–1000 的幅值线性换算为比较值。改变：TIM 比较寄存器 PWM 占空比。 */
    const uint32_t period = (uint32_t)__HAL_TIM_GET_AUTORELOAD(htim_) + 1U;
    const uint32_t compare = (uint32_t)speed * period / (uint32_t)kMotorDcSpeedMax;

    __HAL_TIM_SET_COMPARE(htim_, channel_, compare);
}
