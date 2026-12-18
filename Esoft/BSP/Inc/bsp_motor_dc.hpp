/**
 * @file    bsp_motor_dc.hpp
 * @author  KurumiPunch
 * @brief   直流电机：1 路 PWM + 2 路方向脚（TB6612 单通道）。
 * @provides 提供的接口：kMotorDcSpeedMax、MotorDc 类的构造函数以及 Init()/SetSpeed() 接口。
 * @boundary 职责边界：只负责单路直流电机的 PWM 与方向脚控制；不配置定时器/引脚复用，不做编码器测速或闭环。
 * @deps    依赖关系：stm32f4xx_hal.h。
 * @usage   使用方法：在需要控制单路直流电机的位置用 TIM_HandleTypeDef*、PWM 通道、方向 GPIO 端口和引脚构造 MotorDc；
 *          调用 Init() 后通过 SetSpeed(-1000..1000) 设置方向和占空比。
 */

#ifndef __BSP_MOTOR_DC_HPP
#define __BSP_MOTOR_DC_HPP

#include "stm32f4xx_hal.h"

/* 速度输入范围：-1000 .. +1000 */
constexpr int32_t kMotorDcSpeedMax = 1000;

/** @brief 一路直流电机，输出 PWM 与方向脚电平。 */
class MotorDc
{
public:
    /**
     * @brief 构造电机对象，只保存句柄和引脚。
     * @param htim PWM 定时器句柄。
     * @param channel PWM 通道，用于启动和更新比较值。
     * @param port 方向脚所在 GPIO 端口。
     * @param fwd_pin 正转方向脚引脚号。
     * @param rev_pin 反转方向脚引脚号。
     * @note 改变：保存定时器、通道和方向引脚，不启动 PWM。
     */
    MotorDc(TIM_HandleTypeDef* htim, uint32_t channel, GPIO_TypeDef* port, uint16_t fwd_pin, uint16_t rev_pin);

    /**
     * @brief 启动 PWM 通道并初始化为停止。
     * @note 改变：启动 TIM PWM，方向脚置低，比较值清零。
     */
    void Init(void);

    /**
     * @brief 写入速度指令。
     * @param speed 速度指令，符号表示方向，绝对值范围 0–1000。
     * @note 改变：限幅 ±1000，更新方向脚，并把幅值换算为 PWM 比较值写入。
     */
    void SetSpeed(int32_t speed);

private:
    TIM_HandleTypeDef* htim_; /**< PWM 定时器句柄 */
    uint32_t channel_;        /**< PWM 通道 */
    GPIO_TypeDef* port_;      /**< 方向脚所在端口 */
    uint16_t fwd_pin_;        /**< 正转方向脚 */
    uint16_t rev_pin_;        /**< 反转方向脚 */
};

#endif  // __BSP_MOTOR_DC_HPP
