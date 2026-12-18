/**
 * @file    bsp_encoder.hpp
 * @author  KurumiPunch
 * @brief   增量式编码器（定时器编码器模式，TI12 四倍频）。
 * @provides 提供的接口：Encoder 类的构造函数以及 Init()/Update()/GetRpm()/GetTotalRevs()/Reset() 接口。
 * @boundary 职责边界：只负责单路增量编码器的计数读取、转速换算、低通滤波和累计圈数；不配置定时器引脚，不做速度闭环。
 * @deps    依赖关系：stm32f4xx_hal.h。
 * @usage   使用方法：在需要读取编码器的位置用定时器、每转计数 counts_per_rev 和滤波系数构造 Encoder；
 *          调用 Init() 后周期性执行 Update(dt_s)，用 GetRpm()/GetTotalRevs() 读取；标定或换向时可用 Reset()。
 */

#ifndef __BSP_ENCODER_HPP
#define __BSP_ENCODER_HPP

#include "stm32f4xx_hal.h"

/** @brief 一路增量式编码器，输出转速。 */
class Encoder
{
public:
    /**
     * @brief 构造编码器对象。
     * @param htim 编码器模式定时器句柄。
     * @param counts_per_rev 输出轴转一圈对应的计数值（含倍频与减速比）。
     * @param lpf_alpha 一阶低通系数，范围 0–1，越大越跟手。
     * @note 改变：保存定时器和标定参数，不启动编码器。
     */
    Encoder(TIM_HandleTypeDef* htim, float counts_per_rev, float lpf_alpha);

    /**
     * @brief 启动编码器定时器并清零计数。
     * @note 改变：启动 TIM 编码器模式，CNT 清零。
     */
    void Init(void);

    /**
     * @brief 采样本周期计数并更新转速。
     * @param dt_s 距上次采样的时间间隔，单位 s。
     * @note 改变：读取并清零 CNT，累加 total_，更新 rpm_。
     */
    void Update(float dt_s);

    /**
     * @brief 读取滤波后的转速，单位 rpm。
     * @note 无，只读返回。
     */
    float GetRpm(void) const { return rpm_; }

    /**
     * @brief 读取累计圈数。
     * @note 无，只读返回。
     */
    float GetTotalRevs(void) const { return static_cast<float>(total_) / counts_per_rev_; }

    /**
     * @brief 清掉滤波状态并把计数器归零。
     * @note 改变：rpm_ 清零、CNT 清零；total_ 保持不变。
     */
    void Reset(void);

private:
    TIM_HandleTypeDef* htim_; /**< 编码器定时器 */
    float counts_per_rev_;    /**< 一圈的计数 */
    float lpf_alpha_;         /**< 一阶低通系数 */
    float rpm_ = 0.0f;        /**< 滤波后的转速，rev/min */
    int32_t total_ = 0;
};

#endif  // __BSP_ENCODER_HPP
