/**
 * @file    bsp_encoder.cpp
 * @brief   编码器采样与转速换算。
 */

#include "bsp_encoder.hpp"

/**
 * @brief 构造，只保存参数。
 * @note 改变：保存定时器和标定参数，不启动编码器。
 */
Encoder::Encoder(TIM_HandleTypeDef* htim, float counts_per_rev, float lpf_alpha)
    : htim_(htim),
      counts_per_rev_(counts_per_rev),
      lpf_alpha_(lpf_alpha)
{
}

/**
 * @brief 启动编码器定时器并清零计数。
 * @note 改变：启动编码器定时器，CNT 清零。
 */
void Encoder::Init(void)
{
    HAL_TIM_Encoder_Start(htim_, TIM_CHANNEL_ALL);
    __HAL_TIM_SET_COUNTER(htim_, 0);
}

/**
 * @brief 读取并清零计数，换算本周期转速并做低通。
 * @note 改变：CNT 清零，total_ 累加本周期计数，rpm_ 更新为低通后的转速。
 */
void Encoder::Update(float dt_s)
{
    const int16_t delta = __HAL_TIM_GET_COUNTER(htim_);
    __HAL_TIM_SET_COUNTER(htim_, 0);

    const float rpm_raw = static_cast<float>(delta) * 60.0f / (counts_per_rev_ * dt_s);

    total_ += delta;
    /* 一阶低通：抑制低速时的计数抖动 */
    rpm_ += lpf_alpha_ * (rpm_raw - rpm_);
}

/**
 * @brief 清掉滤波状态并把计数器归零。
 * @note 改变：rpm_ 清零、CNT 清零；total_ 保持不变。
 */
void Encoder::Reset(void)
{
    rpm_ = 0.0f;
    __HAL_TIM_SET_COUNTER(htim_, 0);
}
