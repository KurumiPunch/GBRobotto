/**
 * @file    bsp_encoder.cpp
 * @author  KurumiPunch
 * @brief   编码器采样与转速换算。
 * @provides 提供的接口：Encoder::Encoder()、Encoder::Init()、Encoder::Update()、Encoder::Reset() 的实现。
 * @boundary 职责边界：只负责编码器定时器启停、CNT 读清零、转速计算和滤波；不做 PID 或 PWM 控制。
 * @deps    依赖关系：bsp_encoder.hpp。
 * @usage   使用方法：由 Encoder 的使用者通过头文件接口调用；Init() 定时器启动后周期性调用 Update(dt_s)；
 *          需要时调用 Reset()。使用前需将定时器配为 TI12 编码器模式并按实测标定 counts_per_rev。
 */

#include "bsp_encoder.hpp"

/**
 * @brief 构造，只保存参数。
 * @param htim 编码器模式定时器句柄。
 * @param counts_per_rev 输出轴转一圈对应的计数值（含倍频与减速比）。
 * @param lpf_alpha 一阶低通系数，范围 0–1，越大越跟手。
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
    /* 实现：启动编码器模式定时器并把计数值清零。改变：htim_ 的编码器计数状态与 CNT。 */
    HAL_TIM_Encoder_Start(htim_, TIM_CHANNEL_ALL);
    __HAL_TIM_SET_COUNTER(htim_, 0);
}

/**
 * @brief 读取并清零计数，换算本周期转速并做低通。
 * @param dt_s 距上次采样的时间间隔，单位 s。
 * @note 改变：CNT 清零，total_ 累加本周期计数，rpm_ 更新为低通后的转速。
 */
void Encoder::Update(float dt_s)
{
    /* 实现：读取本周期计数并把硬件计数器清零。改变：htim_ 的 CNT；局部 delta 保存读取值。 */
    const int16_t delta = __HAL_TIM_GET_COUNTER(htim_);
    __HAL_TIM_SET_COUNTER(htim_, 0);

    /* 实现：用本周期计数和 dt_s 换算原始转速。改变：仅局部变量 rpm_raw，不修改成员。 */
    const float rpm_raw = static_cast<float>(delta) * 60.0f / (counts_per_rev_ * dt_s);

    /* 实现：累加总计数并用一阶低通平滑转速。改变：total_ 与 rpm_。 */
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
    /* 实现：清掉滤波后的转速并把硬件计数器归零。改变：rpm_ 与 CNT；total_ 保持不变。 */
    rpm_ = 0.0f;
    __HAL_TIM_SET_COUNTER(htim_, 0);
}
