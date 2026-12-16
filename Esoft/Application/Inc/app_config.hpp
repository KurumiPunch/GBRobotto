#ifndef __APP_CONFIG_HPP
#define __APP_CONFIG_HPP

#include <cstdint>

/**
 * @file    app_config.hpp
 * @brief   应用层可调参数。
 */

/* 控制周期（ms） */
constexpr uint32_t kControlPeriodMs = 10U;
/* 串口接收队列深度（帧） */
constexpr uint32_t kCmdQueueDepth = 8U;
constexpr uint32_t kIbusQueueDepth = 8U;
/* 单路电机目标转速限幅（rpm） */
constexpr float kMotorTargetRpmLimit = 100.0f;
/* 速度环 PID 参数，输出为 MotorDc::SetSpeed 的 ±1000 量纲 */
constexpr float kMotorPidKp = 10.0f;
constexpr float kMotorPidKi = 15.0f;
constexpr float kMotorPidKd = 0.0f;
constexpr float kMotorPidOutputLimit = 600.0f;
constexpr float kMotorPidIntegralLimit = 50.0f;

#endif  // __APP_CONFIG_HPP
