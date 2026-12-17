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
constexpr uint32_t kCmdQueueDepth = 8U;  /* 上位机命令串口接收队列深度（帧） */
constexpr uint32_t kIbusQueueDepth = 8U; /* iBus 遥控串口接收队列深度（帧） */
/* 单路电机目标转速限幅（rpm） */
constexpr float kMotorTargetRpmLimit = 100.0f;
/* 速度环 PID 参数，输出为 MotorDc::SetSpeed 的 ±1000 量纲 */
constexpr float kMotorPidKp = 10.0f;            /* 速度环比例增益 */
constexpr float kMotorPidKi = 15.0f;            /* 速度环积分增益 */
constexpr float kMotorPidKd = 0.0f;             /* 速度环微分增益 */
constexpr float kMotorPidOutputLimit = 600.0f;  /* PID 输出限幅（±） */
constexpr float kMotorPidIntegralLimit = 50.0f; /* PID 积分项限幅（±） */
/* STS3215 舵机 */
constexpr float kServoMaxAngleDeg = 360.0f;  /* 舵机最大目标角度（度） */
constexpr float kServoInitAngleDeg = 180.0f; /* 舵机初始化角度（度） */
constexpr uint32_t kServoReadPeriodMs = 20U; /* 舵机位置回读周期（ms） */

#endif  // __APP_CONFIG_HPP
