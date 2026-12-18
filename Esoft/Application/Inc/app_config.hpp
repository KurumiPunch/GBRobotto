/**
 * @file    app_config.hpp
 * @author  KurumiPunch
 * @brief   应用层可调参数。
 * @provides 提供的接口：kControlPeriodMs、kCmdQueueDepth、kIbusQueueDepth、kMotorTargetRpmLimit、kMotorPid* 参数、kServo* 参数、kRemote* 遥控映射常量。
 * @boundary 职责边界：只定义应用层可调参数；不放业务逻辑，不包含任何硬件头文件。
 * @deps    依赖关系：<cstdint>。
 * @usage   使用方法：在应用层代码中包含本文件，集中查看或修改控制周期、队列深度、PID/舵机/遥控参数；不在本文件保存运行时状态。
 */

#ifndef __APP_CONFIG_HPP
#define __APP_CONFIG_HPP

#include <cstdint>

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
/* 题 5 手柄遥控 */
constexpr uint16_t kRemoteChannelMin = 1000U;   /* iBus 通道最小值 */
constexpr uint16_t kRemoteChannelMid = 1500U;   /* iBus 通道中位值 */
constexpr uint16_t kRemoteChannelMax = 2000U;   /* iBus 通道最大值 */
constexpr uint16_t kRemoteDeadzone = 30U;       /* 摇杆中位死区（通道值） */
constexpr uint16_t kRemoteArmThreshold = 1600U; /* CH6 高于该值视为使能 */
constexpr float kRemoteSpeedMaxRpm = 60.0f;     /* 左摇杆 Y 满量程目标转速（rpm） */
constexpr uint32_t kRemoteLinkTimeoutMs = 200U; /* 超过该时间无有效帧视为断链（ms） */

#endif  // __APP_CONFIG_HPP
