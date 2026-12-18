/**
 * @file    task_3_servo.hpp
 * @author  KurumiPunch
 * @brief   题 3 任务入口与复位接口。
 * @provides 提供的接口：Task3_Servo()、Task3_ServoReset()。
 * @boundary 职责边界：只声明题 3 的任务入口和状态复位接口；实现位于 Application/Src/tasks/task_3_servo.cpp。
 * @deps    依赖关系：无直接依赖。
 * @usage   使用方法：由 task_3_servo.cpp 实现；在调度代码中包含本文件，任务激活时调用 Task3_Servo()，切换或退出前调用 Task3_ServoReset()。
 */

#ifndef __TASK_3_SERVO_HPP
#define __TASK_3_SERVO_HPP

/**
 * @brief 题 3：单 STS3215 舵机角度控制，读回位置并输出 VOFA。
 * @note 改变：首次进入时初始化舵机；解析 g_uart 的 A 命令；每 kServoReadPeriodMs 回读并发送 VOFA 帧。
 */
void Task3_Servo(void);

/**
 * @brief 复位题 3 舵机控制状态。
 * @note 改变：清空舵机初始化标记与目标/实际角度，并刷新回读时刻。
 */
void Task3_ServoReset(void);

#endif  // __TASK_3_SERVO_HPP
