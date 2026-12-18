/**
 * @file    task_4_motor_speed.hpp
 * @author  KurumiPunch
 * @brief   题 4 任务入口与复位接口。
 * @provides 提供的接口：Task4_MotorSpeed()、Task4_MotorSpeedReset()。
 * @boundary 职责边界：只声明题 4 的任务入口和状态复位接口；实现位于 Application/Src/tasks/task_4_motor_speed.cpp。
 * @deps    依赖关系：无直接依赖。
 * @usage   使用方法：由 task_4_motor_speed.cpp 实现；在调度代码中包含本文件，任务激活时调用 Task4_MotorSpeed()，切换或退出前调用 Task4_MotorSpeedReset()。
 */

#ifndef __TASK_4_MOTOR_SPEED_HPP
#define __TASK_4_MOTOR_SPEED_HPP

/**
 * @brief 题 4：M1 电机速度闭环与 VOFA 输出。
 * @note 改变：清空 g_uart 命令队列；每 kControlPeriodMs 更新 PID、编码器和电机 PWM，并发送两通道 VOFA 帧。
 */
void Task4_MotorSpeed(void);

/**
 * @brief 复位题 4 电机速度控制状态。
 * @note 改变：清空 PID 状态、目标转速和控制时刻。
 */
void Task4_MotorSpeedReset(void);

#endif  // __TASK_4_MOTOR_SPEED_HPP
