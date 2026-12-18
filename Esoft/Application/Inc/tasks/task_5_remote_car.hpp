/**
 * @file    task_5_remote_car.hpp
 * @author  KurumiPunch
 * @brief   题 5 任务入口与复位接口。
 * @provides 提供的接口：Task5_RemoteCar()、Task5_RemoteCarReset()。
 * @boundary 职责边界：只声明题 5 的任务入口和状态复位接口；实现位于 Application/Src/tasks/task_5_remote_car.cpp。
 * @deps    依赖关系：无直接依赖。
 * @usage   使用方法：由 task_5_remote_car.cpp 实现；在调度代码中包含本文件，任务激活时调用 Task5_RemoteCar()，切换或退出前调用 Task5_RemoteCarReset()。
 */

#ifndef __TASK_5_REMOTE_CAR_HPP
#define __TASK_5_REMOTE_CAR_HPP

/**
 * @brief 题 5：Xbox 手柄通过 iBus 遥控 M1 电机与舵机。
 * @note 改变：解析 iBus 帧并更新 M1 目标转速和舵机目标角度；按周期执行速度闭环、舵机回读并发送 VOFA 帧。
 */
void Task5_RemoteCar(void);

/**
 * @brief 复位题 5 手柄遥控状态。
 * @note 改变：清空 PID、目标转速、舵机状态和 iBus 连接状态。
 */
void Task5_RemoteCarReset(void);

#endif  // __TASK_5_REMOTE_CAR_HPP
