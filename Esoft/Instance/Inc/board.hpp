/**
 * @file    board.hpp
 * @author  KurumiPunch
 * @brief   板级对象及引脚、定时器、串口映射。
 * @provides 提供的接口：全局对象 g_uart、g_ibus_uart、g_servo、g_uarts、g_motor、g_encoder，以及 Board_Init()。
 * @boundary 职责边界：只声明板级对象和板级初始化入口；具体句柄、引脚、定时器映射只在 board.cpp 中出现。
 * @deps    依赖关系：board_config.hpp、bsp_uart_rtos.hpp、bsp_motor_dc.hpp、bsp_encoder.hpp、bsp_servo_sts3215.hpp、cmsis_os2.h。
 * @usage   使用方法：在需要访问板级对象的应用或测试代码中包含本文件；调用方先创建接收队列，
 *          再调用 Board_Init(cmd_queue, ibus_queue) 完成板级初始化，随后可直接使用暴露的全局对象。
 */

#ifndef __BOARD_HPP
#define __BOARD_HPP

#include "board_config.hpp"
#include "bsp_encoder.hpp"
#include "bsp_motor_dc.hpp"
#include "bsp_servo_sts3215.hpp"
#include "bsp_uart_rtos.hpp"
#include "cmsis_os2.h"

/** 上位机串口（USART1）。 */
extern Uart g_uart;

/** ESP32-C3 iBus 串口（USART3）。 */
extern Uart g_ibus_uart;

/** STS3215 舵机（UART4 单线半双工）。 */
extern Servo g_servo;

/** 串口表，供中断分发表使用。 */
extern Uart* const g_uarts[kUartCount];

/** 四路电机，索引与 g_encoder 一一对应。 */
extern MotorDc g_motor[kMotorCount];

/** 四路编码器，索引与 g_motor 一一对应。 */
extern Encoder g_encoder[kMotorCount];

/**
 * @brief 初始化舵机、串口接收、电机 PWM 和编码器。
 * @param cmd_queue 上位机命令串口 g_uart 的接收队列句柄。
 * @param ibus_queue ESP32 iBus 串口 g_ibus_uart 的接收队列句柄。
 * @note 改变：g_servo 扫描并把第一个舵机 ID 改为 1、使能扭矩；g_uart/g_ibus_uart 绑定队列并启动 DMA 接收；
 *       STBY 使能脚置高；4 路电机启动 PWM 并清零占空比；4 路编码器启动计数并清零。
 */
void Board_Init(osMessageQueueId_t cmd_queue, osMessageQueueId_t ibus_queue);

#endif  // __BOARD_HPP
