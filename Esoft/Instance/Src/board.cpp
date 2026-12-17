/**
 * @file    board.cpp
 * @brief   把 CubeMX 生成的 huart / htim / GPIO 绑定成全局对象并初始化。
 */

#include "board.hpp"

#include "gpio.h"
#include "tim.h"
#include "usart.h"

/* 串口实例表 */
Uart g_uart{&huart1};
Uart g_ibus_uart{&huart3};
Uart* const g_uarts[kUartCount] = {&g_uart, &g_ibus_uart};
Servo g_servo{&huart2, 0U};

/* 四路电机 */
MotorDc g_motor[kMotorCount]{
    {&htim9, TIM_CHANNEL_1, GPIOD, GPIO_PIN_0, GPIO_PIN_1},
    {&htim9, TIM_CHANNEL_2, GPIOD, GPIO_PIN_2, GPIO_PIN_3},
    {&htim10, TIM_CHANNEL_1, GPIOD, GPIO_PIN_4, GPIO_PIN_5},
    {&htim11, TIM_CHANNEL_1, GPIOD, GPIO_PIN_6, GPIO_PIN_7},
};

/* 四路编码器，与 g_motor 一一对应 */
Encoder g_encoder[kMotorCount]{
    {&htim2, kEncoderCountsPerRev, kEncoderLpfAlpha},
    {&htim3, kEncoderCountsPerRev, kEncoderLpfAlpha},
    {&htim4, kEncoderCountsPerRev, kEncoderLpfAlpha},
    {&htim8, kEncoderCountsPerRev, kEncoderLpfAlpha},
};

/**
 * @brief 启动串口接收、使能电机驱动并初始化 PWM 与编码器。
 * @param cmd_queue 上位机命令串口 g_uart 的接收队列句柄。
 * @param ibus_queue ESP32 iBus 串口 g_ibus_uart 的接收队列句柄。
 * @note 改变：g_uart/g_ibus_uart 启动 DMA 接收；PE0/PE1 置高；4 路电机 Init；4 路编码器 Init。
 */
void Board_Init(osMessageQueueId_t cmd_queue, osMessageQueueId_t ibus_queue)
{
    g_uart.Init(cmd_queue);
    g_ibus_uart.Init(ibus_queue);

    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_SET);

    for (MotorDc& motor : g_motor)
    {
        motor.Init();
    }
    for (Encoder& encoder : g_encoder)
    {
        encoder.Init();
    }
}

/**
 * @brief 串口接收回调，按句柄找到对应 Uart 并分发。
 * @param huart 触发回调的 UART 句柄，用于匹配 g_uarts 中的串口对象。
 * @param Size 本次空闲或传输完成事件已接收的字节数。
 * @note 改变：找到匹配的 Uart 后调用其 OnRxEvent（帧入队并重挂 DMA）；未匹配时不改变任何对象。
 */
extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size)
{
    for (Uart* port : g_uarts)
    {
        if (port->Handle() == huart)
        {
            port->OnRxEvent(Size);
            return;
        }
    }
}
