/**
 * @file    board.cpp
 * @author  KurumiPunch
 * @brief   把 CubeMX 生成的 huart / htim / GPIO 绑定成全局对象并初始化。
 * @provides 提供的接口：g_uart/g_ibus_uart/g_servo/g_uarts/g_motor/g_encoder 的定义、Board_Init()、HAL_UARTEx_RxEventCallback() 分发的实现。
 * @boundary 职责边界：是所有具体硬件句柄、引脚和定时器的唯一装配点；只做板级对象绑定和初始化，以及串口回调分发，不写协议/业务逻辑。
 * @deps    依赖关系：board.hpp、gpio.h、tim.h、usart.h。
 * @usage   使用方法：由板级初始化调用方使用：先创建队列，再调用 Board_Init(cmd_queue, ibus_queue)；本文件集中定义板级对象与硬件映射宏，改板时只改顶部 #define。
 */

#include "board.hpp"

#include "gpio.h"
#include "tim.h"
#include "usart.h"

/* 串口映射 */
#define BOARD_UART_CMD (&huart1)
#define BOARD_UART_IBUS (&huart3)
#define BOARD_SERVO_UART (&huart4)
#define BOARD_SERVO_ID 1U

/* TB6612 使能引脚 */
#define BOARD_MOTOR_STBY_PORT GPIOE
#define BOARD_MOTOR_STBY_PINS (GPIO_PIN_0 | GPIO_PIN_1)

/* 四路电机硬件映射：PWM 定时器/通道 + 方向脚所在的端口和引脚 */
#define BOARD_MOTOR1_TIM (&htim9)
#define BOARD_MOTOR1_CHANNEL TIM_CHANNEL_1
#define BOARD_MOTOR1_PORT GPIOD
#define BOARD_MOTOR1_FWD_PIN GPIO_PIN_0
#define BOARD_MOTOR1_REV_PIN GPIO_PIN_1

#define BOARD_MOTOR2_TIM (&htim9)
#define BOARD_MOTOR2_CHANNEL TIM_CHANNEL_2
#define BOARD_MOTOR2_PORT GPIOD
#define BOARD_MOTOR2_FWD_PIN GPIO_PIN_2
#define BOARD_MOTOR2_REV_PIN GPIO_PIN_3

#define BOARD_MOTOR3_TIM (&htim10)
#define BOARD_MOTOR3_CHANNEL TIM_CHANNEL_1
#define BOARD_MOTOR3_PORT GPIOD
#define BOARD_MOTOR3_FWD_PIN GPIO_PIN_4
#define BOARD_MOTOR3_REV_PIN GPIO_PIN_5

#define BOARD_MOTOR4_TIM (&htim11)
#define BOARD_MOTOR4_CHANNEL TIM_CHANNEL_1
#define BOARD_MOTOR4_PORT GPIOD
#define BOARD_MOTOR4_FWD_PIN GPIO_PIN_6
#define BOARD_MOTOR4_REV_PIN GPIO_PIN_7

/* 四路编码器硬件映射 */
#define BOARD_ENCODER1_TIM (&htim2)
#define BOARD_ENCODER2_TIM (&htim3)
#define BOARD_ENCODER3_TIM (&htim4)
#define BOARD_ENCODER4_TIM (&htim8)

/* 串口实例表 */
Uart g_uart{BOARD_UART_CMD};
Uart g_ibus_uart{BOARD_UART_IBUS};
Uart* const g_uarts[kUartCount] = {&g_uart, &g_ibus_uart};
Servo g_servo{BOARD_SERVO_UART, BOARD_SERVO_ID};

/* 四路电机 */
MotorDc g_motor[kMotorCount]{
    {BOARD_MOTOR1_TIM, BOARD_MOTOR1_CHANNEL, BOARD_MOTOR1_PORT, BOARD_MOTOR1_FWD_PIN, BOARD_MOTOR1_REV_PIN},
    {BOARD_MOTOR2_TIM, BOARD_MOTOR2_CHANNEL, BOARD_MOTOR2_PORT, BOARD_MOTOR2_FWD_PIN, BOARD_MOTOR2_REV_PIN},
    {BOARD_MOTOR3_TIM, BOARD_MOTOR3_CHANNEL, BOARD_MOTOR3_PORT, BOARD_MOTOR3_FWD_PIN, BOARD_MOTOR3_REV_PIN},
    {BOARD_MOTOR4_TIM, BOARD_MOTOR4_CHANNEL, BOARD_MOTOR4_PORT, BOARD_MOTOR4_FWD_PIN, BOARD_MOTOR4_REV_PIN},
};

/* 四路编码器，与 g_motor 一一对应 */
Encoder g_encoder[kMotorCount]{
    {BOARD_ENCODER1_TIM, kEncoderCountsPerRev, kEncoderLpfAlpha},
    {BOARD_ENCODER2_TIM, kEncoderCountsPerRev, kEncoderLpfAlpha},
    {BOARD_ENCODER3_TIM, kEncoderCountsPerRev, kEncoderLpfAlpha},
    {BOARD_ENCODER4_TIM, kEncoderCountsPerRev, kEncoderLpfAlpha},
};

/**
 * @brief 启动串口接收、初始化舵机、使能电机驱动并初始化 PWM 与编码器。
 * @param cmd_queue 上位机命令串口 g_uart 的接收队列句柄。
 * @param ibus_queue ESP32 iBus 串口 g_ibus_uart 的接收队列句柄。
 * @note 改变：g_servo 扫描并把第一个舵机 ID 改为 1、使能扭矩；g_uart/g_ibus_uart 启动 DMA 接收；
 *       STBY 使能脚置高；4 路电机 Init；4 路编码器 Init。
 */
void Board_Init(osMessageQueueId_t cmd_queue, osMessageQueueId_t ibus_queue)
{
    /* 实现：扫描舵机总线并把第一个应答舵机的 ID 改为 1，然后使能扭矩。改变：舵机 ID/锁/扭矩寄存器与 g_servo.ID_ 状态。 */
    //g_servo.SetID(0x01);
    g_servo.Init();
    /* 实现：把两个接收队列绑定到 USART1 与 USART3 并启动 DMA 空闲接收。改变：两个 Uart 对象的队列指针与接收状态。 */
    g_uart.Init(cmd_queue);
    g_ibus_uart.Init(ibus_queue);

    /* 实现：拉高两片 TB6612 的 STBY 使能脚。改变：BOARD_MOTOR_STBY_PORT 的 BOARD_MOTOR_STBY_PINS 输出电平。 */
    HAL_GPIO_WritePin(BOARD_MOTOR_STBY_PORT, BOARD_MOTOR_STBY_PINS, GPIO_PIN_SET);

    /* 实现：逐路启动电机 PWM 并将方向脚和占空比清零。改变：4 路 TIM PWM 通道与 GPIO 方向脚。 */
    for (MotorDc& motor : g_motor)
    {
        motor.Init();
    }
    /* 实现：逐路启动编码器接口并清零计数。改变：4 路 TIM 编码器计数状态与 CNT。 */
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
    /* 实现：遍历已登记串口对象，按 HAL 句柄匹配触发源。改变：匹配时调用对应 Uart::OnRxEvent，否则无状态改变。 */
    for (Uart* port : g_uarts)
    {
        if (port->Handle() == huart)
        {
            port->OnRxEvent(Size);
            return;
        }
    }
}
