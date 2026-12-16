/**
 * @file    app_main.cpp
 * @brief   业务入口：按 g_task_select 分发到对应任务函数。
 */

#include "app_main.h"

#include <cstdint>

#include "cmsis_os.h"

#include "app_config.hpp"
#include "board.hpp"
#include "bsp_encoder.hpp"
#include "ibus_decoder.hpp"
#include "pid.hpp"
#include "tool_log.hpp"
#include "vofa_plot.hpp"

/* 任务编号，对应中期考核题号 */
enum AppTask : uint8_t
{
    kTaskNone = 0U,
    kTask1Ibus = 1U,
    kTask3Servo = 3U,
    kTask4MotorSpeed = 4U,
    kTask5RemoteCar = 5U,
};

/* 调试时在 IDE 里修改这个值切换任务 */
extern "C"
{
    volatile uint8_t g_task_select = kTask4MotorSpeed;
}

/* 控制状态 */
static PID s_pid(kMotorPidKp, kMotorPidKi, kMotorPidKd, kMotorPidOutputLimit,
                 kMotorPidIntegralLimit);
static IbusDecoder s_ibus;
static float s_target_rpm = 0.0f;
static uint32_t s_last_control_tick = 0U;
static uint8_t s_active_task = kTaskNone;

/**
 * @brief 获取共享的调试日志对象。
 * @note 改变：首次调用时构造绑定 g_uart 的 Logger，之后返回同一对象。
 */
static Logger& GetLogger(void)
{
    static Logger s_logger(g_uart);
    return s_logger;
}

/**
 * @brief 解析上位机速度命令（V30 / V+30 / V-30 / V0）。
 * @note 改变：清空 g_uart 接收队列，更新 s_target_rpm（限幅 ±kMotorTargetRpmLimit）。
 */
static void HandleMotorCommandUart(void)
{
    Uart::Frame frame{};
    while (g_uart.Receive(frame))
    {
        if (frame.length < 2U || frame.data[0] != 'V')
        {
            continue;
        }

        uint16_t i = 1U;
        bool negative = false;
        if (frame.data[i] == '+' || frame.data[i] == '-')
        {
            negative = (frame.data[i] == '-');
            ++i;
        }

        int32_t value = 0;
        while (i < frame.length && frame.data[i] >= '0' && frame.data[i] <= '9')
        {
            value = (value * 10) + (frame.data[i] - '0');
            ++i;
        }

        float rpm = static_cast<float>(negative ? -value : value);
        if (rpm > kMotorTargetRpmLimit)
        {
            rpm = kMotorTargetRpmLimit;
        }
        else if (rpm < -kMotorTargetRpmLimit)
        {
            rpm = -kMotorTargetRpmLimit;
        }
        s_target_rpm = rpm;
    }
}

/**
 * @brief 题 1：iBus 接收并打印通道值。
 * @note 改变：清空 g_ibus_uart 队列并更新 s_ibus 解析状态与有效帧计数；有新帧时每 200 ms 通过 Logger 打印 14 路通道。
 */
static void Task1_Ibus(void)
{
    Uart::Frame frame{};
    while (g_ibus_uart.Receive(frame))
    {
        s_ibus.Feed(frame.data, frame.length);
    }

    static uint32_t s_last_print_tick = 0U;
    static uint32_t s_last_frame_count = 0U;
    const uint32_t now = osKernelGetTickCount();
    if ((now - s_last_print_tick) < 200U)
    {
        return;
    }
    s_last_print_tick = now;

    const uint32_t count = s_ibus.FrameCount();
    if (count == s_last_frame_count)
    {
        return;
    }
    s_last_frame_count = count;

    GetLogger().Printf(
        "iBUS #%lu: %u %u %u %u %u %u %u %u %u %u %u %u %u %u\r\n",
        static_cast<unsigned long>(count), static_cast<unsigned>(s_ibus.Channel(0)),
        static_cast<unsigned>(s_ibus.Channel(1)), static_cast<unsigned>(s_ibus.Channel(2)),
        static_cast<unsigned>(s_ibus.Channel(3)), static_cast<unsigned>(s_ibus.Channel(4)),
        static_cast<unsigned>(s_ibus.Channel(5)), static_cast<unsigned>(s_ibus.Channel(6)),
        static_cast<unsigned>(s_ibus.Channel(7)), static_cast<unsigned>(s_ibus.Channel(8)),
        static_cast<unsigned>(s_ibus.Channel(9)), static_cast<unsigned>(s_ibus.Channel(10)),
        static_cast<unsigned>(s_ibus.Channel(11)), static_cast<unsigned>(s_ibus.Channel(12)),
        static_cast<unsigned>(s_ibus.Channel(13)));
}

/**
 * @brief 题 3：舵机角度控制（待实现）。
 * @note 改变：无（占位函数）。
 */
static void Task3_Servo(void)
{
    /* TODO */
}

/**
 * @brief 题 4：M1 电机速度闭环与 VOFA 输出。
 * @note 改变：清空 g_uart 命令队列；每 kControlPeriodMs 更新 s_last_control_tick、s_pid 状态、g_encoder[0] 的转速与累计计数、g_motor[0] 的 PWM，并通过 g_uart 发送 2 通道 VOFA 帧。
 */
static void Task4_MotorSpeed(void)
{
    HandleMotorCommandUart();

    const uint32_t now = osKernelGetTickCount();
    if ((now - s_last_control_tick) < kControlPeriodMs)
    {
        return;
    }

    const float dt_s = static_cast<float>(now - s_last_control_tick) * 0.001f;
    s_last_control_tick = now;

    g_encoder[0].Update(dt_s);
    const float output = s_pid.Calculate(s_target_rpm, g_encoder[0].GetRpm(), dt_s);
    g_motor[0].SetSpeed(static_cast<int32_t>(output));

    const float vofa_values[2] = {g_encoder[0].GetRpm(), s_target_rpm};
    Vofa_SendFloats(g_uart, vofa_values, 2U);
}

/**
 * @brief 题 5：手柄遥控（待实现）。
 * @note 改变：无（占位函数）。
 */
static void Task5_RemoteCar(void)
{
    /* TODO */
}

/**
 * @brief 创建接收队列、执行板级初始化并复位控制状态。
 * @note 改变：创建 cmd/ibus 两个消息队列；Board_Init 启动串口接收、电机 PWM 与编码器；复位 s_pid、g_encoder[0]、s_target_rpm、s_active_task 和 s_last_control_tick。
 */
void AppInit(void)
{
    const osMessageQueueId_t cmd_queue =
        osMessageQueueNew(kCmdQueueDepth, sizeof(Uart::Frame), nullptr);
    const osMessageQueueId_t ibus_queue =
        osMessageQueueNew(kIbusQueueDepth, sizeof(Uart::Frame), nullptr);

    Board_Init(cmd_queue, ibus_queue);
    s_pid.Reset();
    g_encoder[0].Reset();
    s_target_rpm = 0.0f;
    s_active_task = kTaskNone;
    s_last_control_tick = osKernelGetTickCount();
}

/**
 * @brief 主循环：根据 g_task_select 选择并执行对应任务函数。
 * @note 改变：任务号变化时复位 s_pid、s_target_rpm、停止 g_motor[0] 并更新时间戳；执行对应任务函数；每轮 osDelay(1)。
 */
void AppLoop(void)
{
    const uint8_t task = g_task_select;
    if (task != s_active_task)
    {
        s_active_task = task;
        s_pid.Reset();
        s_target_rpm = 0.0f;
        g_motor[0].SetSpeed(0);
        s_last_control_tick = osKernelGetTickCount();
    }

    switch (task)
    {
    case kTask1Ibus:
        Task1_Ibus();
        break;
    case kTask3Servo:
        Task3_Servo();
        break;
    case kTask4MotorSpeed:
        Task4_MotorSpeed();
        break;
    case kTask5RemoteCar:
        Task5_RemoteCar();
        break;
    default:
        break;
    }

    osDelay(1U);
}
