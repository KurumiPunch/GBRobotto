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
/* 题 4 速度环 PID，参数来自 app_config.hpp */
static PID s_pid(kMotorPidKp, kMotorPidKi, kMotorPidKd, kMotorPidOutputLimit,
                 kMotorPidIntegralLimit);
/* 题 1 iBus 协议解包器 */
static IbusDecoder s_ibus;
/* 题 4 当前目标转速，单位 rpm */
static float s_target_rpm = 0.0f;
/* 题 4 上一次速度环执行时刻，单位 ms */
static uint32_t s_last_control_tick = 0U;
/* 当前正在运行的任务号，用于检测任务切换 */
static uint8_t s_active_task = kTaskNone;
/* 题 3 舵机是否已完成首次初始化 */
static bool s_servo_ready = false;
/* 题 3 舵机目标角度，单位度 */
static float s_servo_target_deg = kServoInitAngleDeg;
/* 题 3 舵机回读的实际角度，单位度 */
static float s_servo_actual_deg = kServoInitAngleDeg;
/* 题 3 上一次位置回读和 VOFA 发送时刻，单位 ms */
static uint32_t s_last_servo_tick = 0U;

/**
 * @brief 获取共享的调试日志对象。
 * @note 改变：首次调用时构造绑定 g_uart 的 Logger，之后返回同一对象。
 */
static Logger& GetLogger(void)
{
    /* 首次调用时创建，后续返回同一个 Logger 对象 */
    static Logger s_logger(g_uart);
    return s_logger;
}

/**
 * @brief 解析上位机速度命令（V30 / V+30 / V-30 / V0）。
 * @note 改变：清空 g_uart 接收队列，更新 s_target_rpm（限幅 ±kMotorTargetRpmLimit）。
 */
static void HandleMotorCommandUart(void)
{
    /* 用于存放从 g_uart 队列取出的单帧数据 */
    Uart::Frame frame{};
    /* 非阻塞取完 g_uart 接收队列中的所有帧 */
    while (g_uart.Receive(frame))
    {
        /* 只处理以 'V' 开头的速度命令 */
        if (frame.length < 2U || frame.data[0] != 'V')
        {
            continue;
        }

        /* 从 'V' 后面开始解析可选的符号和数字 */
        uint16_t i = 1U;
        bool negative = false;
        if (frame.data[i] == '+' || frame.data[i] == '-')
        {
            /* 记录符号并跳过符号位 */
            negative = (frame.data[i] == '-');
            ++i;
        }

        /* 逐位累加十进制数字 */
        int32_t value = 0;
        while (i < frame.length && frame.data[i] >= '0' && frame.data[i] <= '9')
        {
            value = (value * 10) + (frame.data[i] - '0');
            ++i;
        }

        /* 套用符号并转换成正负目标转速 */
        float rpm = static_cast<float>(negative ? -value : value);
        /* 对目标转速做对称限幅 */
        if (rpm > kMotorTargetRpmLimit)
        {
            rpm = kMotorTargetRpmLimit;
        }
        else if (rpm < -kMotorTargetRpmLimit)
        {
            rpm = -kMotorTargetRpmLimit;
        }
        /* 保存限幅后的目标值给题 4 速度环使用 */
        s_target_rpm = rpm;
    }
}

/**
 * @brief 解析上位机舵机角度命令（A90 / A+90 / A-90）。
 * @note 改变：清空 g_uart 接收队列，更新 s_servo_target_deg（限幅 0–kServoMaxAngleDeg），并向 g_servo 发送目标角度。
 */
static void HandleServoCommandUart(void)
{
    /* 用于存放从 g_uart 队列取出的单帧数据 */
    Uart::Frame frame{};
    /* 非阻塞取完 g_uart 接收队列中的所有帧 */
    while (g_uart.Receive(frame))
    {
        /* 只处理以 'A' 开头的角度命令 */
        if (frame.length < 2U || frame.data[0] != 'A')
        {
            continue;
        }

        /* 从 'A' 后面开始解析可选的符号和数字 */
        uint16_t i = 1U;
        bool negative = false;
        bool has_digit = false;
        if (frame.data[i] == '+' || frame.data[i] == '-')
        {
            /* 记录符号并跳过符号位 */
            negative = (frame.data[i] == '-');
            ++i;
        }

        /* 逐位累加十进制数字，并提前限制到最大角度 */
        int32_t value = 0;
        while (i < frame.length && frame.data[i] >= '0' && frame.data[i] <= '9')
        {
            has_digit = true;
            value = (value * 10) + (frame.data[i] - '0');
            if (value > static_cast<int32_t>(kServoMaxAngleDeg))
            {
                value = static_cast<int32_t>(kServoMaxAngleDeg);
            }
            ++i;
        }
        /* 只有符号、没有数字的命令直接丢弃 */
        if (!has_digit)
        {
            continue;
        }

        /* 套用符号并限制在 0 到最大角度之间 */
        float angle = static_cast<float>(negative ? -value : value);
        if (angle < 0.0f)
        {
            angle = 0.0f;
        }
        else if (angle > kServoMaxAngleDeg)
        {
            angle = kServoMaxAngleDeg;
        }
        /* 更新目标角度并发送给舵机 */
        s_servo_target_deg = angle;
        g_servo.SetAngle(angle);
    }
}

/**
 * @brief 题 1：iBus 接收并打印通道值。
 * @note 改变：清空 g_ibus_uart 队列并更新 s_ibus 解析状态与有效帧计数；有新帧时每 200 ms 通过 Logger 打印 14 路通道。
 */
static void Task1_Ibus(void)
{
    /* 用于存放从 g_ibus_uart 队列取出的单帧数据 */
    Uart::Frame frame{};
    /* 取完队列中的所有 iBus 帧并逐帧喂给解包器 */
    while (g_ibus_uart.Receive(frame))
    {
        s_ibus.Feed(frame.data, frame.length);
    }

    /* 记录上次打印时刻和上次已打印的帧计数，用于节流和去重 */
    static uint32_t s_last_print_tick = 0U;
    static uint32_t s_last_frame_count = 0U;
    /* 读取当前系统节拍数（ms） */
    const uint32_t now = osKernelGetTickCount();
    /* 200 ms 内只打印一次 */
    if ((now - s_last_print_tick) < 200U)
    {
        return;
    }
    /* 更新打印时刻 */
    s_last_print_tick = now;

    /* 获取当前有效帧总数 */
    const uint32_t count = s_ibus.FrameCount();
    /* 帧数没有变化就不重复打印 */
    if (count == s_last_frame_count)
    {
        return;
    }
    /* 记录本次已打印的帧数 */
    s_last_frame_count = count;

    /* 打印帧计数和 14 个通道值 */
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
 * @brief 题 3：单 STS3215 舵机角度控制，读回位置并输出 VOFA。
 * @note 改变：首次进入时使能扭矩并发送 kServoInitAngleDeg；解析 g_uart 的 A 命令；每 kServoReadPeriodMs 读回当前位置并通过 g_uart 发送实际/目标两通道 VOFA 帧。
 */
static void Task3_Servo(void)
{
    /* 首次进入题 3 时初始化舵机并回到中位 */
    if (!s_servo_ready)
    {
        /* 标记已初始化，避免每次循环重复初始化 */
        s_servo_ready = true;
        /* 使能舵机扭矩 */
        g_servo.Init();
        /* 发送中位目标角度 */
        g_servo.SetAngle(kServoInitAngleDeg);
        /* 同步目标角度和实际角度的初值 */
        s_servo_target_deg = kServoInitAngleDeg;
        s_servo_actual_deg = kServoInitAngleDeg;
        /* 记录本次初始化的时刻 */
        s_last_servo_tick = osKernelGetTickCount();
    }

    /* 解析上位机发来的 A 角度命令 */
    HandleServoCommandUart();

    /* 读取当前系统节拍数（ms） */
    const uint32_t now = osKernelGetTickCount();
    /* 按 kServoReadPeriodMs 控制位置回读和 VOFA 发送频率 */
    if ((now - s_last_servo_tick) < kServoReadPeriodMs)
    {
        return;
    }
    /* 更新本次回读时刻 */
    s_last_servo_tick = now;

    /* 先保留上次的有效角度，读取成功才覆盖 */
    float actual_deg = s_servo_actual_deg;
    /* 读回舵机当前位置 */
    if (g_servo.ReadAngle(actual_deg))
    {
        s_servo_actual_deg = actual_deg;
    }

    /* 组两通道数据：通道 0 实际角度，通道 1 目标角度 */
    const float vofa_values[2] = {s_servo_actual_deg, s_servo_target_deg};
    /* 通过 USART1 发送 VOFA 帧 */
    Vofa_SendFloats(g_uart, vofa_values, 2U);
}

/**
 * @brief 题 4：M1 电机速度闭环与 VOFA 输出。
 * @note 改变：清空 g_uart 命令队列；每 kControlPeriodMs 更新 s_last_control_tick、s_pid 状态、g_encoder[0] 的转速与累计计数、g_motor[0] 的 PWM，并通过 g_uart 发送 2 通道 VOFA 帧。
 */
static void Task4_MotorSpeed(void)
{
    /* 先取走上位机发来的速度命令 */
    HandleMotorCommandUart();

    /* 读取当前系统节拍数（ms） */
    const uint32_t now = osKernelGetTickCount();
    /* 按 kControlPeriodMs 控制速度环执行周期 */
    if ((now - s_last_control_tick) < kControlPeriodMs)
    {
        return;
    }

    /* 计算本次控制周期的时间间隔，单位秒 */
    const float dt_s = static_cast<float>(now - s_last_control_tick) * 0.001f;
    /* 更新上一次控制时刻 */
    s_last_control_tick = now;

    /* 采样 M1 编码器并更新当前转速 */
    g_encoder[0].Update(dt_s);
    /* 用 PID 计算 M1 电机输出量 */
    const float output = s_pid.Calculate(s_target_rpm, g_encoder[0].GetRpm(), dt_s);
    /* 把输出量写入 M1 电机 PWM */
    g_motor[0].SetSpeed(static_cast<int32_t>(output));

    /* 组两通道数据：通道 0 实际转速，通道 1 目标转速 */
    const float vofa_values[2] = {g_encoder[0].GetRpm(), s_target_rpm};
    /* 通过 USART1 发送 VOFA 帧 */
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
 * @brief 复位题 3、题 4 的控制状态。
 * @note 改变：清空 s_pid 历史状态，s_target_rpm 清零，停止 g_motor[0]，刷新控制与舵机时间戳，复位舵机目标/实际角度和初始化标记。
 */
static void ResetControlState(void)
{
    /* 读取当前系统节拍数（ms），供两个任务的时间戳使用 */
    const uint32_t now = osKernelGetTickCount();
    /* 清空 PID 历史状态 */
    s_pid.Reset();
    /* 题 4 目标转速清零 */
    s_target_rpm = 0.0f;
    /* 停止 M1 电机 */
    g_motor[0].SetSpeed(0);
    /* 复位题 4 的控制时刻 */
    s_last_control_tick = now;
    /* 复位题 3 舵机状态，使下一次进入题 3 时重新初始化 */
    s_servo_ready = false;
    s_servo_target_deg = kServoInitAngleDeg;
    s_servo_actual_deg = kServoInitAngleDeg;
    /* 复位题 3 的回读时刻 */
    s_last_servo_tick = now;
}

/**
 * @brief 创建接收队列、执行板级初始化并复位控制状态。
 * @note 改变：创建 cmd/ibus 两个消息队列；Board_Init 启动串口接收、电机 PWM 与编码器；复位 g_encoder[0]、s_active_task 并调用 ResetControlState 复位题 3、题 4 控制状态。
 */
void AppInit(void)
{
    /* 创建上位机命令串口接收队列 */
    const osMessageQueueId_t cmd_queue =
        osMessageQueueNew(kCmdQueueDepth, sizeof(Uart::Frame), nullptr);
    /* 创建 iBus 串口接收队列 */
    const osMessageQueueId_t ibus_queue =
        osMessageQueueNew(kIbusQueueDepth, sizeof(Uart::Frame), nullptr);

    /* 绑定串口队列并初始化电机 PWM 和编码器 */
    Board_Init(cmd_queue, ibus_queue);
    /* 清空 M1 编码器计数和累计值 */
    g_encoder[0].Reset();
    /* 初始时没有运行任何任务 */
    s_active_task = kTaskNone;
    /* 复位题 3、题 4 的控制状态 */
    ResetControlState();
}

/**
 * @brief 主循环：根据 g_task_select 选择并执行对应任务函数。
 * @note 改变：任务号变化时更新 s_active_task 并调用 ResetControlState；执行对应任务函数；每轮 osDelay(1)。
 */
void AppLoop(void)
{
    /* 读取调试器中设置的任务号 */
    const uint8_t task = g_task_select;
    /* 任务号发生变化时清理上一个任务留下的状态 */
    if (task != s_active_task)
    {
        /* 记录新的当前任务 */
        s_active_task = task;
        /* 复位题 3、题 4 的控制状态 */
        ResetControlState();
    }

    switch (task)
    {
    /* 题 1：iBus 遥控解包打印 */
    case kTask1Ibus:
        Task1_Ibus();
        break;
    /* 题 3：舵机角度控制 */
    case kTask3Servo:
        Task3_Servo();
        break;
    /* 题 4：M1 电机速度闭环 */
    case kTask4MotorSpeed:
        Task4_MotorSpeed();
        break;
    /* 题 5：手柄遥控 */
    case kTask5RemoteCar:
        Task5_RemoteCar();
        break;
    default:
        break;
    }

    /* 1 ms 调度节拍 */
    osDelay(1U);
}
