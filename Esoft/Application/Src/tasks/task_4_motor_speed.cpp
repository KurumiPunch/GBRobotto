/**
 * @file    task_4_motor_speed.cpp
 * @author  KurumiPunch
 * @brief   题 4：M1 电机速度闭环与 VOFA 输出。
 * @provides 提供的接口：Task4_MotorSpeed()、Task4_MotorSpeedReset() 的定义。
 * @boundary 职责边界：只负责题 4 的 V 命令解析、M1 速度闭环和 VOFA 输出；不初始化 PWM/编码器外设，不控制其他电机或舵机。
 * @deps    依赖关系：tasks/task_4_motor_speed.hpp、cmsis_os.h、app_config.hpp、board.hpp、pid.hpp、vofa_plot.hpp。
 * @usage   使用方法：在调度循环中调用 Task4_MotorSpeed()；切换到其他任务或初始化时调用 Task4_MotorSpeedReset()。
 *          通过上位机串口发送 V<rpm>（如 V30、V-30、V0）设置 M1 目标转速。
 */

#include "tasks/task_4_motor_speed.hpp"

#include "cmsis_os.h"

#include "app_config.hpp"
#include "board.hpp"
#include "pid.hpp"
#include "vofa_plot.hpp"

namespace
{
PID s_pid(kMotorPidKp, kMotorPidKi, kMotorPidKd, kMotorPidOutputLimit, kMotorPidIntegralLimit);
float s_target_rpm = 0.0f;
uint32_t s_last_control_tick = 0U;
constexpr uint16_t kCmdLineBytes = 16U;
char s_cmd_line[kCmdLineBytes] = {};
uint16_t s_cmd_line_len = 0U;

/**
 * @brief 解析一段 V 速度命令。
 * @param data 命令行首地址。
 * @param length 命令行长度。
 * @note 改变：更新 s_target_rpm 并限幅到 kMotorTargetRpmLimit；非法行不修改状态。
 */
void ProcessMotorCommand(const char* data, uint16_t length)
{
    /* 实现：过滤长度不足或不以 V 开头的命令。改变：不合法时仅丢弃当前命令。 */
    if (length < 2U || data[0] != 'V')
    {
        return;
    }

    /* 实现：识别可选正负号。改变：局部位索引和 negative 标志。 */
    uint16_t i = 1U;
    bool negative = false;
    if (data[i] == '+' || data[i] == '-')
    {
        negative = (data[i] == '-');
        ++i;
    }

    /* 实现：解析十进制速度值。改变：局部 value 与 i。 */
    int32_t value = 0;
    while (i < length && data[i] >= '0' && data[i] <= '9')
    {
        value = (value * 10) + (data[i] - '0');
        ++i;
    }

    /* 实现：按符号还原速度并限制到 ±kMotorTargetRpmLimit。改变：更新 s_target_rpm；目标为 0 时清 PID 历史，避免停车后残留积分。 */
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
    if (rpm == 0.0f)
    {
        s_pid.Reset();
    }
}

/**
 * @brief 从 g_uart 取帧并拼接 V 速度命令。
 * @note 改变：清空 g_uart 命令队列；把收到的字节追加到 s_cmd_line；遇到换行、新的 V 前缀或一帧结束时尝试解析完整命令。
 */
void HandleMotorCommandUart(void)
{
    /* 实现：逐帧取出上位机速度命令。改变：取出后清空 g_uart 接收队列中的当前帧。 */
    Uart::Frame frame{};
    while (g_uart.Receive(frame))
    {
        /* 实现：逐字节拼接命令行，兼容终端逐字符发送。改变：s_cmd_line、s_cmd_line_len。 */
        for (uint16_t i = 0U; i < frame.length; ++i)
        {
            const char ch = static_cast<char>(frame.data[i]);
            if (ch == '\r' || ch == '\n')
            {
                /* 实现：收到行结束符时解析整行命令并清空缓冲。改变：s_target_rpm 与 s_cmd_line_len。 */
                if (s_cmd_line_len > 0U)
                {
                    ProcessMotorCommand(s_cmd_line, s_cmd_line_len);
                    s_cmd_line_len = 0U;
                }
                continue;
            }

            /* 实现：连续发送多条命令且没有换行时，遇到新的 V 前缀先解析上一条。改变：s_target_rpm 与 s_cmd_line_len。 */
            if ((ch == 'V') && (s_cmd_line_len > 0U))
            {
                ProcessMotorCommand(s_cmd_line, s_cmd_line_len);
                s_cmd_line_len = 0U;
            }

            /* 实现：把普通字符存入命令行缓冲，超长时丢弃当前行。改变：s_cmd_line 与 s_cmd_line_len。 */
            if (s_cmd_line_len < (kCmdLineBytes - 1U))
            {
                s_cmd_line[s_cmd_line_len++] = ch;
            }
            else
            {
                s_cmd_line_len = 0U;
            }
        }

        /* 实现：一帧结束时即使没有换行也尝试解析当前缓冲，兼容按帧发送。改变：s_target_rpm（命令合法时）。 */
        if (s_cmd_line_len > 0U)
        {
            ProcessMotorCommand(s_cmd_line, s_cmd_line_len);
        }
    }
}

/**
 * @brief 按控制周期执行 M1 速度环并下发 PWM。
 * @param now 当前系统 tick，单位 ms。
 * @note 改变：到周期时更新 s_last_control_tick、g_encoder[0] 与 s_pid 状态、g_motor[0] 的 PWM；返回是否执行。
 */
bool UpdateMotorSpeedControl(uint32_t now)
{
    /* 实现：检查是否到达控制周期。改变：未到周期时不修改任何状态并返回 false。 */
    if ((now - s_last_control_tick) < kControlPeriodMs)
    {
        return false;
    }

    /* 实现：计算距上次控制的实际时间并更新时间戳。改变：s_last_control_tick。 */
    const float dt_s = static_cast<float>(now - s_last_control_tick) * 0.001f;
    s_last_control_tick = now;

    /* 实现：采样编码器、执行 PID 并输出 PWM。改变：g_encoder[0]、s_pid 和 g_motor[0] 状态。 */
    g_encoder[0].Update(dt_s);
    const float output = s_pid.Calculate(s_target_rpm, g_encoder[0].GetRpm(), dt_s);
    g_motor[0].SetSpeed(static_cast<int32_t>(output));
    return true;
}
}  // namespace

/**
 * @brief 题 4：M1 电机速度闭环与 VOFA 输出。
 * @note 改变：清空 g_uart 命令队列；每 kControlPeriodMs 更新 PID 状态、g_encoder[0] 的转速与累计计数、g_motor[0] 的 PWM，并通过 g_uart 发送目标/实际两通道 VOFA 帧。
 */
void Task4_MotorSpeed(void)
{
    /* 实现：先处理可能到达的上位机速度命令。改变：可能更新 s_target_rpm。 */
    HandleMotorCommandUart();

    /* 实现：按控制周期执行一次速度环。改变：未到周期时直接返回，不发送波形。 */
    const uint32_t now = osKernelGetTickCount();
    if (!UpdateMotorSpeedControl(now))
    {
        return;
    }

    /* 实现：发送目标转速和实际转速两通道 VOFA 数据。改变：阻塞写入 g_uart 发送缓冲。 */
    const float vofa_values[2] = {s_target_rpm, g_encoder[0].GetRpm()};
    Vofa_SendFloats(g_uart, vofa_values, 2U);
}

/**
 * @brief 复位题 4 电机速度控制状态。
 * @note 改变：清空 PID 状态、目标转速和控制时刻。
 */
void Task4_MotorSpeedReset(void)
{
    /* 实现：清空 PID、目标转速并重置控制时间戳。改变：s_pid、s_target_rpm、s_last_control_tick。 */
    s_pid.Reset();
    s_target_rpm = 0.0f;
    s_last_control_tick = osKernelGetTickCount();
    s_cmd_line_len = 0U;
}
