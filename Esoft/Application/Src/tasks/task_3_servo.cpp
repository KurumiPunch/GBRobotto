/**
 * @file    task_3_servo.cpp
 * @author  KurumiPunch
 * @brief   题 3：单 STS3215 舵机角度控制。
 * @provides 提供的接口：Task3_Servo()、Task3_ServoReset() 的定义。
 * @boundary 职责边界：只负责题 3 单舵机的 A 命令解析、目标/实际角度状态、初始化、回读和 VOFA 输出；不配置串口/GPIO，也不控制电机。
 * @deps    依赖关系：tasks/task_3_servo.hpp、cmsis_os.h、app_config.hpp、board.hpp、vofa_plot.hpp。
 * @usage   使用方法：在调度循环中调用 Task3_Servo()；切换到其他任务或初始化时调用 Task3_ServoReset()。
 *          通过上位机串口发送 A<角度>（0–360，无空格，如 A90）控制舵机。
 */

#include "tasks/task_3_servo.hpp"

#include "cmsis_os.h"

#include "app_config.hpp"
#include "board.hpp"
#include "vofa_plot.hpp"

namespace
{
bool s_servo_ready = false;
float s_servo_target_deg = kServoInitAngleDeg;
float s_servo_actual_deg = kServoInitAngleDeg;
uint32_t s_last_servo_tick = 0U;
constexpr uint16_t kCmdLineBytes = 16U;
char s_cmd_line[kCmdLineBytes] = {};
uint16_t s_cmd_line_len = 0U;

/**
 * @brief 解析一段 A 角度命令并下发舵机。
 * @param data 命令行首地址。
 * @param length 命令行长度。
 * @note 改变：更新 s_servo_target_deg 并调用 g_servo.SetAngle 改变舵机目标角度；非法行不修改状态。
 */
void ProcessServoCommand(const char* data, uint16_t length)
{
    /* 实现：过滤长度不足或不以 A 开头的命令。改变：不合法时仅丢弃当前命令。 */
    if (length < 2U || data[0] != 'A')
    {
        return;
    }

    /* 实现：识别 A 后面的可选正负号。改变：局部位索引和 negative 标志。 */
    uint16_t i = 1U;
    bool negative = false;
    bool has_digit = false;
    if (data[i] == '+' || data[i] == '-')
    {
        negative = (data[i] == '-');
        ++i;
    }

    /* 实现：逐位解析十进制角度并限制不超过 kServoMaxAngleDeg。改变：局部 value 与 i。 */
    int32_t value = 0;
    while (i < length && data[i] >= '0' && data[i] <= '9')
    {
        has_digit = true;
        value = (value * 10) + (data[i] - '0');
        if (value > static_cast<int32_t>(kServoMaxAngleDeg))
        {
            value = static_cast<int32_t>(kServoMaxAngleDeg);
        }
        ++i;
    }
    /* 实现：命令里没有数字时丢弃。改变：不修改舵机目标。 */
    if (!has_digit)
    {
        return;
    }

    /* 实现：应用符号和 0–360° 限幅后下发目标角度。改变：s_servo_target_deg 与舵机目标位置寄存器。 */
    float angle = static_cast<float>(negative ? -value : value);
    if (angle < 0.0f)
    {
        angle = 0.0f;
    }
    else if (angle > kServoMaxAngleDeg)
    {
        angle = kServoMaxAngleDeg;
    }
    s_servo_target_deg = angle;
    g_servo.SetAngle(angle);
}

/**
 * @brief 从 g_uart 取帧并拼接 A 角度命令。
 * @note 改变：清空 g_uart 命令队列；把收到的字节追加到 s_cmd_line；遇到换行、新的 A 前缀或一帧结束时尝试解析完整命令。
 */
void HandleServoCommandUart(void)
{
    /* 实现：逐帧取出上位机命令串口数据。改变：取出后清空 g_uart 接收队列中的当前帧。 */
    Uart::Frame frame{};
    while (g_uart.Receive(frame))
    {
        /* 实现：逐字节拼接命令行，兼容终端逐字符发送。改变：s_cmd_line、s_cmd_line_len。 */
        for (uint16_t i = 0U; i < frame.length; ++i)
        {
            const char ch = static_cast<char>(frame.data[i]);
            if (ch == '\r' || ch == '\n')
            {
                /* 实现：收到行结束符时解析整行命令并清空缓冲。改变：s_servo_target_deg 与 s_cmd_line_len。 */
                if (s_cmd_line_len > 0U)
                {
                    ProcessServoCommand(s_cmd_line, s_cmd_line_len);
                    s_cmd_line_len = 0U;
                }
                continue;
            }

            /* 实现：连续发送多条命令且没有换行时，遇到新的 A 前缀先解析上一条。改变：s_servo_target_deg 与 s_cmd_line_len。 */
            if ((ch == 'A') && (s_cmd_line_len > 0U))
            {
                ProcessServoCommand(s_cmd_line, s_cmd_line_len);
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

        /* 实现：一帧结束时即使没有换行也尝试解析当前缓冲，兼容按帧发送。改变：s_servo_target_deg（命令合法时）。 */
        if (s_cmd_line_len > 0U)
        {
            ProcessServoCommand(s_cmd_line, s_cmd_line_len);
        }
    }
}

/**
 * @brief 首次进入题 3 时初始化舵机并回到中位。
 * @note 改变：置位 s_servo_ready；调用 g_servo.Init/SetAngle；更新 s_servo_target_deg、s_servo_actual_deg 和 s_last_servo_tick。
 */
void EnsureServoInitialized(void)
{
    /* 实现：已经初始化过则直接返回。改变：无，保持当前舵机状态。 */
    if (s_servo_ready)
    {
        return;
    }

    /* 实现：标记初始化、使能扭矩并发送中位角度。改变：s_servo_ready、舵机寄存器、目标/实际角度和回读时刻。 */
    s_servo_ready = true;
    g_servo.Init();
    g_servo.SetAngle(kServoInitAngleDeg);
    s_servo_target_deg = kServoInitAngleDeg;
    s_servo_actual_deg = kServoInitAngleDeg;
    s_last_servo_tick = osKernelGetTickCount();
}

/**
 * @brief 读回舵机实际角度。
 * @note 改变：读回成功时更新 s_servo_actual_deg。
 */
void UpdateServoReadback(void)
{
    /* 实现：读回舵机当前位置，成功时更新角度缓存。改变：仅在读成功时覆盖 s_servo_actual_deg。 */
    float actual_deg = s_servo_actual_deg;
    if (g_servo.ReadAngle(actual_deg))
    {
        s_servo_actual_deg = actual_deg;
    }
}
}  // namespace

/**
 * @brief 题 3：单 STS3215 舵机角度控制，读回位置并输出 VOFA。
 * @note 改变：首次进入时使能扭矩并发送 kServoInitAngleDeg；解析 g_uart 的 A 命令；每 kServoReadPeriodMs 读回当前位置并通过 g_uart 发送目标/实际两通道 VOFA 帧。
 */
void Task3_Servo(void)
{
    /* 实现：首次进入时初始化舵机并处理一次上位机角度命令。改变：可能更新舵机目标角度。 */
    EnsureServoInitialized();
    HandleServoCommandUart();

    /* 实现：按 kServoReadPeriodMs 限制读回和 VOFA 发送频率。改变：到周期时更新 s_last_servo_tick。 */
    const uint32_t now = osKernelGetTickCount();
    if ((now - s_last_servo_tick) < kServoReadPeriodMs)
    {
        return;
    }
    s_last_servo_tick = now;

    /* 实现：读回当前位置并发送目标/实际角度两通道波形。改变：s_servo_actual_deg 与 g_uart 发送缓冲。 */
    UpdateServoReadback();
    const float vofa_values[2] = {s_servo_target_deg, s_servo_actual_deg};
    Vofa_SendFloats(g_uart, vofa_values, 2U);
}

/**
 * @brief 复位题 3 舵机控制状态。
 * @note 改变：清空舵机初始化标记与目标/实际角度，并刷新回读时刻。
 */
void Task3_ServoReset(void)
{
    /* 实现：清空初始化标记并恢复默认角度。改变：s_servo_ready、目标/实际角度与回读时刻。 */
    s_servo_ready = false;
    s_servo_target_deg = kServoInitAngleDeg;
    s_servo_actual_deg = kServoInitAngleDeg;
    s_last_servo_tick = osKernelGetTickCount();
    s_cmd_line_len = 0U;
}
