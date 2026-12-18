/**
 * @file    task_5_remote_car.cpp
 * @author  KurumiPunch
 * @brief   题 5：Xbox 手柄通过 iBus 遥控 M1 电机与舵机。
 * @provides 提供的接口：Task5_RemoteCar()、Task5_RemoteCarReset() 的定义。
 * @boundary 职责边界：只负责题 5 的 iBus 手柄映射、使能/死区/断链判断、M1 速度闭环、舵机目标更新和 VOFA 输出；不处理 USART1 文本命令，不配置外设。
 * @deps    依赖关系：tasks/task_5_remote_car.hpp、cmsis_os.h、app_config.hpp、board.hpp、ibus_decoder.hpp、pid.hpp、vofa_plot.hpp。
 * @usage   使用方法：在调度循环中调用 Task5_RemoteCar()；切换到其他任务或初始化时调用 Task5_RemoteCarReset()。
 *          手柄连 ESP32-C3 后按住 START（CH6）使能，左摇杆 Y 控 M1 转速，右摇杆 X 控舵机角度。
 */

#include "tasks/task_5_remote_car.hpp"

#include "cmsis_os.h"

#include "app_config.hpp"
#include "board.hpp"
#include "ibus_decoder.hpp"
#include "pid.hpp"
#include "vofa_plot.hpp"

namespace
{
PID s_pid(kMotorPidKp, kMotorPidKi, kMotorPidKd, kMotorPidOutputLimit, kMotorPidIntegralLimit);
IbusDecoder s_ibus;
float s_target_rpm = 0.0f;
uint32_t s_last_control_tick = 0U;
bool s_servo_ready = false;
float s_servo_target_deg = kServoInitAngleDeg;
float s_servo_actual_deg = kServoInitAngleDeg;
uint32_t s_last_servo_tick = 0U;
bool s_remote_has_frame = false;
uint32_t s_remote_last_rx_tick = 0U;

/**
 * @brief 将 iBus 通道值归一化到 -1..1 并应用中位死区。
 * @param channel iBus 通道值，范围 1000–2000。
 * @note 无，只读计算返回。
 */
float NormalizeRemoteChannel(uint16_t channel)
{
    /* 实现：把中位、半量程和死区从配置换算成本函数的局部参数。改变：只写局部变量，不改全局状态。 */
    const int32_t mid = static_cast<int32_t>(kRemoteChannelMid);
    const int32_t half_range = static_cast<int32_t>((kRemoteChannelMax - kRemoteChannelMin) / 2U);
    const int32_t deadzone = static_cast<int32_t>(kRemoteDeadzone);

    /* 实现：计算通道相对中位的偏移并限制到 ±半量程。改变：局部 delta。 */
    int32_t delta = static_cast<int32_t>(channel) - mid;
    if (delta > half_range)
    {
        delta = half_range;
    }
    else if (delta < -half_range)
    {
        delta = -half_range;
    }

    /* 实现：中位附近死区直接输出 0，避免摇杆静置抖动。改变：无，只返回 0.0f。 */
    if ((delta >= -deadzone) && (delta <= deadzone))
    {
        return 0.0f;
    }

    /* 实现：去掉死区后把剩余偏移线性归一化到 -1..1。改变：无，只返回归一化结果。 */
    const float sign = (delta > 0) ? 1.0f : -1.0f;
    const int32_t magnitude = ((delta > 0) ? delta : -delta) - deadzone;
    return sign * static_cast<float>(magnitude) / static_cast<float>(half_range - deadzone);
}

/**
 * @brief 将右摇杆 X 通道映射为舵机角度，死区内返回 false。
 * @param channel iBus 通道值。
 * @param angle_deg 输出角度，单位度。
 * @note 改变：仅当通道不在死区内时写 angle_deg；无其他状态改变。
 */
bool MapRemoteServoAngle(uint16_t channel, float& angle_deg)
{
    /* 实现：计算偏置并判断当前通道是否落在死区内。改变：只写局部变量；死区内直接返回 false。 */
    const int32_t delta = static_cast<int32_t>(channel) - static_cast<int32_t>(kRemoteChannelMid);
    const int32_t deadzone = static_cast<int32_t>(kRemoteDeadzone);
    if ((delta >= -deadzone) && (delta <= deadzone))
    {
        return false;
    }

    /* 实现：把通道归一化为 -1..1，再以中位角度为中心映射到 0–360°。改变：仅写输出参数 angle_deg。 */
    const float normalized = NormalizeRemoteChannel(channel);
    const float mid_angle = kServoMaxAngleDeg * 0.5f;
    angle_deg = mid_angle + (normalized * mid_angle);
    return true;
}

/**
 * @brief 首次进入题 5 时初始化舵机并回到中位。
 * @note 改变：置位 s_servo_ready；调用 g_servo.Init/SetAngle；更新 s_servo_target_deg、s_servo_actual_deg 和 s_last_servo_tick。
 */
void EnsureServoInitialized(void)
{
    /* 实现：已初始化则直接返回。改变：无，保持当前舵机状态。 */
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

    /* 实现：计算实际时间间隔并更新时间戳。改变：s_last_control_tick。 */
    const float dt_s = static_cast<float>(now - s_last_control_tick) * 0.001f;
    s_last_control_tick = now;

    /* 实现：采样编码器、执行 PID 并输出 PWM。改变：g_encoder[0]、s_pid 和 g_motor[0] 状态。 */
    g_encoder[0].Update(dt_s);
    const float output = s_pid.Calculate(s_target_rpm, g_encoder[0].GetRpm(), dt_s);
    g_motor[0].SetSpeed(static_cast<int32_t>(output));
    return true;
}

/**
 * @brief 读回舵机实际角度。
 * @note 改变：读回成功时更新 s_servo_actual_deg。
 */
void UpdateServoReadback(void)
{
    /* 实现：读回当前位置，成功时更新角度缓存。改变：仅在读成功时覆盖 s_servo_actual_deg。 */
    float actual_deg = s_servo_actual_deg;
    if (g_servo.ReadAngle(actual_deg))
    {
        s_servo_actual_deg = actual_deg;
    }
}
}  // namespace

/**
 * @brief 题 5：Xbox 手柄通过 iBus 遥控 M1 电机与舵机。
 * @note 改变：解析 g_ibus_uart 的 iBus 帧；CH1 映射到 s_target_rpm，CH0 映射到 s_servo_target_deg，CH6 高于阈值才使能；按周期执行 M1 速度闭环、舵机回读，并通过 g_uart 发送“电机实际转速 + 舵机实际角度”两通道 VOFA 帧。
 */
void Task5_RemoteCar(void)
{
    /* 实现：首次进入时初始化舵机并回到中位。改变：可能初始化舵机寄存器与 s_servo_* 状态。 */
    EnsureServoInitialized();

    /* 实现：遍历 iBus 接收队列，喂给解码器并标记是否得到新有效帧。改变：s_ibus 内部缓冲、通道值、帧计数及局部 got_valid_frame。 */
    Uart::Frame frame{};
    bool got_valid_frame = false;
    while (g_ibus_uart.Receive(frame))
    {
        if (s_ibus.Feed(frame.data, frame.length))
        {
            got_valid_frame = true;
        }
    }

    /* 实现：读取当前 tick；收到有效帧时记录接收时刻。改变：s_remote_last_rx_tick、s_remote_has_frame。 */
    const uint32_t now = osKernelGetTickCount();
    if (got_valid_frame)
    {
        s_remote_last_rx_tick = now;
        s_remote_has_frame = true;
    }

    /* 实现：判断链路是否超时以及 CH6 是否达到使能阈值。改变：只计算局部 link_ok 与 armed。 */
    const bool link_ok = s_remote_has_frame && ((now - s_remote_last_rx_tick) < kRemoteLinkTimeoutMs);
    const bool armed = link_ok && (s_ibus.Channel(6) >= kRemoteArmThreshold);

    /* 实现：使能时用 CH1 更新电机目标转速，用 CH0 更新舵机目标角度；未使能时只把电机目标清零。改变：s_target_rpm、s_servo_target_deg 与舵机目标位置。 */
    if (armed)
    {
        s_target_rpm = NormalizeRemoteChannel(s_ibus.Channel(1)) * kRemoteSpeedMaxRpm;

        float servo_angle_deg = s_servo_target_deg;
        if (MapRemoteServoAngle(s_ibus.Channel(0), servo_angle_deg))
        {
            const float diff = servo_angle_deg - s_servo_target_deg;
            if ((diff > 0.1f) || (diff < -0.1f))
            {
                s_servo_target_deg = servo_angle_deg;
                g_servo.SetAngle(s_servo_target_deg);
            }
        }
    }
    else
    {
        s_target_rpm = 0.0f;
    }

    /* 实现：每个循环尝试执行一次电机速度闭环。改变：到控制周期时更新编码器采样、PID 与电机 PWM。 */
    UpdateMotorSpeedControl(now);
    /* 实现：按舵机读取周期读回角度并发送 VOFA 数据。改变：s_servo_actual_deg、s_last_servo_tick 与 g_uart 发送缓冲。 */
    if ((now - s_last_servo_tick) >= kServoReadPeriodMs)
    {
        s_last_servo_tick = now;
        UpdateServoReadback();
        const float vofa_values[2] = {g_encoder[0].GetRpm(), s_servo_actual_deg};
        Vofa_SendFloats(g_uart, vofa_values, 2U);
    }
}

/**
 * @brief 复位题 5 手柄遥控状态。
 * @note 改变：清空 PID、目标转速、舵机状态和 iBus 连接状态。
 */
void Task5_RemoteCarReset(void)
{
    /* 实现：清空电机控制器状态与目标转速。改变：s_pid、s_target_rpm、s_last_control_tick。 */
    s_pid.Reset();
    s_target_rpm = 0.0f;
    s_last_control_tick = osKernelGetTickCount();
    /* 实现：复位舵机初始化标记、目标/实际角度与回读时刻。改变：s_servo_* 状态。 */
    s_servo_ready = false;
    s_servo_target_deg = kServoInitAngleDeg;
    s_servo_actual_deg = kServoInitAngleDeg;
    s_last_servo_tick = osKernelGetTickCount();
    /* 实现：清空 iBus 链路状态。改变：s_remote_has_frame、s_remote_last_rx_tick。 */
    s_remote_has_frame = false;
    s_remote_last_rx_tick = 0U;
}
