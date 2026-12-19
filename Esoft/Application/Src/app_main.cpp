/**
 * @file    app_main.cpp
 * @author  KurumiPunch
 * @brief   业务入口：按 g_task_select 分发到对应任务文件。
 * @provides 提供的接口：AppInit()、AppLoop()、g_task_select 的定义；内部含 static ResetControlState() 用于任务切换复位。
 * @boundary 职责边界：负责任务选择、任务分发、全局控制状态复位和固定 10 ms 主循环节拍；不实现具体外设协议或业务动作。
 * @deps    依赖关系：app_main.h、<cstdint>、cmsis_os.h、app_config.hpp、board.hpp、tasks/task_*.hpp。
 * @usage   使用方法：由 RTOS 任务入口在调度器启动后调用 AppInit() 一次，并在循环中持续调用 AppLoop()；调试时修改 g_task_select 切换任务。
 */

#include "app_main.h"

#include <cstdint>

#include "cmsis_os.h"

#include "app_config.hpp"
#include "board.hpp"
#include "tasks/task_1_ibus.hpp"
#include "tasks/task_3_servo.hpp"
#include "tasks/task_4_motor_speed.hpp"
#include "tasks/task_5_remote_car.hpp"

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
    volatile uint8_t g_task_select = kTask1Ibus;
}

/* 当前正在运行的任务号，用于检测任务切换 */
static uint8_t s_active_task = kTaskNone;

/* 下一次 AppLoop 唤醒的绝对 tick */
static uint32_t s_next_wake_tick = 0U;

/**
 * @brief 复位题 3、题 4、题 5 的控制状态。
 * @note 改变：停止 g_motor[0]，并调用各任务自己的复位函数清空 PID、目标值、舵机状态和 iBus 连接状态。
 */
static void ResetControlState(void)
{
    /* 实现：停止电机，避免任务切换时保留上一任务的输出。改变：写 g_motor[0] 速度寄存器为 0。 */
    g_motor[0].SetSpeed(0);
    /* 实现：依次调用各任务的复位函数。改变：清空题 3/4/5 的目标值、PID 与连接状态。 */
    Task3_ServoReset();
    Task4_MotorSpeedReset();
    Task5_RemoteCarReset();
}

/**
 * @brief 创建接收队列、执行板级初始化并复位控制状态。
 * @note 改变：创建 cmd/ibus 两个消息队列；Board_Init 启动串口接收、电机 PWM 与编码器；复位 g_encoder[0]、s_active_task 并调用 ResetControlState。
 */
void AppInit(void)
{
    /* 实现：为上位机命令串口和 iBus 串口创建接收队列。改变：在 RTOS 堆上分配两个消息队列。 */
    const osMessageQueueId_t cmd_queue = osMessageQueueNew(kCmdQueueDepth, sizeof(Uart::Frame), nullptr);
    const osMessageQueueId_t ibus_queue = osMessageQueueNew(kIbusQueueDepth, sizeof(Uart::Frame), nullptr);

    /* 实现：启动板级外设并把接收队列绑定到两路串口。改变：启动电机 PWM、编码器计数和串口 DMA 接收。 */
    Board_Init(cmd_queue, ibus_queue);
    /* 实现：清空 M1 编码器累计计数，并把任务号和主循环节拍基准复位。改变：g_encoder[0]、s_active_task、s_next_wake_tick。 */
    g_encoder[0].Reset();
    s_active_task = kTaskNone;
    s_next_wake_tick = osKernelGetTickCount();
    /* 实现：统一复位所有控制任务的状态。改变：调用 ResetControlState 清空电机/舵机/PID 状态。 */
    ResetControlState();
}

/**
 * @brief 主循环：根据 g_task_select 选择并执行对应任务函数。
 * @note 改变：任务号变化时更新 s_active_task 并调用 ResetControlState；按 kControlPeriodMs 的绝对时间节拍执行任务，并用 osDelayUntil 等待下一拍。
 */
void AppLoop(void)
{
    /* 实现：检查所有串口的接收通道，必要时补挂 DMA 空闲接收。改变：可能重启 g_uarts 中某路的接收状态。 */
    for (Uart* port : g_uarts)
    {
        port->Service();
    }

    /* 实现：读取调试器当前选择的任务号。改变：只更新局部变量 task，不修改全局状态。 */
    uint8_t task = g_task_select;
    /* 实现：发现任务号变化时清空旧任务控制状态。改变：更新 s_active_task，并调用 ResetControlState。 */
    if (task != s_active_task)
    {
        s_active_task = task;
        ResetControlState();
    }

    /* 实现：按任务号分发到对应任务文件中的处理函数。改变：由各任务函数自行更新状态与外设。 */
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

    /* 实现：按固定 10 ms 绝对时间节拍等待下一拍。改变：s_next_wake_tick 增加 kControlPeriodMs，并调用 osDelayUntil。 */
    s_next_wake_tick += kControlPeriodMs;
    osDelayUntil(s_next_wake_tick);
}
