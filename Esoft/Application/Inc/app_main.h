/**
 * @file    app_main.h
 * @author  KurumiPunch
 * @brief   应用入口接口：任务选择与主循环。
 * @provides 提供的接口：全局任务选择变量 g_task_select，以及 C 链接的 AppInit()、AppLoop()。
 * @boundary 职责边界：只声明调度入口和任务选择变量；不包含各题任务实现，不暴露硬件对象。
 * @deps    依赖关系：<stdint.h>。
 * @usage   使用方法：在 RTOS 任务启动代码中包含本文件，初始化阶段调用 AppInit()，运行循环中调用 AppLoop()；通过 g_task_select 选择当前执行的任务。
 */

#ifndef __APP_MAIN_H
#define __APP_MAIN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /** @brief 当前选中的任务号，调试时在 IDE 中直接修改。 */
    extern volatile uint8_t g_task_select;

    /**
     * @brief 创建队列、初始化板级外设并复位控制状态。
     * @note 改变：创建两个接收队列，初始化串口/电机/编码器，并复位 PID、编码器计数、目标速度和任务状态。
     */
    void AppInit(void);

    /**
     * @brief 主循环，按 g_task_select 分发任务。
     * @note 改变：任务切换时复位控制状态并停车；每次调用执行当前任务函数并延时 1 ms。
     */
    void AppLoop(void);

#ifdef __cplusplus
}
#endif

#endif
