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
