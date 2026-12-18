/**
 * @file    task_1_ibus.hpp
 * @author  KurumiPunch
 * @brief   题 1 任务入口接口。
 * @provides 提供的接口：Task1_Ibus()。
 * @boundary 职责边界：只声明题 1 的任务入口；实现位于 Application/Src/tasks/task_1_ibus.cpp。
 * @deps    依赖关系：无直接依赖。
 * @usage   使用方法：由 task_1_ibus.cpp 实现；在调度代码中包含本文件并按任务号调用 Task1_Ibus()，不直接操作硬件。
 */

#ifndef __TASK_1_IBUS_HPP
#define __TASK_1_IBUS_HPP

/**
 * @brief 题 1：iBus 接收并打印通道值。
 * @note 改变：清空 g_ibus_uart 接收队列并更新内部解包状态；有新帧时每 200 ms 打印 14 路通道。
 */
void Task1_Ibus(void);

#endif  // __TASK_1_IBUS_HPP
