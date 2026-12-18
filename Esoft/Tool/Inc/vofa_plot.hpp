/**
 * @file    vofa_plot.hpp
 * @author  KurumiPunch
 * @brief   VOFA+ JustFloat 波形输出工具。
 * @provides 提供的接口：Vofa_SendFloats(Uart&, const float*, uint8_t) 接口。
 * @boundary 职责边界：只负责 VOFA+ JustFloat 浮点通道组帧；最多 8 通道，不做采样、格式解析或串口初始化。
 * @deps    依赖关系：bsp_uart_rtos.hpp。
 * @usage   使用方法：在需要发送波形的调用方准备 float 数组后调用 Vofa_SendFloats(uart, values, count)，count 最大 8；上位机 VOFA+ 选择 JustFloat 协议并按相同通道数解析。
 */

#ifndef __VOFA_PLOT_HPP
#define __VOFA_PLOT_HPP

#include "bsp_uart_rtos.hpp"

/**
 * @brief 按 VOFA+ JustFloat 格式发送通道数据。
 * @param uart 数据发送使用的串口对象。
 * @param values 浮点通道值数组首地址。
 * @param count 通道数量，最多 8 个。
 * @note 改变：将最多 8 通道浮点数据加 4 字节帧尾，阻塞写入 uart（超时 1000 ms）。
 */
void Vofa_SendFloats(Uart& uart, const float* values, uint8_t count);

#endif  // __VOFA_PLOT_HPP
