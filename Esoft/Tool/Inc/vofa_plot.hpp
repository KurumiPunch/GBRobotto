/**
 * @file    vofa_plot.hpp
 * @brief   VOFA+ JustFloat 波形输出工具。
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
