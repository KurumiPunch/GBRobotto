/**
 * @file    vofa_plot.hpp
 * @brief   VOFA+ JustFloat 波形输出工具。
 */

#ifndef __VOFA_PLOT_HPP
#define __VOFA_PLOT_HPP

#include "bsp_uart_rtos.hpp"

/**
 * @brief 按 VOFA+ JustFloat 格式发送通道数据。
 * @note 改变：将最多 8 通道浮点数据加 4 字节帧尾，阻塞写入 uart（超时 1000 ms）。
 */
void Vofa_SendFloats(Uart& uart, const float* values, uint8_t count);

#endif  // __VOFA_PLOT_HPP
