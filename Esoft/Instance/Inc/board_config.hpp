/**
 * @file    board_config.hpp
 * @author  KurumiPunch
 * @brief   板级数量与编码器标定常量。
 * @provides 提供的接口：kMotorCount、kUartCount、kEncoderCountsPerRev、kEncoderLpfAlpha。
 * @boundary 职责边界：只定义板级数量和标定常量；不声明硬件对象。
 * @deps    依赖关系：<cstdint>。
 * @usage   使用方法：由板级头文件包含，供板级构造和上层遍历使用；修改电机数量或默认编码器标定时改这里，具体引脚/定时器映射仍由板级 .cpp 的宏维护。
 */

#ifndef __BOARD_CONFIG_HPP
#define __BOARD_CONFIG_HPP

#include <cstdint>

/** 底盘电机数量。 */
constexpr uint8_t kMotorCount = 4U;
/** 串口数量。 */
constexpr uint8_t kUartCount = 2U;
/** 编码器每圈计数（线数 × 4 × 减速比）。 */
constexpr float kEncoderCountsPerRev = 3960.0f;
/** 编码器转速低通系数。 */
constexpr float kEncoderLpfAlpha = 0.3f;

#endif
