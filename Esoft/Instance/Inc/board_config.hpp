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
