/**
 * @file    board.hpp
 * @brief   板级装配：把 CubeMX 句柄、引脚和外设对象绑在一起。
 *
 * 这是唯一知道“哪一路串口、哪个定时器接什么”的地方；
 * 上层只通过它拿 Uart/MotorDc，不接触 HAL 句柄。
 */

#ifndef __BOARD_HPP
#define __BOARD_HPP

#include "board_config.hpp"
#include "bsp_motor_dc.hpp"
#include "bsp_uart_rtos.hpp"

class Board
{
public:
    Board();

    /**
     * @brief 打开所有外设。必须在 CubeMX 的 MX_xxx_Init() 之后调用。
     */
    void Init();

    Uart& CmdUart() { return cmd_uart_; }

    Uart& IbusUart() { return ibus_uart_; }

    /**
     * @brief 串口中断回调的板级分发，由 HAL_UARTEx_RxEventCallback 调用。
     * @warning 中断上下文。
     */
    void OnUartRxEvent(UART_HandleTypeDef* huart, uint16_t size);

private:
    osMessageQueueId_t cmd_queue_;
    osMessageQueueId_t ibus_queue_;
    Uart cmd_uart_;
    Uart ibus_uart_;
    MotorDc motors_[kMotorCount];
    Uart* uarts_[kUartCount];
};

#endif  // __BOARD_HPP
