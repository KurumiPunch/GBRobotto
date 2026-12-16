#include "board.hpp"

#include "gpio.h"
#include "tim.h"
#include "usart.h"

namespace
{
constexpr uint32_t kCmdQueueDepth = 8U;
constexpr uint32_t kIbusQueueDepth = 8U;

osMessageQueueId_t MakeQueue(uint32_t depth)
{
    return osMessageQueueNew(depth, sizeof(Uart::Frame), nullptr);
}

Board* s_board = nullptr;
}  // namespace

Board::Board()
    : cmd_queue_(MakeQueue(kCmdQueueDepth)),
      ibus_queue_(MakeQueue(kIbusQueueDepth)),
      cmd_uart_(&huart1, cmd_queue_),
      ibus_uart_(&huart3, ibus_queue_),
      motors_{
          {&htim9, TIM_CHANNEL_1, GPIOD, GPIO_PIN_0, GPIO_PIN_1},
          {&htim9, TIM_CHANNEL_2, GPIOD, GPIO_PIN_2, GPIO_PIN_3},
          {&htim10, TIM_CHANNEL_1, GPIOD, GPIO_PIN_4, GPIO_PIN_5},
          {&htim11, TIM_CHANNEL_1, GPIOD, GPIO_PIN_6, GPIO_PIN_7},
      },
      uarts_{&cmd_uart_, &ibus_uart_}
{
    s_board = this;
}

void Board::Init()
{
    cmd_uart_.Init();
    ibus_uart_.Init();
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_SET);
    for (MotorDc& motor : motors_)
    {
        motor.Init();
    }
}

void Board::OnUartRxEvent(UART_HandleTypeDef* huart, uint16_t size)
{
    for (Uart* port : uarts_)
    {
        if (port->Handle() == huart)
        {
            port->OnRxEvent(size);
            return;
        }
    }
}

extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size)
{
    if (s_board != nullptr)
    {
        s_board->OnUartRxEvent(huart, Size);
    }
}
