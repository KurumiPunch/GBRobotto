/**
 * @file    app_main.cpp
 * @brief   业务入口：组合根与中期演示逻辑。
 */

#include "app_main.h"

#include "cmsis_os.h"

#include "board.hpp"
#include "ibus_decoder.hpp"
#include "tool_log.hpp"

namespace
{
class App
{
public:
    App()
        : board_(),
          logger_(board_.CmdUart()),
          ibus_()
    {
    }

    void Init()
    {
        board_.Init();
        logger_.Printf("\r\nRobotmini USART1 debug ready\r\n");
        logger_.Printf("iBUS on USART3 PB11 @115200\r\n");
    }

    void Loop()
    {
        HandleCommandUart();
        HandleIbusUart();

        const uint32_t now = osKernelGetTickCount();
        if (now - last_heartbeat_tick_ >= 1000U)
        {
            last_heartbeat_tick_ = now;
            logger_.Printf("heartbeat: tick=%lu\r\n", static_cast<unsigned long>(now));
        }
        if (ibus_.FrameCount() > 0U && (now - last_ibus_print_tick_ >= 200U))
        {
            last_ibus_print_tick_ = now;
            PrintIbusChannels();
        }

        osDelay(1);
    }

private:
    void HandleCommandUart()
    {
        Uart::Frame frame{};
        while (board_.CmdUart().Receive(frame))
        {
            uint16_t len = frame.length;
            while (len > 0U && (frame.data[len - 1U] == '\r' || frame.data[len - 1U] == '\n'))
            {
                --len;
            }

            char text[kUartFrameBytes + 1U] = {};
            for (uint16_t i = 0U; i < len; ++i)
            {
                text[i] = static_cast<char>(frame.data[i]);
            }
            logger_.Printf("RX[%u]: %s\r\n", static_cast<unsigned>(len), text);
        }
    }

    void HandleIbusUart()
    {
        Uart::Frame frame{};
        while (board_.IbusUart().Receive(frame))
        {
            if (ibus_.Feed(frame.data, frame.length))
            {
                last_ibus_rx_tick_ = osKernelGetTickCount();
            }
        }
    }

    void PrintIbusChannels()
    {
        logger_.Printf(
            "iBUS #%lu: %u %u %u %u %u %u %u %u %u %u %u %u %u %u\r\n",
            static_cast<unsigned long>(ibus_.FrameCount()), static_cast<unsigned>(ibus_.Channel(0)),
            static_cast<unsigned>(ibus_.Channel(1)), static_cast<unsigned>(ibus_.Channel(2)),
            static_cast<unsigned>(ibus_.Channel(3)), static_cast<unsigned>(ibus_.Channel(4)),
            static_cast<unsigned>(ibus_.Channel(5)), static_cast<unsigned>(ibus_.Channel(6)),
            static_cast<unsigned>(ibus_.Channel(7)), static_cast<unsigned>(ibus_.Channel(8)),
            static_cast<unsigned>(ibus_.Channel(9)), static_cast<unsigned>(ibus_.Channel(10)),
            static_cast<unsigned>(ibus_.Channel(11)), static_cast<unsigned>(ibus_.Channel(12)),
            static_cast<unsigned>(ibus_.Channel(13)));
    }

    Board board_;
    Logger logger_;
    IbusDecoder ibus_;
    uint32_t last_heartbeat_tick_ = 0U;
    uint32_t last_ibus_print_tick_ = 0U;
    uint32_t last_ibus_rx_tick_ = 0U;
};

App& GetApp()
{
    static App app;
    return app;
}
}  // namespace

void AppInit(void)
{
    GetApp().Init();
}

void AppLoop(void)
{
    GetApp().Loop();
}
