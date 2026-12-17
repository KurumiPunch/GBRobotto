/**
 * @file    bsp_servo_sts3215.cpp
 * @brief   STS3215 总线舵机实现。
 */

#include "bsp_servo_sts3215.hpp"

namespace
{
constexpr uint8_t kInstructionRead = 0x02U;
constexpr uint8_t kInstructionWrite = 0x03U;
constexpr uint8_t kTorqueEnableAddr = 0x28U;
constexpr uint8_t kGoalPositionAddr = 0x2AU;
constexpr uint8_t kPresentPositionAddr = 0x38U;
constexpr float kAngleMaxDeg = 360.0f;
constexpr float kPositionMax = 4095.0f;
constexpr uint32_t kTxTimeoutMs = 5U;
constexpr uint32_t kRxTimeoutMs = 10U;
}  // namespace

/**
 * @brief 构造舵机对象。
 * @param huart 舵机总线使用的 UART 句柄（USART2 单线半双工）。
 * @param ID 舵机总线 ID，本机为 0。
 * @note 改变：保存串口句柄与舵机 ID，不发送数据。
 */
Servo::Servo(UART_HandleTypeDef* huart, uint8_t ID)
    : ID_(ID),
      huart_(huart)
{
}

/**
 * @brief 使能舵机扭矩。
 * @note 改变：向扭矩使能寄存器写 1，并切换为接收状态等待下一次发送。
 */
bool Servo::Init(void)
{
    const uint8_t enable = 1U;
    return WriteRegister(kTorqueEnableAddr, &enable, 1U);
}

/**
 * @brief 写入目标角度，单位度，范围 0–360。
 * @param angle_deg 目标角度，单位度；越界时按 0/360 限幅。
 * @note 改变：组帧并发送目标位置寄存器；角度越界时按 0/360 限幅。
 */
bool Servo::SetAngle(float angle_deg)
{
    if (angle_deg < 0.0f)
    {
        angle_deg = 0.0f;
    }
    else if (angle_deg > kAngleMaxDeg)
    {
        angle_deg = kAngleMaxDeg;
    }

    const uint16_t position =
        static_cast<uint16_t>((angle_deg * kPositionMax / kAngleMaxDeg) + 0.5f);
    const uint8_t data[2] = {static_cast<uint8_t>(position & 0xFFU),
                             static_cast<uint8_t>((position >> 8U) & 0xFFU)};
    return WriteRegister(kGoalPositionAddr, data, 2U);
}

/**
 * @brief 读回当前角度，单位度。
 * @param angle_deg 读回角度的输出变量，成功时写入当前角度。
 * @note 改变：发送读位置帧并解析应答；成功时写入 angle_deg。
 */
bool Servo::ReadAngle(float& angle_deg)
{
    uint8_t data[2] = {};
    if (!ReadRegister(kPresentPositionAddr, data, 2U))
    {
        return false;
    }

    const uint16_t position = static_cast<uint16_t>(data[0] | (data[1] << 8U));
    angle_deg = static_cast<float>(position) * kAngleMaxDeg / kPositionMax;
    return true;
}

/**
 * @brief 写一个舵机寄存器。
 * @param addr 寄存器起始地址。
 * @param data 待写入数据的首地址。
 * @param length 要写入的字节数。
 * @note 改变：通过串口发送写指令帧并清掉可能存在的应答。
 */
bool Servo::WriteRegister(uint8_t addr, const uint8_t* data, uint8_t length)
{
    uint8_t packet[16] = {};
    packet[0] = 0xFFU;
    packet[1] = 0xFFU;
    packet[2] = ID_;
    packet[3] = static_cast<uint8_t>(length + 3U);
    packet[4] = kInstructionWrite;
    packet[5] = addr;

    uint8_t sum = 0U;
    sum += packet[2];
    sum += packet[3];
    sum += packet[4];
    sum += packet[5];
    for (uint8_t i = 0U; i < length; ++i)
    {
        packet[6U + i] = data[i];
        sum += data[i];
    }
    packet[6U + length] = static_cast<uint8_t>(~sum);

    if (!SendPacket(packet, static_cast<uint16_t>(7U + length)))
    {
        return false;
    }

    FlushRx();
    return true;
}

/**
 * @brief 读一个舵机寄存器。
 * @param addr 寄存器起始地址。
 * @param data 读取结果的输出缓冲区。
 * @param length 要读取的字节数。
 * @note 改变：通过串口发送读指令帧并把应答数据写入 data。
 */
bool Servo::ReadRegister(uint8_t addr, uint8_t* data, uint8_t length)
{
    uint8_t packet[8] = {};
    packet[0] = 0xFFU;
    packet[1] = 0xFFU;
    packet[2] = ID_;
    packet[3] = 0x04U;
    packet[4] = kInstructionRead;
    packet[5] = addr;
    packet[6] = length;

    uint8_t sum = 0U;
    for (uint8_t i = 2U; i < 7U; ++i)
    {
        sum += packet[i];
    }
    packet[7] = static_cast<uint8_t>(~sum);

    if (!SendPacket(packet, static_cast<uint16_t>(sizeof(packet))))
    {
        return false;
    }

    return ReceivePacket(data, length);
}

/**
 * @brief 发送一帧数据并切回接收。
 * @param packet 待发送数据包的首地址。
 * @param length 要发送的字节数。
 * @note 改变：切换 USART2 收发方向；发送失败时也切回接收。
 */
bool Servo::SendPacket(const uint8_t* packet, uint16_t length)
{
    HAL_HalfDuplex_EnableTransmitter(huart_);
    const HAL_StatusTypeDef status =
        HAL_UART_Transmit(huart_, const_cast<uint8_t*>(packet), length, kTxTimeoutMs);
    HAL_HalfDuplex_EnableReceiver(huart_);
    return status == HAL_OK;
}

/**
 * @brief 接收一帧应答数据。
 * @param data 接收数据的输出缓冲区。
 * @param length 期望的数据字节数（不含帧头、ID、长度、错误码和校验）。
 * @note 改变：读取应答字节并写入 data；超时或校验失败返回 false。
 */
bool Servo::ReceivePacket(uint8_t* data, uint8_t length)
{
    const uint8_t total = static_cast<uint8_t>(6U + length);
    uint8_t raw[16] = {};
    uint8_t count = 0U;
    const uint32_t start = HAL_GetTick();

    while ((HAL_GetTick() - start) <= kRxTimeoutMs)
    {
        uint8_t byte = 0U;
        if (HAL_UART_Receive(huart_, &byte, 1U, 1U) != HAL_OK)
        {
            continue;
        }

        if (count < 2U)
        {
            if (byte == 0xFFU)
            {
                raw[count++] = byte;
            }
            else
            {
                count = 0U;
            }
            continue;
        }

        raw[count++] = byte;
        if (count < total)
        {
            continue;
        }

        if (raw[2] == ID_ && raw[3] == static_cast<uint8_t>(length + 2U))
        {
            uint8_t sum = 0U;
            for (uint8_t i = 2U; i < (total - 1U); ++i)
            {
                sum += raw[i];
            }
            if (static_cast<uint8_t>(~sum) == raw[total - 1U])
            {
                for (uint8_t i = 0U; i < length; ++i)
                {
                    data[i] = raw[5U + i];
                }
                return true;
            }
        }

        count = 0U;
    }

    return false;
}

/**
 * @brief 清空接收寄存器里的残留字节。
 * @note 改变：读取并丢弃串口接收寄存器中的现有字节。
 */
void Servo::FlushRx(void)
{
    uint8_t byte = 0U;
    while (HAL_UART_Receive(huart_, &byte, 1U, 1U) == HAL_OK)
    {
    }
}
