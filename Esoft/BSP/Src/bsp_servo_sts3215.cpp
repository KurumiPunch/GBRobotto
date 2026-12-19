/**
 * @file    bsp_servo_sts3215.cpp
 * @author  KurumiPunch
 * @brief   STS3215 总线舵机实现。
 * @provides 提供的接口：Servo 类的构造函数、Init()/SetAngle()/ReadAngle()/SetID() 及私有寄存器/收发/PING 函数实现。
 * @boundary 职责边界：只负责 STS3215 协议组帧、校验、发送、接收和角度到位置的换算；不配置串口外设，不管理多个舵机 ID。
 * @deps    依赖关系：bsp_servo_sts3215.hpp。
 * @usage   使用方法：由 Servo 的使用者通过头文件接口调用；构造后先 Init()，之后按需调用 SetAngle()/ReadAngle()，调试时可调用 SetID() 修改 ID。
 *          使用前需确认对应串口为单线半双工、波特率与舵机一致并与舵机总线共地。
 */

#include "bsp_servo_sts3215.hpp"

namespace
{
constexpr uint8_t kInstructionRead = 0x02U;
constexpr uint8_t kInstructionWrite = 0x03U;
constexpr uint8_t kTorqueEnableAddr = 0x28U;
constexpr uint8_t kGoalPositionAddr = 0x2AU;
constexpr uint8_t kPresentPositionAddr = 0x38U;
constexpr uint8_t kInstructionPing = 0x01U;
constexpr uint8_t kIdAddr = 0x05U;
constexpr uint8_t kLockAddr = 0x37U;
constexpr float kAngleMaxDeg = 360.0f;
constexpr float kPositionMax = 4095.0f;
constexpr uint32_t kTxTimeoutMs = 5U;
constexpr uint32_t kRxTimeoutMs = 10U;
}  // namespace

/**
 * @brief 构造舵机对象。
 * @param huart 舵机总线使用的 UART 句柄（需已配置为单线半双工）。
 * @param ID 当前舵机的总线 ID（板级由 BOARD_SERVO_ID 指定）。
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
    /* 实现：向扭矩使能寄存器写入 1。改变：舵机扭矩状态与对应串口总线收发状态。 */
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
    /* 实现：把目标角度限制到 0–360° 合法范围。改变：局部 angle_deg。 */
    if (angle_deg < 0.0f)
    {
        angle_deg = 0.0f;
    }
    else if (angle_deg > kAngleMaxDeg)
    {
        angle_deg = kAngleMaxDeg;
    }

    /* 实现：把角度按比例换算为 0–4095 的舵机位置，并拆成小端两字节。改变：局部 position 与 data。 */
    const uint16_t position = static_cast<uint16_t>((angle_deg * kPositionMax / kAngleMaxDeg) + 0.5f);
    const uint8_t data[2] = {static_cast<uint8_t>(position & 0xFFU), static_cast<uint8_t>((position >> 8U) & 0xFFU)};
    /* 实现：把位置数据写入目标位置寄存器。改变：舵机目标位置寄存器与总线状态。 */
    return WriteRegister(kGoalPositionAddr, data, 2U);
}

/**
 * @brief 读回当前角度，单位度。
 * @param angle_deg 读回角度的输出变量，成功时写入当前角度。
 * @note 改变：发送读位置帧并解析应答；成功时写入 angle_deg。
 */
bool Servo::ReadAngle(float& angle_deg)
{
    /* 实现：读取当前位置寄存器的两个字节。改变：局部 data；失败时直接返回 false。 */
    uint8_t data[2] = {};
    if (!ReadRegister(kPresentPositionAddr, data, 2U))
    {
        return false;
    }

    /* 实现：把小端两字节合并为位置值并换算成角度。改变：输出参数 angle_deg。 */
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
    /* 实现：组装写指令帧的帧头、ID、长度、指令和寄存器地址。改变：局部 packet。 */
    uint8_t packet[16] = {};
    packet[0] = 0xFFU;
    packet[1] = 0xFFU;
    packet[2] = ID_;
    packet[3] = static_cast<uint8_t>(length + 3U);
    packet[4] = kInstructionWrite;
    packet[5] = addr;

    /* 实现：追加写入数据并累加校验和。改变：packet 的数据区和末尾校验字节。 */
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

    /* 实现：发送整帧并清掉总线上残留的应答字节。改变：串口发送状态、舵机寄存器与接收缓冲。 */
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
    /* 实现：组装读指令帧的固定字段。改变：局部 packet。 */
    uint8_t packet[8] = {};
    packet[0] = 0xFFU;
    packet[1] = 0xFFU;
    packet[2] = ID_;
    packet[3] = 0x04U;
    packet[4] = kInstructionRead;
    packet[5] = addr;
    packet[6] = length;

    /* 实现：计算读指令帧校验和并写入帧尾。改变：packet[7]。 */
    uint8_t sum = 0U;
    for (uint8_t i = 2U; i < 7U; ++i)
    {
        sum += packet[i];
    }
    packet[7] = static_cast<uint8_t>(~sum);

    /* 实现：发送读请求并接收应答数据。改变：总线状态、data 输出缓冲；失败返回 false。 */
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
 * @note 改变：切换对应串口收发方向；发送失败时也切回接收。
 */
bool Servo::SendPacket(const uint8_t* packet, uint16_t length)
{
    /* 实现：切到发送方向，阻塞发送一帧，再切回接收方向。改变：对应串口的 TE/RE 方向位与发送状态。 */
    HAL_HalfDuplex_EnableTransmitter(huart_);
    const HAL_StatusTypeDef status = HAL_UART_Transmit(huart_, const_cast<uint8_t*>(packet), length, kTxTimeoutMs);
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
    /* 实现：准备接收缓冲、字节计数和超时起点。改变：局部 raw、count、start。 */
    const uint8_t total = static_cast<uint8_t>(6U + length);
    uint8_t raw[16] = {};
    uint8_t count = 0U;
    const uint32_t start = HAL_GetTick();

    /* 实现：在超时时间内逐字节读取应答。改变：局部 raw、count；超时退出循环。 */
    while ((HAL_GetTick() - start) <= kRxTimeoutMs)
    {
        uint8_t byte = 0U;
        if (HAL_UART_Receive(huart_, &byte, 1U, 1U) != HAL_OK)
        {
            continue;
        }

        /* 实现：前两个字节必须组成 0xFF 0xFF 帧头；不匹配时重置帧头计数。改变：raw 与 count。 */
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

        /* 实现：帧头之后持续收满整帧。改变：raw 与 count；未收满时不解析。 */
        raw[count++] = byte;
        if (count < total)
        {
            continue;
        }

        /* 实现：校验 ID、长度和校验和，通过后提取数据区。改变：输出参数 data；校验失败则重置 count。 */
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

    /* 实现：超时仍未收到完整有效帧。改变：无，返回 false。 */
    return false;
}

/**
 * @brief 清空接收寄存器里的残留字节。
 * @note 改变：读取并丢弃串口接收寄存器中的现有字节。
 */
void Servo::FlushRx(void)
{
    /* 实现：按 1 ms 超时逐字节读取接收寄存器并丢弃。改变：清空对应串口接收数据寄存器中的残留字节。 */
    uint8_t byte = 0U;
    while (HAL_UART_Receive(huart_, &byte, 1U, 1U) == HAL_OK)
    {
    }
}

/**
 * @brief 向当前 ID_ 发送 PING 帧并等待应答。
 * @note 改变：清空接收残留字节并收发一帧；收到合法应答返回 true，失败返回 false。
 */
bool Servo::Ping(void)
{
    /* 实现：计算 PING 帧校验和并填充帧头和指令。改变：局部 sum 与 packet。 */
    uint8_t sum = static_cast<uint8_t>(ID_ + 0x02U + kInstructionPing);
    uint8_t packet[6] = {0xFFU, 0xFFU, ID_, 0x02U, kInstructionPing, static_cast<uint8_t>(~sum)};

    /* 实现：清空接收残留、发送 PING 请求并等待应答。改变：串口收发状态与接收缓冲。 */
    FlushRx();
    if (!SendPacket(packet, 6U))
    {
        return false;
    }

    uint8_t dummy = 0U;
    return ReceivePacket(&dummy, 0U);
}

/**
 * @brief 扫描总线上的舵机，并把第一个应答舵机的 ID 改为 new_ID。
 * @param new_ID 新舵机 ID，范围 0–253。
 * @note 改变：用临时 Servo 对象从 0 扫到 253，写 EEPROM 解锁、ID 和上锁寄存器并更新 ID_；
 *       未找到或写入失败时保持原 ID_ 不变并返回 false。
 */
bool Servo::SetID(uint8_t new_ID)
{
    /* 实现：拒绝保留的广播/无效 ID。改变：无，直接返回 false。 */
    if (new_ID >= 254U)
    {
        return false;
    }

    /* 实现：用独立临时对象从 0 扫到 253，找到第一个在线舵机。改变：只修改局部 probe 的 ID_。 */
    for (uint16_t candidate = 0U; candidate <= 253U; ++candidate)
    {
        Servo probe(huart_, static_cast<uint8_t>(candidate));
        if (!probe.Ping())
        {
            continue;
        }

        /* 实现：解锁 EEPROM 并写入新 ID。改变：舵机锁寄存器与 ID 寄存器；失败时保持原 ID_。 */
        const uint8_t unlock = 0U;
        const uint8_t lock = 1U;
        if (!probe.WriteRegister(kLockAddr, &unlock, 1U))
        {
            return false;
        }
        if (!probe.WriteRegister(kIdAddr, &new_ID, 1U))
        {
            (void)probe.WriteRegister(kLockAddr, &lock, 1U);
            return false;
        }

        /* 实现：改用新 ID 并重新上锁。改变：当前对象的 ID_、舵机锁寄存器。 */
        ID_ = new_ID;
        (void)WriteRegister(kLockAddr, &lock, 1U);
        return true;
    }

    /* 实现：扫描完没有舵机应答。改变：无，保持原 ID_ 不变。 */
    return false;
}
