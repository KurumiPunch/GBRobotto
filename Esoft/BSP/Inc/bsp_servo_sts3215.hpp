/**
 * @file    bsp_servo_sts3215.hpp
 * @author  KurumiPunch
 * @brief   STS3215 总线舵机（TTL 单线半双工）。
 * @provides 提供的接口：Servo 类的构造函数以及 Init()/SetAngle()/ReadAngle()/SetID() 公共接口（私有寄存器、收发和 PING 函数仅类内使用）。
 * @boundary 职责边界：只负责单个 STS3215 舵机的寄存器读写、角度换算和半双工收发包；不初始化串口/GPIO，也不做多舵机总线仲裁。
 * @deps    依赖关系：stm32f4xx_hal.h。
 * @usage   使用方法：在需要控制单路 STS3215 的位置用已配置为单线半双工的 UART_HandleTypeDef* 与舵机 ID 构造 Servo；
 *          先 Init() 使能扭矩，之后调用 SetAngle()/ReadAngle()；调试时可调用 SetID() 修改总线上舵机 ID。
 */

#ifndef ESOFT_BSP_SERVO_STS3215_HPP
#define ESOFT_BSP_SERVO_STS3215_HPP

#include "stm32f4xx_hal.h"

/** @brief 单个 STS3215 舵机。 */
class Servo
{
public:
    /**
     * @brief 构造舵机对象。
     * @param huart 舵机总线使用的 UART 句柄（需已配置为单线半双工）。
     * @param ID 当前舵机的总线 ID（板级由 BOARD_SERVO_ID 指定）。
     * @note 改变：保存串口句柄与舵机 ID，不发送数据。
     */
    Servo(UART_HandleTypeDef* huart, uint8_t ID);

    /**
     * @brief 使能舵机扭矩。
     * @note 改变：向扭矩使能寄存器写 1，并切换为接收状态等待下一次发送。
     */
    bool Init(void);

    /**
     * @brief 写入目标角度，单位度，范围 0–360。
     * @param angle_deg 目标角度，单位度；越界时按 0/360 限幅。
     * @note 改变：组帧并发送目标位置寄存器；角度越界时按 0/360 限幅。
     */
    bool SetAngle(float angle_deg);

    /**
     * @brief 读回当前角度，单位度。
     * @param angle_deg 读回角度的输出变量，成功时写入当前角度。
     * @note 改变：发送读位置帧并解析应答；成功时写入 angle_deg。
     */
    bool ReadAngle(float& angle_deg);

    /**
     * @brief 扫描总线上的舵机，并把第一个应答舵机的 ID 改为 new_id。
     * @param new_id 新舵机 ID，调用方保证在 0–253 范围内。
     * @note 改变：用临时 Servo 对象从 0 扫到 253，写 EEPROM 解锁、ID 和上锁寄存器，
     *       并把当前 ID_ 更新为 new_id；找不到或写入失败时保持原 ID_ 不变并返回 false。
     */
    bool SetID(uint8_t new_id);

private:
    /**
     * @brief 写一个舵机寄存器。
     * @param addr 寄存器起始地址。
     * @param data 待写入数据的首地址。
     * @param length 要写入的字节数。
     * @note 改变：通过串口发送写指令帧并清掉可能存在的应答。
     */
    bool WriteRegister(uint8_t addr, const uint8_t* data, uint8_t length);

    /**
     * @brief 读一个舵机寄存器。
     * @param addr 寄存器起始地址。
     * @param data 读取结果的输出缓冲区。
     * @param length 要读取的字节数。
     * @note 改变：通过串口发送读指令帧并把应答数据写入 data。
     */
    bool ReadRegister(uint8_t addr, uint8_t* data, uint8_t length);

    /**
     * @brief 发送一帧数据并切回接收。
     * @param packet 待发送数据包的首地址。
     * @param length 要发送的字节数。
     * @note 改变：切换对应串口收发方向；发送失败时也切回接收。
     */
    bool SendPacket(const uint8_t* packet, uint16_t length);

    /**
     * @brief 接收一帧应答数据。
     * @param data 接收数据的输出缓冲区。
     * @param length 期望的数据字节数（不含帧头、ID、长度、错误码和校验）。
     * @note 改变：读取应答字节并写入 data；超时或校验失败返回 false。
     */
    bool ReceivePacket(uint8_t* data, uint8_t length);

    /**
     * @brief 清空接收寄存器里的残留字节。
     * @note 改变：读取并丢弃串口接收寄存器中的现有字节。
     */
    void FlushRx(void);

    /**
     * @brief 向当前 ID_ 发送 PING 帧并等待应答。
     * @note 改变：清空接收残留字节并收发一帧；收到合法应答返回 true，失败返回 false。
     */
    bool Ping(void);

    uint8_t ID_;                /**< 当前舵机 ID，扫描或改 ID 时会更新。 */
    UART_HandleTypeDef* huart_; /**< 舵机总线 UART 句柄。 */
};

#endif  // ESOFT_BSP_SERVO_STS3215_HPP
