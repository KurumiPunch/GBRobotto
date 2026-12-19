# esp32c3XBOX
---
    前言: 基于 https://github.com/ricardoquesada/bluepad32.git 开源项目改的。
    用一块 ESP32-C3 做遥控器接收机，通过蓝牙连接 XBOX 手柄，把手柄的摇杆和按键数据转成 iBus 帧，再通过串口发给 F407。
## 传送门
[主控](../Esoft/README.md)

### 工程说明
- Toolchain: ESP-IDF v6.1.1 + CMake + Ninja + GNU
- RTOS: FreeRTOS
    - 蓝牙和 iBus 发送分开跑，用 esp_timer 给 iBus 发送任务定时
    - 主程序跑 Bluepad32 的蓝牙事件循环，收到手柄数据后更新 input.c 里的状态快照，iBus 任务定时读取快照并发送
- Language: C
- Device:
    - 主控: ESP32-C3 SuperMini
    - 遥控: XBOX 无线手柄（Series X|S，型号 1914）
    - 通信: ESP32-C3 通过 BLE 连接手柄，UART1 以 115200 波特率发送 iBus 数据给 F407 的 USART3

### 使用说明
- 接线:
    - iBus TX: GPIO4 -> F407 的 USART3_RX（PB11）
    - GND: ESP32-C3 和 F407 共地
- 通道表:
    - 通道值统一在 1000~2000 之间，中位 1500
    - CH0: 右摇杆 X
    - CH1: 左摇杆 Y（往前推为正）
    - CH2: 左摇杆 X
    - CH3: 右摇杆 Y
    - CH4: 十字键上下
    - CH5: LB/RB
    - CH6: 使能，按住 START 为 2000，松开为 1000
    - CH7: RT - LT
    - CH8~CH13: 暂时没用，固定发 1500
- 灯语:
    - 快闪: 手柄未连接或已断开
    - 慢闪: 手柄已连接，未使能
    - 常亮: 按住 START，已使能
- 与 F407 对接:
    - F407 这边用 USART3 RX（PB11）接收，串口配置 115200 8N1，用 `Algorithm/ibus_decoder` 解包
    - 一帧 32 字节，[0]=0x20，[1]=0x40，[2..29] 是 14 路通道数据，每路占 2 字节，低字节在前，[30..31] 是校验和
    - 校验和按当前 F407 端的解包方式计算，从 0xFFFF 开始依次减去 [2..29] 的每个字节，结果低字节在前
    - 调试时把 F407 的 `Task1_Ibus` 里的 `g_task_select` 设为 1，就能看到 14 路通道值
    - F407 题3 用 CH0 控制舵机角度，题4 用 CH1 控制 M1 转速，题5 用 CH0/CH1/CH6 控制舵机、电机和使能
    - 两边都做了超时保护，ESP32-C3 超过 100ms 没收到手柄数据就把油门置为 1000，F407 超过 200ms 没收到 iBus 帧就停电机

### 项目结构
- main/main.c: 程序入口，依次初始化 input、ibus、BTstack 和 Bluepad32，最后进入蓝牙事件循环
- main/my_platform.c: Bluepad32 的平台回调，负责把手柄数据转成 input_t，整个工程只有这个文件需要 include <uni.h>
- main/input.c/.h: 存放手柄当前的状态快照，蓝牙回调写，iBus 任务读，用自旋锁保护
- main/ibus.c/.h: 负责 iBus 组帧、校验和计算、143Hz 定时发送和状态灯控制
- sdkconfig.defaults: 工程的默认配置，主要是蓝牙 VHCI、Flash 大小等
- bluepad32/: Bluepad32 第三方依赖

### 开发手册
- 职责/功能:
    - my_platform.c: 负责接收蓝牙回调，把手柄数据转成 input_t，后面要换手柄库或者改按键映射，主要改这里
    - input.c/.h: 只负责保存和读取手柄状态，以及读写时的加锁
    - ibus.c/.h: 读取手柄状态，映射到对应通道，组好 iBus 帧后从串口发出去，不涉及蓝牙相关的东西
    - main.c: 只管各个模块的初始化和启动顺序
- 约束:
    - 蓝牙相关的头文件只放在 my_platform.c 里，ibus.c 不直接依赖 Bluepad32
    - input_t 里存的是手柄的控制量，不是转换后的 iBus 通道值。摇杆保留原始范围 -512~511，两个扳机合成 grip，按键用 bool 表示
    - iBus 一帧 32 字节，发送频率 143Hz，差不多 7ms 一帧。F407 那边超过 200ms 收不到帧就会停电机
    - 7ms 定时用的是 esp_timer + 任务通知，没用 vTaskDelayUntil。因为 FreeRTOS 默认 tick 频率是 100Hz，一个 tick 就有 10ms，pdMS_TO_TICKS(7) 算出来是 0，直接传进去会触发 assert
    - 蓝牙回调和 iBus 任务都会访问 input_t，读写快照时都要加自旋锁
    - 上电时不要清除蓝牙配对密钥。之前每次启动都调了一次 uni_bt_del_keys_unsafe()，导致第一次能连上，第二次就连不上了。现在手柄和 ESP32-C3 两边的配对密钥都保留
    - on_oob_event 回调一定要填，哪怕里面什么都不做。Bluepad32 的 uni_bt.c 会直接调用这个回调，不填的话开机就会崩，报 MEPC=0
    - 这个工程最开始是拿 ESP-IDF 的 UHCI HCI-UART 示例改的，原来用的是 `CONFIG_BT_CTRL_HCI_MODE_UART_H4`，和 Bluepad32 有冲突，这里要改成 VHCI
- 配置:
    - iBus TX 引脚 GPIO4、波特率 115200、状态灯 GPIO2 -> main/ibus.c 顶部宏定义
    - 通道分配、100ms 断链超时、143Hz 发送频率 -> main/ibus.c 顶部宏定义
    - 蓝牙及工程相关配置 -> sdkconfig.defaults
        - CONFIG_BT_ENABLED=y
        - CONFIG_BT_CONTROLLER_ONLY=y
        - CONFIG_BT_CTRL_HCI_MODE_VHCI=y
        - CONFIG_BLUEPAD32_PLATFORM_CUSTOM=y
        - CONFIG_BLUEPAD32_MAX_DEVICES=4
        - CONFIG_ESP_MAIN_TASK_STACK_SIZE=8192
        - CONFIG_ESPTOOLPY_FLASHSIZE_4MB=y
