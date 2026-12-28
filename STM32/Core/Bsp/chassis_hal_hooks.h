#ifndef RESCUE_OMNI_CHASSIS_HAL_HOOKS_H
#define RESCUE_OMNI_CHASSIS_HAL_HOOKS_H

#include <stddef.h>
#include <stdint.h>
#include "chassis_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化 UART DMA 收发、三轮编码器、IMU 与夹爪执行器。 */
void ChassisHal_Init(void);

/** 将 UART RX DMA + IDLE 中断收到的字节送入 v2 帧解析器。 */
void ChassisHal_OnUartRxBytes(const uint8_t *data, size_t len, uint32_t now_ms);

/** 1 kHz 控制周期：执行三轮全向速度 PID 与 250 ms 指令看门狗检查。 */
void ChassisHal_Tick1kHz(uint32_t now_ms);

/** 100 Hz 遥测周期：打包 28 字节 0x10 帧并通过 UART DMA 发送。 */
void ChassisHal_Tick100Hz(uint32_t now_ms);

/** 下发三轮全向底盘速度指令（mode: 0=失能, 1=使能, 2=急停抱闸）。 */
void ChassisActuator_ApplyOmniVelocity(
    uint8_t mode, int16_t vx_mmps, int16_t vy_mmps, int16_t wz_mradps);

/**
 * 执行 0x02 并立刻回复一帧 0x11。
 * 受理且开始运动返回 MOVING(1)，非法指令返回 REJECTED(5)。
 * 这只是受理回执，终态要等 ChassisHal_ReportGripperResult。
 */
uint8_t ChassisActuator_ExecuteGripper(const ChassisGripperCmd *cmd);

/**
 * 夹爪进入 REACHED(2) / STALLED(3) / TIMEOUT(4) 时调用。
 * 实现必须同步更新随后 0x10 的 gripper_state，并再发送一帧终态 0x11。
 */
void ChassisHal_ReportGripperResult(
    uint32_t req_id, uint8_t terminal_status, int16_t gripper_pos_01deg);

/**
 * STM32 BSP 实现的非阻塞 UART DMA 发送接口。
 * 约定：返回前必须将 bytes[0..len) 同步拷贝到 BSP 自有的发送环形/DMA 缓冲区；
 * 所有 ChassisCore_* 调用必须串行化（单任务或临界区保护）。
 */
size_t ChassisHal_UartDmaSend(const uint8_t *bytes, size_t len);

#ifdef __cplusplus
}
#endif

#endif
