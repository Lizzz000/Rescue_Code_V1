#ifndef RESCUE_OMNI_CHASSIS_HAL_HOOKS_H
#define RESCUE_OMNI_CHASSIS_HAL_HOOKS_H

#include <stddef.h>
#include <stdint.h>
#include "chassis_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Initialize UART DMA RX/TX, 3-wheel encoders, IMU, and gripper actuator. */
void ChassisHal_Init(void);

/** Feed bytes received from UART RX DMA + IDLE interrupt into the v2 parser. */
void ChassisHal_OnUartRxBytes(const uint8_t *data, size_t len, uint32_t now_ms);

/** 1 kHz control tick: run 3-wheel omni velocity PID and check 250 ms command watchdog. */
void ChassisHal_Tick1kHz(uint32_t now_ms);

/** 100 Hz telemetry tick: pack 28-byte 0x10 frame and transmit via UART DMA. */
void ChassisHal_Tick100Hz(uint32_t now_ms);

/** Apply 3-wheel omnidirectional chassis velocity command (mode: 0=DISABLE, 1=ENABLE, 2=ESTOP). */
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
 * Non-blocking UART DMA transmit primitive implemented by STM32 BSP.
 * CONTRACT: Must synchronously copy `bytes[0..len)` into a BSP-owned TX ring/DMA buffer
 * before returning. Callers may pass stack-allocated or reused buffers (`g_core.tx_frame`).
 * All `ChassisCore_*` calls must be serialized (single task or critical section).
 */
size_t ChassisHal_UartDmaSend(const uint8_t *bytes, size_t len);

#ifdef __cplusplus
}
#endif

#endif
