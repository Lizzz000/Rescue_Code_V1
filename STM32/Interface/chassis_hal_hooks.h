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

/** Execute gripper action from 0x02 command and return immediate ack status (0x11). */
uint8_t ChassisActuator_ExecuteGripper(const ChassisGripperCmd *cmd);

/** Non-blocking UART DMA transmit primitive implemented by STM32 BSP. */
size_t ChassisHal_UartDmaSend(const uint8_t *bytes, size_t len);

#ifdef __cplusplus
}
#endif

#endif
