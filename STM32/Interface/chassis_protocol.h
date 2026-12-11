#ifndef RESCUE_CHASSIS_PROTOCOL_H
#define RESCUE_CHASSIS_PROTOCOL_H

#include <stdint.h>
#include "serial_frame.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Downlink message IDs (Jetson -> STM32) */
#define CHASSIS_MSG_VELOCITY_CMD  0x01U
#define CHASSIS_MSG_GRIPPER_CMD   0x02U

/* Uplink message IDs (STM32 -> Jetson) */
#define CHASSIS_MSG_TELEMETRY     0x10U
#define CHASSIS_MSG_GRIPPER_ACK   0x11U

/* Fixed payload lengths in bytes */
#define CHASSIS_VELOCITY_CMD_LEN  9U
#define CHASSIS_GRIPPER_CMD_LEN   9U
#define CHASSIS_TELEMETRY_LEN     28U
#define CHASSIS_GRIPPER_ACK_LEN   7U

/* Chassis mode in 0x01 */
#define CHASSIS_MODE_DISABLE      0U
#define CHASSIS_MODE_ENABLE       1U
#define CHASSIS_MODE_ESTOP_BRAKE  2U

/* Gripper action in 0x02 */
#define CHASSIS_GRIPPER_STOP      0U
#define CHASSIS_GRIPPER_OPEN      1U
#define CHASSIS_GRIPPER_CLOSE     2U
#define CHASSIS_GRIPPER_RESET     3U

/* Gripper status in 0x10 and 0x11 */
#define CHASSIS_GRIPPER_IDLE      0U
#define CHASSIS_GRIPPER_MOVING    1U
#define CHASSIS_GRIPPER_REACHED   2U
#define CHASSIS_GRIPPER_STALLED   3U
#define CHASSIS_GRIPPER_TIMEOUT   4U
#define CHASSIS_GRIPPER_REJECTED  5U

/* 0x10 telemetry flags bitmask */
#define CHASSIS_FLAG_ENABLED          (1U << 0U)
#define CHASSIS_FLAG_WATCHDOG_LATCHED (1U << 1U)
#define CHASSIS_FLAG_IMU_READY        (1U << 2U)
#define CHASSIS_FLAG_MOTOR_FAULT      (1U << 3U)

/* 0x01 payload: seq:u16 + mode:u8 + vx_mmps:i16 + vy_mmps:i16 + wz_mradps:i16 (9 B)
 * Note: 3-wheel omnidirectional chassis uses full (vx_mmps, vy_mmps, wz_mradps).
 */
typedef struct
{
    uint16_t seq;
    uint8_t mode;
    int16_t vx_mmps;
    int16_t vy_mmps;
    int16_t wz_mradps;
} ChassisVelocityCmd;

/* 0x02 payload: req_id:u32 + action:u8 + target_01deg:i16 + timeout_ms:u16 (9 B) */
typedef struct
{
    uint32_t req_id;
    uint8_t action;
    int16_t target_01deg;
    uint16_t timeout_ms;
} ChassisGripperCmd;

/* 0x10 payload: 28 B little-endian */
typedef struct
{
    uint32_t stamp_ms;
    int32_t odom_x_mm;
    int32_t odom_y_mm;
    int16_t yaw_mrad;
    int16_t vx_mmps;
    int16_t vy_mmps;
    int16_t wz_mradps;
    int16_t gyro_z_mradps;
    uint16_t battery_mv;
    int16_t gripper_pos_01deg;
    uint8_t flags;
    uint8_t gripper_state;
} ChassisTelemetryFrame;

/* 0x11 payload: req_id:u32 + status:u8 + gripper_pos_01deg:i16 (7 B) */
typedef struct
{
    uint32_t req_id;
    uint8_t status;
    int16_t gripper_pos_01deg;
} ChassisGripperAckFrame;

#ifdef __cplusplus
}
#endif

#endif
