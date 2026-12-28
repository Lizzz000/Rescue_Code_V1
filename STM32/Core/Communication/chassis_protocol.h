#ifndef RESCUE_CHASSIS_PROTOCOL_H
#define RESCUE_CHASSIS_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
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

#define CHASSIS_MSG_WHEELS        0x12U
#define CHASSIS_WHEELS_LEN        30U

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
 * 三轮全向使用完整的 vx_mmps、vy_mmps、wz_mradps。
 * 内存结构体含对齐填充，禁止直接 memcpy 到串口字节流，必须使用下方
 * ChassisProtocol_Encode* / Decode* 函数。
 */
typedef struct
{
    uint16_t seq;
    uint8_t mode;
    int16_t vx_mmps;
    int16_t vy_mmps;
    int16_t wz_mradps;
} ChassisVelocityCmd;

/* 0x02 payload: req_id:u32 + action:u8 + target_01deg:i16 + timeout_ms:u16 (9 B)
 * 内存结构体含对齐填充，禁止直接 memcpy 到串口字节流，必须使用下方
 * ChassisProtocol_Encode* / Decode* 函数。
 */
typedef struct
{
    uint32_t req_id;
    uint8_t action;
    int16_t target_01deg;
    uint16_t timeout_ms;
} ChassisGripperCmd;

/* 0x10 payload: 28 B little-endian。
 * 内存结构体含对齐填充，禁止直接 memcpy 到串口字节流，必须使用下方
 * ChassisProtocol_Encode* / Decode* 函数。
 */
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

/* 0x11 payload: req_id:u32 + status:u8 + gripper_pos_01deg:i16 (7 B)
 * 内存结构体含对齐填充，禁止直接 memcpy 到串口字节流，必须使用下方
 * ChassisProtocol_Encode* / Decode* 函数。
 */
typedef struct
{
    uint32_t req_id;
    uint8_t status;
    int16_t gripper_pos_01deg;
} ChassisGripperAckFrame;

static inline void ChassisProtocol_PutU16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static inline void ChassisProtocol_PutI16(uint8_t *dst, int16_t value)
{
    ChassisProtocol_PutU16(dst, (uint16_t)value);
}

static inline void ChassisProtocol_PutU32(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8U) & 0xFFU);
    dst[2] = (uint8_t)((value >> 16U) & 0xFFU);
    dst[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

static inline void ChassisProtocol_PutI32(uint8_t *dst, int32_t value)
{
    ChassisProtocol_PutU32(dst, (uint32_t)value);
}

static inline uint16_t ChassisProtocol_GetU16(const uint8_t *src)
{
    return (uint16_t)(src[0] | ((uint16_t)src[1] << 8U));
}

static inline int16_t ChassisProtocol_GetI16(const uint8_t *src)
{
    return (int16_t)ChassisProtocol_GetU16(src);
}

static inline uint32_t ChassisProtocol_GetU32(const uint8_t *src)
{
    return (uint32_t)src[0] |
           ((uint32_t)src[1] << 8U) |
           ((uint32_t)src[2] << 16U) |
           ((uint32_t)src[3] << 24U);
}

static inline int32_t ChassisProtocol_GetI32(const uint8_t *src)
{
    return (int32_t)ChassisProtocol_GetU32(src);
}

/* 与紧随其后的 0x10 共用时间戳。轮序为后、右前、左前。 */
static inline size_t ChassisProtocol_EncodeWheels(
    uint32_t stamp_ms, uint16_t seq, const int32_t angle_mrad[3],
    const int32_t rate_mradps[3], uint8_t *out)
{
    uint8_t payload[CHASSIS_WHEELS_LEN];
    ChassisProtocol_PutU32(payload, stamp_ms);
    ChassisProtocol_PutU16(payload + 4, seq);
    for (unsigned i = 0; i < 3; ++i)
    {
        ChassisProtocol_PutI32(payload + 6 + i * 4, angle_mrad[i]);
        ChassisProtocol_PutI32(payload + 18 + i * 4, rate_mradps[i]);
    }
    return SerialFrame_Encode(CHASSIS_MSG_WHEELS, payload, sizeof(payload), out);
}

static inline bool ChassisProtocol_DecodeVelocityCmd(
    const SerialFrame *frame, ChassisVelocityCmd *out)
{
    if ((frame == NULL) || (out == NULL) ||
        (frame->msg_id != CHASSIS_MSG_VELOCITY_CMD) ||
        (frame->len != CHASSIS_VELOCITY_CMD_LEN))
    {
        return false;
    }
    out->seq = ChassisProtocol_GetU16(&frame->payload[0]);
    out->mode = frame->payload[2];
    out->vx_mmps = ChassisProtocol_GetI16(&frame->payload[3]);
    out->vy_mmps = ChassisProtocol_GetI16(&frame->payload[5]);
    out->wz_mradps = ChassisProtocol_GetI16(&frame->payload[7]);
    return true;
}

static inline bool ChassisProtocol_DecodeGripperCmd(
    const SerialFrame *frame, ChassisGripperCmd *out)
{
    if ((frame == NULL) || (out == NULL) ||
        (frame->msg_id != CHASSIS_MSG_GRIPPER_CMD) ||
        (frame->len != CHASSIS_GRIPPER_CMD_LEN))
    {
        return false;
    }
    out->req_id = ChassisProtocol_GetU32(&frame->payload[0]);
    out->action = frame->payload[4];
    out->target_01deg = ChassisProtocol_GetI16(&frame->payload[5]);
    out->timeout_ms = ChassisProtocol_GetU16(&frame->payload[7]);
    return true;
}

static inline size_t ChassisProtocol_EncodeVelocityCmd(
    const ChassisVelocityCmd *cmd, uint8_t *out_bytes)
{
    uint8_t payload[CHASSIS_VELOCITY_CMD_LEN];
    if ((cmd == NULL) || (out_bytes == NULL))
    {
        return 0U;
    }
    ChassisProtocol_PutU16(&payload[0], cmd->seq);
    payload[2] = cmd->mode;
    ChassisProtocol_PutI16(&payload[3], cmd->vx_mmps);
    ChassisProtocol_PutI16(&payload[5], cmd->vy_mmps);
    ChassisProtocol_PutI16(&payload[7], cmd->wz_mradps);
    return SerialFrame_Encode(CHASSIS_MSG_VELOCITY_CMD, payload, CHASSIS_VELOCITY_CMD_LEN, out_bytes);
}

static inline size_t ChassisProtocol_EncodeGripperCmd(
    const ChassisGripperCmd *cmd, uint8_t *out_bytes)
{
    uint8_t payload[CHASSIS_GRIPPER_CMD_LEN];
    if ((cmd == NULL) || (out_bytes == NULL))
    {
        return 0U;
    }
    ChassisProtocol_PutU32(&payload[0], cmd->req_id);
    payload[4] = cmd->action;
    ChassisProtocol_PutI16(&payload[5], cmd->target_01deg);
    ChassisProtocol_PutU16(&payload[7], cmd->timeout_ms);
    return SerialFrame_Encode(CHASSIS_MSG_GRIPPER_CMD, payload, CHASSIS_GRIPPER_CMD_LEN, out_bytes);
}

static inline size_t ChassisProtocol_EncodeTelemetry(
    const ChassisTelemetryFrame *tlm, uint8_t *out_bytes)
{
    uint8_t payload[CHASSIS_TELEMETRY_LEN];
    if ((tlm == NULL) || (out_bytes == NULL))
    {
        return 0U;
    }
    ChassisProtocol_PutU32(&payload[0], tlm->stamp_ms);
    ChassisProtocol_PutI32(&payload[4], tlm->odom_x_mm);
    ChassisProtocol_PutI32(&payload[8], tlm->odom_y_mm);
    ChassisProtocol_PutI16(&payload[12], tlm->yaw_mrad);
    ChassisProtocol_PutI16(&payload[14], tlm->vx_mmps);
    ChassisProtocol_PutI16(&payload[16], tlm->vy_mmps);
    ChassisProtocol_PutI16(&payload[18], tlm->wz_mradps);
    ChassisProtocol_PutI16(&payload[20], tlm->gyro_z_mradps);
    ChassisProtocol_PutU16(&payload[22], tlm->battery_mv);
    ChassisProtocol_PutI16(&payload[24], tlm->gripper_pos_01deg);
    payload[26] = tlm->flags;
    payload[27] = tlm->gripper_state;
    return SerialFrame_Encode(CHASSIS_MSG_TELEMETRY, payload, CHASSIS_TELEMETRY_LEN, out_bytes);
}

static inline size_t ChassisProtocol_EncodeGripperAck(
    const ChassisGripperAckFrame *ack, uint8_t *out_bytes)
{
    uint8_t payload[CHASSIS_GRIPPER_ACK_LEN];
    if ((ack == NULL) || (out_bytes == NULL))
    {
        return 0U;
    }
    ChassisProtocol_PutU32(&payload[0], ack->req_id);
    payload[4] = ack->status;
    ChassisProtocol_PutI16(&payload[5], ack->gripper_pos_01deg);
    return SerialFrame_Encode(CHASSIS_MSG_GRIPPER_ACK, payload, CHASSIS_GRIPPER_ACK_LEN, out_bytes);
}

static inline bool ChassisProtocol_DecodeTelemetry(
    const SerialFrame *frame, ChassisTelemetryFrame *out)
{
    if ((frame == NULL) || (out == NULL) ||
        (frame->msg_id != CHASSIS_MSG_TELEMETRY) ||
        (frame->len != CHASSIS_TELEMETRY_LEN))
    {
        return false;
    }
    out->stamp_ms = ChassisProtocol_GetU32(&frame->payload[0]);
    out->odom_x_mm = ChassisProtocol_GetI32(&frame->payload[4]);
    out->odom_y_mm = ChassisProtocol_GetI32(&frame->payload[8]);
    out->yaw_mrad = ChassisProtocol_GetI16(&frame->payload[12]);
    out->vx_mmps = ChassisProtocol_GetI16(&frame->payload[14]);
    out->vy_mmps = ChassisProtocol_GetI16(&frame->payload[16]);
    out->wz_mradps = ChassisProtocol_GetI16(&frame->payload[18]);
    out->gyro_z_mradps = ChassisProtocol_GetI16(&frame->payload[20]);
    out->battery_mv = ChassisProtocol_GetU16(&frame->payload[22]);
    out->gripper_pos_01deg = ChassisProtocol_GetI16(&frame->payload[24]);
    out->flags = frame->payload[26];
    out->gripper_state = frame->payload[27];
    return true;
}

static inline bool ChassisProtocol_DecodeGripperAck(
    const SerialFrame *frame, ChassisGripperAckFrame *out)
{
    if ((frame == NULL) || (out == NULL) ||
        (frame->msg_id != CHASSIS_MSG_GRIPPER_ACK) ||
        (frame->len != CHASSIS_GRIPPER_ACK_LEN))
    {
        return false;
    }
    out->req_id = ChassisProtocol_GetU32(&frame->payload[0]);
    out->status = frame->payload[4];
    out->gripper_pos_01deg = ChassisProtocol_GetI16(&frame->payload[5]);
    return true;
}

#ifdef __cplusplus
}
#endif

#endif
