#ifndef RESCUE_SERIAL_FRAME_H
#define RESCUE_SERIAL_FRAME_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SERIAL_FRAME_SOF          0xA5U
#define SERIAL_FRAME_VERSION      0x02U
#define SERIAL_FRAME_HEADER_SIZE  4U
#define SERIAL_FRAME_CRC_SIZE     2U
#define SERIAL_FRAME_MAX_PAYLOAD  32U
#define SERIAL_FRAME_MAX_BYTES    (SERIAL_FRAME_HEADER_SIZE + SERIAL_FRAME_MAX_PAYLOAD + SERIAL_FRAME_CRC_SIZE)

typedef struct
{
    uint8_t msg_id;
    uint8_t len;
    uint8_t payload[SERIAL_FRAME_MAX_PAYLOAD];
} SerialFrame;

static inline uint16_t SerialFrame_Crc16Ibm(const uint8_t *data, size_t len)
{
    static const uint16_t kNibbleTable[16] = {
        0x0000U, 0xCC01U, 0xD801U, 0x1400U, 0xF001U, 0x3C00U, 0x2800U, 0xE401U,
        0xA001U, 0x6C00U, 0x7800U, 0xB401U, 0x5000U, 0x9C01U, 0x8801U, 0x4400U
    };
    uint16_t crc = 0xFFFFU;
    size_t i = 0U;
    for (i = 0U; i < len; ++i)
    {
        crc ^= (uint16_t)data[i];
        crc = (uint16_t)((crc >> 4U) ^ kNibbleTable[crc & 0x0FU]);
        crc = (uint16_t)((crc >> 4U) ^ kNibbleTable[crc & 0x0FU]);
    }
    return crc;
}

static inline size_t SerialFrame_Encode(
    uint8_t msg_id, const uint8_t *payload, uint8_t len, uint8_t *out_bytes)
{
    uint16_t crc = 0U;
    uint8_t i = 0U;
    if ((out_bytes == NULL) || (len > SERIAL_FRAME_MAX_PAYLOAD))
    {
        return 0U;
    }
    if ((len > 0U) && (payload == NULL))
    {
        return 0U;
    }
    out_bytes[0] = SERIAL_FRAME_SOF;
    out_bytes[1] = SERIAL_FRAME_VERSION;
    out_bytes[2] = msg_id;
    out_bytes[3] = len;
    for (i = 0U; i < len; ++i)
    {
        out_bytes[4U + i] = payload[i];
    }
    crc = SerialFrame_Crc16Ibm(&out_bytes[1], (size_t)(3U + len));
    out_bytes[4U + len] = (uint8_t)(crc & 0xFFU);
    out_bytes[5U + len] = (uint8_t)((crc >> 8U) & 0xFFU);
    return (size_t)(6U + len);
}

#ifdef __cplusplus
}
#endif

#endif
