#ifndef RESCUE_SERIAL_FRAME_H
#define RESCUE_SERIAL_FRAME_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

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

/* 流式解析器。buf 只保留尚未成帧的字节，失步后从下一个 SOF 重新同步。 */
typedef struct
{
    uint8_t buf[SERIAL_FRAME_MAX_BYTES];
    size_t len;
    uint32_t crc_errors;
} SerialFrameParserC;

static inline void SerialFrame_ParserInit(SerialFrameParserC *p)
{
    if (p == NULL)
    {
        return;
    }
    p->len = 0U;
    p->crc_errors = 0U;
}

static inline void SerialFrame_ParserDrop(SerialFrameParserC *p, size_t count)
{
    if (count >= p->len)
    {
        p->len = 0U;
        return;
    }
    memmove(p->buf, p->buf + count, p->len - count);
    p->len -= count;
}

/* 返回 1 表示 out_frame 已写入一帧完整报文，返回 0 表示还要继续喂字节。 */
/* 从缓冲区尝试解出一帧；在虚假 SOF 丢弃后可循环调用，避免粘包中第二帧滞留。 */
static inline int SerialFrame_ParserTryPop(
    SerialFrameParserC *p, SerialFrame *out_frame)
{
    size_t sof = 0U;
    if ((p == NULL) || (out_frame == NULL))
    {
        return 0;
    }

    for (;;)
    {
        sof = 0U;
        while ((sof < p->len) && (p->buf[sof] != SERIAL_FRAME_SOF))
        {
            sof += 1U;
        }
        if (sof > 0U)
        {
            SerialFrame_ParserDrop(p, sof);
        }
        if (p->len < SERIAL_FRAME_HEADER_SIZE)
        {
            return 0;
        }

        {
            const uint8_t ver = p->buf[1];
            const uint8_t msg_id = p->buf[2];
            const uint8_t payload_len = p->buf[3];
            size_t total = 0U;
            uint16_t expected = 0U;
            uint16_t actual = 0U;
            uint8_t i = 0U;
            if ((ver != SERIAL_FRAME_VERSION) || (payload_len > SERIAL_FRAME_MAX_PAYLOAD))
            {
                SerialFrame_ParserDrop(p, 1U);
                continue;
            }
            total = (size_t)SERIAL_FRAME_HEADER_SIZE + (size_t)payload_len +
                    (size_t)SERIAL_FRAME_CRC_SIZE;
            if (p->len < total)
            {
                return 0;
            }
            expected = SerialFrame_Crc16Ibm(&p->buf[1], (size_t)(3U + payload_len));
            actual = (uint16_t)(
                p->buf[4U + payload_len] |
                ((uint16_t)p->buf[5U + payload_len] << 8U));
            if (expected != actual)
            {
                p->crc_errors += 1U;
                SerialFrame_ParserDrop(p, 1U);
                continue;
            }
            out_frame->msg_id = msg_id;
            out_frame->len = payload_len;
            for (i = 0U; i < payload_len; ++i)
            {
                out_frame->payload[i] = p->buf[4U + i];
            }
            SerialFrame_ParserDrop(p, total);
            return 1;
        }
    }
    return 0;
}

static inline int SerialFrame_ParserFeedByte(
    SerialFrameParserC *p, uint8_t byte, SerialFrame *out_frame)
{
    if ((p == NULL) || (out_frame == NULL))
    {
        return 0;
    }
    if (p->len >= SERIAL_FRAME_MAX_BYTES)
    {
        SerialFrame_ParserDrop(p, 1U);
    }
    p->buf[p->len] = byte;
    p->len += 1U;
    return SerialFrame_ParserTryPop(p, out_frame);
}

#ifdef __cplusplus
}
#endif

#endif
