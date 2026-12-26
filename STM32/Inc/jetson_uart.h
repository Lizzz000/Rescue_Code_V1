#ifndef RESCUE_JETSON_UART_H
#define RESCUE_JETSON_UART_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define JETSON_UART_RX_LOST SIZE_MAX

void jetson_uart_init(void);

/* 单一调用方。丢字节时丢弃积压，返回 JETSON_UART_RX_LOST，调用方应重置拆帧器。 */
size_t jetson_uart_read(uint8_t *dst, size_t capacity);

/* 成功时已复制整批数据，忙时不接收任何字节。 */
bool jetson_uart_write(const uint8_t *src, size_t size);

#ifdef __cplusplus
}
#endif

#endif
