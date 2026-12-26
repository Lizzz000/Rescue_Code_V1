#ifndef BSP_USART_H
#define BSP_USART_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_USART_RX_LOST SIZE_MAX

void bsp_usart_init(void);
size_t bsp_usart_read(uint8_t *dst, size_t capacity);
bool bsp_usart_write(const uint8_t *src, size_t size);

#ifdef __cplusplus
}
#endif

#endif /* BSP_USART_H */
