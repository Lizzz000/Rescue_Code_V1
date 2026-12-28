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
/* 主循环在主帧排队后调用。仅向 USART6 追加完整诊断批次，忙或容量不足时返回 false。 */
bool bsp_usart_debug_write(const uint8_t *src, size_t size);
/* 每个 1 ms 控制拍末调用一次，非阻塞地推进 USART6 调试镜像。 */
void bsp_usart_debug_tick(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_USART_H */
