#ifndef BSP_DWT_H
#define BSP_DWT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 对齐 RoboMaster-C-Board-INS-Example/Bsp/bsp_dwt.h：Cortex-M4 DWT 微秒级时间基准。 */
void DWT_Init(uint32_t cpu_freq_mhz);
float DWT_GetDeltaT(uint32_t *cnt_last);
uint32_t DWT_GetCycles(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_DWT_H */
