#include "bsp_dwt.h"
#include "main.h"

static uint32_t cpu_freq_hz = 168000000U;

void DWT_Init(uint32_t cpu_freq_mhz)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    if (cpu_freq_mhz > 0U)
    {
        cpu_freq_hz = cpu_freq_mhz * 1000000U;
    }
}

float DWT_GetDeltaT(uint32_t *cnt_last)
{
    const uint32_t cnt_now = DWT->CYCCNT;
    const float dt = (float)(cnt_now - *cnt_last) / (float)cpu_freq_hz;
    *cnt_last = cnt_now;
    return dt;
}

uint32_t DWT_GetCycles(void)
{
    return DWT->CYCCNT;
}
