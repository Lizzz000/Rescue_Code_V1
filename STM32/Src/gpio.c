#include "gpio.h"

void MX_GPIO_Init(void)
{
    /* GPIO Ports Clock Enable (DJI Type-C board: HSE PH0/PH1, SWD PA13/PA14, CAN1 PD0/PD1) */
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
}
