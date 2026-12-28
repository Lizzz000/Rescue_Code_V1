#include "main.h"
#include "stm32f4xx_it.h"
#include "can.h"
#include "tim.h"

void NMI_Handler(void)
{
}

void HardFault_Handler(void)
{
    TIM10->CCR1 = 0U;
    while (1)
    {
    }
}

void MemManage_Handler(void)
{
    TIM10->CCR1 = 0U;
    while (1)
    {
    }
}

void BusFault_Handler(void)
{
    TIM10->CCR1 = 0U;
    while (1)
    {
    }
}

void UsageFault_Handler(void)
{
    TIM10->CCR1 = 0U;
    while (1)
    {
    }
}

void SVC_Handler(void)
{
}

void DebugMon_Handler(void)
{
}

void PendSV_Handler(void)
{
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void CAN1_RX0_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan1);
}

void TIM3_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim3);
}
