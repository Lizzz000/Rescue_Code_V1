#include "main.h"
#include "can.h"
#include "tim.h"
#include "gpio.h"

#include "bsp_adc.h"
#include "bsp_can.h"
#include "bsp_dwt.h"
#include "bsp_usart.h"
#include "chassis_task.h"
#include "dm_motor_ctrl.h"
#include <stdbool.h>

void SystemClock_Config(void);

static volatile bool control_pending;

static void watchdog_reload(void)
{
    IWDG->KR = 0xAAAAU;
}

static void watchdog_start(void)
{
    /* LSI nominally 32 kHz, /32 and 200 counts give about 200 ms. */
    IWDG->KR = 0xCCCCU;
    IWDG->KR = 0x5555U;
    IWDG->PR = IWDG_PR_PR_1 | IWDG_PR_PR_0;
    IWDG->RLR = 200U - 1U;
    const uint32_t start = HAL_GetTick();
    while ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U)
    {
        if (HAL_GetTick() - start > 5U) {Error_Handler();}
    }
    watchdog_reload();
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        control_pending = true;
    }
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    DWT_Init(168U);

    MX_GPIO_Init();
    MX_CAN1_Init();
    MX_TIM3_Init();

    /* Wait for DM-H3510 power-up self-check */
    HAL_Delay(500);

    chassis_task_init();
    bsp_can_init();
    bsp_usart_init();
    /* All blocking power-up and BMI088 reset delays have completed. */
    watchdog_start();
    if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
    {
        Error_Handler();
    }
    while (1)
    {
        /* PRIMASK 使检查和休眠之间到来的中断保持挂起并唤醒 WFI。
         * 主循环落后时只处理最新一拍，避免连发过时的三轮命令。 */
        __disable_irq();
        if (!control_pending)
        {
            __DSB();
            __WFI();
            __enable_irq();
            continue;
        }
        control_pending = false;
        __enable_irq();

        dm_motor_process_rx();
        const uint32_t now = HAL_GetTick();
        bsp_adc_tick(now);
        chassis_task_tick(now);
        bsp_usart_debug_tick();
        watchdog_reload();
    }
}

/**
 * @brief System Clock Configuration (DJI RoboMaster Type-C board)
 *        HSE = 12 MHz -> SYSCLK = 168 MHz, AHB = 168 MHz, APB1 = 42 MHz, APB2 = 84 MHz
 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 6;
    RCC_OscInitStruct.PLL.PLLN = 168;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
    {
        Error_Handler();
    }
}

void Error_Handler(void)
{
    __disable_irq();
    TIM10->CCR1 = 0U;
    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
