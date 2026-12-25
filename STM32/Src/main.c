#include "main.h"
#include "can.h"
#include "tim.h"
#include "gpio.h"

#include "bsp_can.h"
#include "dm_motor_drv.h"
#include "dm_motor_ctrl.h"

void SystemClock_Config(void);

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        dm_motor_timer_1khz_callback();
    }
}

int main(void)
{
    uint8_t i;

    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_CAN1_Init();
    MX_TIM3_Init();

    /* Wait for DM-H3510 power-up self-check */
    HAL_Delay(500);

    bsp_can_init();
    dm_motor_init();

    /* Switch all 3 motors to MIT mode in RAM (do NOT call save_motor_data on boot) */
    for (i = 0U; i < num; ++i)
    {
        write_motor_data(motor[i].id, RID_CMODE, (uint8_t)mit_mode, 0U, 0U, 0U);
        HAL_Delay(2);
        read_motor_data(motor[i].id, RID_PMAX);
        HAL_Delay(2);
        read_motor_data(motor[i].id, RID_VMAX);
        HAL_Delay(2);
        read_motor_data(motor[i].id, RID_TMAX);
        HAL_Delay(2);
        read_motor_data(motor[i].id, RID_CMODE);
        HAL_Delay(2);
    }

    dm_motor_enable_all(&hcan1);
    HAL_Delay(10);
    HAL_TIM_Base_Start_IT(&htim3);

    while (1)
    {
        dm_motor_poll_online(HAL_GetTick());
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
    RCC_OscInitStruct.PLL.PLLQ = 4;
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
