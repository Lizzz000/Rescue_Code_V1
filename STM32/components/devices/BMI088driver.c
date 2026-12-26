#include "BMI088driver.h"
#include "main.h"

/* BMI088 陀螺仪，±500 °/s，1 kHz 采样，116 Hz 带宽。 */
#include "bmi088_gyro.h"
#define GYRO_RANGE 0x0FU
#define GYRO_BANDWIDTH 0x10U
#define GYRO_SOFT_RESET 0x14U
#define GYRO_INT_CTRL 0x15U
#define GYRO_INT_IO 0x16U
#define GYRO_INT_MAP 0x18U

/* EXTI 优先级低于 TIM3。写完另一槽后再切换，控制中断可随时抢占。 */
static volatile GyroSample samples[2];
static volatile unsigned active;
static GyroBias bias;

static void init_pins(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_SPI1_CLK_ENABLE();

    /* SPI1 共用总线，PA4 始终释放加速度计，PB0 只选择陀螺仪。 */
    GPIOA->BSRR = GPIO_PIN_4;
    GPIOB->BSRR = GPIO_PIN_0;
    GPIO_InitTypeDef pins = {0};
    pins.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    pins.Mode = GPIO_MODE_OUTPUT_PP;
    pins.Pin = GPIO_PIN_4;
    HAL_GPIO_Init(GPIOA, &pins);
    pins.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOB, &pins);
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Alternate = GPIO_AF5_SPI1;
    pins.Pin = GPIO_PIN_3 | GPIO_PIN_4; /* SCK、MISO */
    HAL_GPIO_Init(GPIOB, &pins);
    pins.Pin = GPIO_PIN_7; /* MOSI */
    HAL_GPIO_Init(GPIOA, &pins);
    pins.Mode = GPIO_MODE_IT_RISING;
    pins.Pull = GPIO_PULLDOWN;
    pins.Pin = GPIO_PIN_5;
    HAL_GPIO_Init(GPIOC, &pins);

    /* APB2 84 MHz / 16 = 5.25 MHz，SPI 模式 3。 */
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_CPOL |
                SPI_CR1_CPHA | SPI_CR1_BR_1 | SPI_CR1_BR_0 | SPI_CR1_SPE;
}

static bool transfer(uint8_t *bytes, unsigned length)
{
    GPIOB->BSRR = (uint32_t)GPIO_PIN_0 << 16;
    for (unsigned i = 0; i < length; ++i)
    {
        /* 每次完整接收后才发下一字节。硬件异常时也不能滞留在中断里。 */
        SPI1->DR = bytes[i];
        unsigned budget = 512U;
        while ((SPI1->SR & SPI_SR_RXNE) == 0U)
        {
            if (--budget == 0U)
            {
                GPIOB->BSRR = GPIO_PIN_0;
                return false;
            }
        }
        bytes[i] = (uint8_t)SPI1->DR;
    }
    GPIOB->BSRR = GPIO_PIN_0;
    return true;
}

static bool configure(uint8_t reg, uint8_t value, uint8_t mask)
{
    uint8_t data[] = {reg, value};
    if (!transfer(data, sizeof(data))) {return false;}
    HAL_Delay(1U);
    data[0] = reg | 0x80U;
    data[1] = 0U;
    return transfer(data, sizeof(data)) && (data[1] & mask) == value;
}

void BMI088_gyro_init(void)
{
    init_pins();
    /* 仅上电、TIM3 启动前等待传感器复位。 */
    uint8_t id[] = {0x80U, 0U};
    uint8_t reset[] = {GYRO_SOFT_RESET, 0xB6U};
    if (!transfer(id, sizeof(id)) || id[1] != GYRO_ID || !transfer(reset, sizeof(reset))) {return;}
    HAL_Delay(35U);
    if (!configure(GYRO_RANGE, 0x02U, 0xFFU) ||
        !configure(GYRO_BANDWIDTH, 0x02U, 0x7FU) || /* 位 7 固定读为 1 */
        !configure(GYRO_INT_IO, 0x01U, 0x0FU) ||  /* INT3 推挽、高有效 */
        !configure(GYRO_INT_MAP, 0x01U, 0xFFU) ||
        !configure(GYRO_INT_CTRL, 0x80U, 0xFFU))
    {
        return;
    }
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_5);
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 3U, 0U);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
}

void EXTI9_5_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_5) == 0U) {return;}
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_5);
    const unsigned next = active ^ 1U;
    const uint32_t stamp = HAL_GetTick();
    uint8_t data[9] = {0x80U};
    const bool ok = transfer(data, sizeof(data));
    samples[next] = Gyro_Decode(&bias, stamp, ok ? data : NULL);
    __DMB();
    active = next;
}

bool BMI088_gyro_read(uint32_t now_ms, int16_t *yaw_mradps)
{
    const GyroSample sample = samples[active];
    const bool fresh = sample.ready && now_ms - sample.stamp_ms < GYRO_STALE_MS;
    *yaw_mradps = fresh ? sample.rate_mradps : 0;
    return fresh;
}
