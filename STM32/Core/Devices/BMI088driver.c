#include "BMI088driver.h"
#include "BMI088reg.h"
#include "bmi088_gyro.h"
#include "bsp_dwt.h"
#include "bsp_imu_pwm.h"
#include "main.h"
#include <math.h>

#define ACC_CALIBRATION (BMI088_ACC_CONF_MUST_SET | BMI088_ACC_200_HZ) /* OSR4 */
#define ACC_RUNTIME (BMI088_ACC_CONF_MUST_SET | BMI088_ACC_NORMAL | BMI088_ACC_800_HZ)

/* EXTI 是唯一写者。奇数表示写入中，两个相同偶数之间的快照才可用。 */
static volatile InsSample latest_sample;
static volatile uint32_t sample_seq;
static QuaternionInsState ins_state;
static GyroTempCtrl temp_ctrl;
static uint32_t ins_dwt_cnt;
static float last_temp_c;
static enum {ACC_CALIBRATING, ACC_VERIFY, ACC_SETTLING, ACC_RUNNING, ACC_FAILED} accel_stage;
static uint32_t accel_switch_ms;
static unsigned temp_div;

static void init_pins(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_SPI1_CLK_ENABLE();

    /* SPI1 共用总线：PA4 片选加速度计，PB0 片选陀螺仪。 */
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
    pins.Pin = GPIO_PIN_5; /* INT3_GYRO */
    HAL_GPIO_Init(GPIOC, &pins);

    /* APB2 84 MHz / 16 = 5.25 MHz，SPI 模式 3。 */
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_CPOL |
                SPI_CR1_CPHA | SPI_CR1_BR_1 | SPI_CR1_BR_0 | SPI_CR1_SPE;
}

static bool transfer_cs(GPIO_TypeDef *port, uint16_t pin, uint8_t *bytes, unsigned length)
{
    port->BSRR = (uint32_t)pin << 16;
    for (unsigned i = 0; i < length; ++i)
    {
        /* 每次完整接收后才发下一字节。硬件异常时也不能滞留在中断里。 */
        SPI1->DR = bytes[i];
        unsigned budget = 512U;
        while ((SPI1->SR & SPI_SR_RXNE) == 0U)
        {
            if (--budget == 0U)
            {
                port->BSRR = pin;
                return false;
            }
        }
        bytes[i] = (uint8_t)SPI1->DR;
    }
    port->BSRR = pin;
    return true;
}

static bool gyro_transfer(uint8_t *bytes, unsigned length)
{
    return transfer_cs(GPIOB, GPIO_PIN_0, bytes, length);
}

static bool gyro_configure(uint8_t reg, uint8_t value, uint8_t mask)
{
    uint8_t data[2] = {reg, value};
    if (!gyro_transfer(data, sizeof(data))) {return false;}
    HAL_Delay(1U);
    data[0] = (uint8_t)(reg | 0x80U);
    data[1] = 0U;
    return gyro_transfer(data, sizeof(data)) && (data[1] & mask) == value;
}

static bool accel_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t data[2] = {reg, value};
    return transfer_cs(GPIOA, GPIO_PIN_4, data, sizeof(data));
}

static bool accel_read_reg(uint8_t reg, uint8_t *value)
{
    /* BMI088 加速度计 SPI 读协议：地址后有 1 个占位字节。 */
    uint8_t data[3] = {(uint8_t)(reg | 0x80U), 0U, 0U};
    if (!transfer_cs(GPIOA, GPIO_PIN_4, data, sizeof(data))) {return false;}
    *value = data[2];
    return true;
}

static bool accel_configure(uint8_t reg, uint8_t value)
{
    uint8_t readback = 0U;
    if (!accel_write_reg(reg, value)) {return false;}
    HAL_Delay(1U);
    return accel_read_reg(reg, &readback) && readback == value;
}

static bool init_accel(void)
{
    uint8_t id = 0U;
    /* 首次拉低 PA4 令加速度计从 I2C 切入 SPI 模式，软复位后需再次切换。 */
    (void)accel_read_reg(BMI088_ACC_CHIP_ID, &id);
    HAL_Delay(1U);
    if (!accel_write_reg(BMI088_ACC_SOFTRESET, BMI088_ACC_SOFTRESET_VALUE)) {return false;}
    HAL_Delay(50U);
    (void)accel_read_reg(BMI088_ACC_CHIP_ID, &id);
    HAL_Delay(1U);
    if (!accel_read_reg(BMI088_ACC_CHIP_ID, &id) || id != BMI088_ACC_CHIP_ID_VALUE)
    {
        return false;
    }
    if (!accel_configure(BMI088_ACC_PWR_CONF, BMI088_ACC_PWR_ACTIVE_MODE) ||
        !accel_configure(BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE_ACC_ON) ||
        !accel_configure(BMI088_ACC_CONF, ACC_CALIBRATION) ||
        !accel_configure(BMI088_ACC_RANGE, BMI088_ACC_RANGE_6G))
    {
        return false;
    }
    HAL_Delay(5U);
    return true;
}

void BMI088_gyro_init(void)
{
    init_pins();
    bsp_imu_pwm_init();
    imu_pwm_set(0U);
    QuaternionINS_Init(&ins_state);
    latest_sample = (InsSample){0};
    sample_seq = 0U;
    temp_ctrl.iout = 0.0f;
    temp_div = 0U;
    last_temp_c = NAN;
    accel_stage = ACC_CALIBRATING;
    if (!init_accel()) {return;}

    /* 仅上电、TIM3 启动前等待陀螺仪复位。 */
    uint8_t id[2] = {(uint8_t)(BMI088_GYRO_CHIP_ID | 0x80U), 0U};
    uint8_t reset[2] = {BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE};
    if (!gyro_transfer(id, sizeof(id)) || id[1] != BMI088_GYRO_CHIP_ID_VALUE ||
        !gyro_transfer(reset, sizeof(reset)))
    {
        return;
    }
    HAL_Delay(35U);
    if (!gyro_configure(BMI088_GYRO_RANGE, BMI088_GYRO_500, 0xFFU) ||
        !gyro_configure(BMI088_GYRO_BANDWIDTH, BMI088_GYRO_1000_116_HZ, 0x7FU) ||
        !gyro_configure(BMI088_GYRO_INT3_IO_CONF, BMI088_GYRO_INT3_PP_HIGH, 0x0FU) ||
        !gyro_configure(BMI088_GYRO_INT3_IO_MAP, BMI088_GYRO_DRDY_IO_INT3, 0xFFU) ||
        !gyro_configure(BMI088_GYRO_CTRL, BMI088_DRDY_ON, 0xFFU))
    {
        return;
    }
    ins_dwt_cnt = DWT_GetCycles();
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_5);
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 3U, 0U);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
}

/* 校准结束后分拍写寄存器、读回、等待滤波器稳定。中断中不调用 HAL_Delay。 */
static void restore_accel_bandwidth(uint32_t now)
{
    if (accel_stage == ACC_CALIBRATING && ins_state.converged)
    {
        accel_switch_ms = now;
        accel_stage = accel_write_reg(BMI088_ACC_CONF, ACC_RUNTIME) ? ACC_VERIFY : ACC_FAILED;
    }
    else if (accel_stage == ACC_VERIFY && now - accel_switch_ms >= 2U)
    {
        uint8_t value = 0U;
        accel_stage = accel_read_reg(BMI088_ACC_CONF, &value) && value == ACC_RUNTIME ?
            ACC_SETTLING : ACC_FAILED;
    }
    else if (accel_stage == ACC_SETTLING && now - accel_switch_ms >= 10U)
    {
        accel_stage = ACC_RUNNING;
    }
}

void EXTI9_5_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_5) == 0U) {return;}
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_5);

    const uint32_t stamp = HAL_GetTick();
    const float dt_s = DWT_GetDeltaT(&ins_dwt_cnt);

    uint8_t gbuf[9] = {(uint8_t)(BMI088_GYRO_CHIP_ID | 0x80U)};
    const bool g_ok = gyro_transfer(gbuf, sizeof(gbuf));

    uint8_t abuf[8] = {(uint8_t)(BMI088_ACCEL_XOUT_L | 0x80U)};
    const bool a_ok = (accel_stage == ACC_CALIBRATING || accel_stage == ACC_RUNNING) &&
        transfer_cs(GPIOA, GPIO_PIN_4, abuf, sizeof(abuf));

    /* 100 Hz 恒温闭环，在 EXTI 中独占 SPI1 读温度。 */
    if (++temp_div >= 10U)
    {
        temp_div = 0U;
        uint8_t id = 0U;
        uint8_t tbuf[4] = {(uint8_t)(BMI088_TEMP_M | 0x80U), 0U, 0U, 0U};
        /* MISO 断线时全零或全一也能完成传输，先核对温度传感器所在芯片的 ID。 */
        last_temp_c = NAN;
        if (accel_stage != ACC_FAILED &&
            accel_read_reg(BMI088_ACC_CHIP_ID, &id) && id == BMI088_ACC_CHIP_ID_VALUE &&
            transfer_cs(GPIOA, GPIO_PIN_4, tbuf, sizeof(tbuf)))
        {
            last_temp_c = Gyro_DecodeTempC(tbuf[2], tbuf[3]);
        }
        /* 温控器在读温失败或超温时清除积分，本拍直接写零占空比。 */
        imu_pwm_set(Gyro_TempCtrlStep(&temp_ctrl, last_temp_c, 0.01f));
    }

    InsSample sample = QuaternionINS_Update(
        &ins_state, stamp, dt_s, g_ok ? gbuf : NULL, a_ok ? abuf : NULL, last_temp_c);
    restore_accel_bandwidth(stamp);
    if (accel_stage != ACC_RUNNING) {sample.ready = false;}
    ++sample_seq;
    __DMB();
    latest_sample = sample;
    __DMB();
    ++sample_seq;
}

bool BMI088_ins_read(InsSample *out)
{
    if (!out) {return false;}
    for (unsigned attempt = 0U; attempt < 3U; ++attempt)
    {
        const uint32_t before = sample_seq;
        if (before & 1U) {continue;}
        __DMB();
        const InsSample sample = latest_sample;
        /* 取时也放在序列号保护内，避免跨毫秒抢占导致新帧被判过期。 */
        const uint32_t now_ms = HAL_GetTick();
        __DMB();
        if (sample_seq != before) {continue;}

        const bool stale = now_ms - sample.stamp_ms >= INS_STALE_MS;
        if (stale) {imu_pwm_set(0U);}
        *out = sample;
        out->ready = sample.ready && !stale;
        return out->ready;
    }

    /* 限制重试次数，无法取得一致数据时让控制拍正常执行失能路径。 */
    imu_pwm_set(0U);
    *out = (InsSample){0};
    return false;
}
