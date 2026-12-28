#ifndef BMI088_REG_H
#define BMI088_REG_H

/* 对齐大疆官方 20.standard_robot/components/devices/BMI088reg.h */

/* Accelerometer registers */
#define BMI088_ACC_CHIP_ID           0x00U
#define BMI088_ACC_CHIP_ID_VALUE     0x1EU
#define BMI088_ACCEL_XOUT_L          0x12U
#define BMI088_TEMP_M                0x22U
#define BMI088_TEMP_L                0x23U
#define BMI088_ACC_CONF              0x40U
#define BMI088_ACC_CONF_MUST_SET     0x80U
#define BMI088_ACC_NORMAL            (0x2U << 4U)
#define BMI088_ACC_200_HZ            0x09U
#define BMI088_ACC_800_HZ            0x0BU
#define BMI088_ACC_RANGE             0x41U
#define BMI088_ACC_RANGE_6G          0x01U
#define BMI088_ACC_PWR_CONF          0x7CU
#define BMI088_ACC_PWR_ACTIVE_MODE   0x00U
#define BMI088_ACC_PWR_CTRL          0x7DU
#define BMI088_ACC_ENABLE_ACC_ON     0x04U
#define BMI088_ACC_SOFTRESET         0x7EU
#define BMI088_ACC_SOFTRESET_VALUE   0xB6U

/* Gyroscope registers */
#define BMI088_GYRO_CHIP_ID          0x00U
#define BMI088_GYRO_CHIP_ID_VALUE    0x0FU
#define BMI088_GYRO_X_L              0x02U
#define BMI088_GYRO_RANGE            0x0FU
#define BMI088_GYRO_500              0x02U
#define BMI088_GYRO_BANDWIDTH        0x10U
#define BMI088_GYRO_1000_116_HZ      0x02U
#define BMI088_GYRO_SOFTRESET        0x14U
#define BMI088_GYRO_SOFTRESET_VALUE  0xB6U
#define BMI088_GYRO_CTRL             0x15U
#define BMI088_DRDY_ON               0x80U
#define BMI088_GYRO_INT3_IO_CONF     0x16U
#define BMI088_GYRO_INT3_PP_HIGH     0x01U
#define BMI088_GYRO_INT3_IO_MAP      0x18U
#define BMI088_GYRO_DRDY_IO_INT3     0x01U

/* Sensitivity factors (SI: rad/s per LSB, m/s^2 per LSB) */
#define BMI088_GYRO_500_SEN          0.0002663161090079238f
#define BMI088_ACCEL_6G_SEN          0.00179443359375f

#endif /* BMI088_REG_H */
