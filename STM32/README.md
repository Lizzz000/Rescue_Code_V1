# Rescue_omni STM32 固件接入指南（纯执行器模式）

本目录用于后续编写 **三轮全向底盘 STM32 固件**。当前仅保留纯 C99 协议与 HAL 钩子契约（零 `.c` 实现文件），固件开发者可直接基于此契约创建 STM32CubeMX / CMake / Keil 工程。

## 1. 推荐 STM32 分层目录结构

```text
STM32/
├── Interface/                # [已提供] 与 Jetson 严格对齐的 C99 协议与回调钩子
│   ├── serial_frame.h
│   ├── chassis_protocol.h
│   ├── chassis_core.h
│   └── chassis_hal_hooks.h
├── Core/                     # CubeMX 生成的启动、时钟、USART+DMA、定时器与 CAN 外设配置
├── BSP/                      # 串口 DMA+IDLE 收发、编码器/CAN 电机反馈、IMU 与夹爪执行器
├── Modules/                  # 三轮 120° 全向正逆运动学、速度环 PID、全向里程计积分与 250ms 看门狗
└── App/                      # 1kHz 控制任务与 100Hz 遥测上报主循环（实现 chassis_hal_hooks.h）
```

## 2. 三轮 120° 全向运动学与里程计公式

设底盘中心到轮子中心半径为 $R$（`chassis_radius_m = 0.160`），前轮位于 $\theta_0 = 0^\circ$、左后轮 $\theta_1 = 120^\circ$、右后轮 $\theta_2 = 240^\circ$：

- **逆解（由 `0x01` `vx_mmps`, `vy_mmps`, `wz_mradps` 求三轮线速度）**：
  - $v_{\text{front}} = v_y + R \omega_z$
  - $v_{\text{left}} = -\frac{\sqrt{3}}{2} v_x - \frac{1}{2} v_y + R \omega_z$
  - $v_{\text{right}} = \frac{\sqrt{3}}{2} v_x - \frac{1}{2} v_y + R \omega_z$
- **正解与里程计积分（上报至 `0x10` 28 B 遥测帧）**：
  - $v_x = \frac{v_{\text{right}} - v_{\text{left}}}{\sqrt{3}},\quad v_y = \frac{2 v_{\text{front}} - v_{\text{left}} - v_{\text{right}}}{3},\quad \omega_z = \frac{v_{\text{front}} + v_{\text{left}} + v_{\text{right}}}{3 R}$
  - 航向优先融合板载 IMU `gyro_z`，位姿积分 $(x, y, \psi)$ 后填入 `odom_x_mm`、`odom_y_mm`、`yaw_mrad`。

## 3. 时序与看门狗安全规则

1. **串口参数**：`921600 bps, 8N1`，推荐 USART RX DMA + IDLE 中断接收，TX DMA 发送。
2. **1 kHz 控制周期** (`ChassisHal_Tick1kHz`)：执行三轮电机闭环与 250 ms 看门狗检测；超时立即零速刹车并置位 `CHASSIS_FLAG_WATCHDOG_LATCHED` (`bit 1`)。
3. **看门狗解锁握手**：锁存后仅当连续收到 **3 帧 `mode = CHASSIS_MODE_DISABLE (0)`** 时清除 `WATCHDOG_LATCHED`（Jetson 端 `omni_control` 会自动执行解锁）。
4. **100 Hz 遥测周期** (`ChassisHal_Tick100Hz`)：打包发送 28 B `0x10` 帧。
5. **夹爪回执**：收到 `0x02` 时立即回复一次 `0x11`。受理并开始运动回 `MOVING (1)`，非法指令回 `REJECTED (5)`。到达终态 `REACHED (2)`、`STALLED (3)` 或 `TIMEOUT (4)` 时，同步更新 `0x10` 的 `gripper_state`，并调用 `ChassisHal_ReportGripperResult` 再发送一帧终态 `0x11`。业务结构体含对齐填充，禁止直接 `memcpy` 到串口，必须使用 `ChassisProtocol_Encode*` / `Decode*`。

## 4. 最小 App 循环

`chassis_core.h` 已包含正逆运动学、中点里程计、250 ms 看门狗和 3 帧 `DISABLE` 解锁，并提供 `ChassisCore_SetGyroCalibration`（同时校准航向积分与 `0x10` 的 `gyro_z_mradps` 零偏/死区）、`min_wheel_mmps`（默认 `0.0f`，三轮等比例防静摩擦最小启动速度补偿且零速保持严格为零）、`max_wheel_mmps`（三轮等比例去饱和）和 `ChassisCore_SetMotorFault`（置位 `CHASSIS_FLAG_MOTOR_FAULT` `bit 3` 并立即输出零速）。CubeMX 工程只需在 1 kHz 任务里对接编码器、IMU 和串口 DMA：

```c
#include "chassis_core.h"

static ChassisCoreState g_core;

void App_Init(void)
{
    ChassisCore_Init(&g_core, 160.0f); /* 半径 mm，与 chassis_radius_m = 0.160 一致 */
    g_core.battery_mv = 24000U;
}

void App_OnUartBytes(const uint8_t *bytes, size_t len, uint32_t now_ms)
{
    /* 契约要求：所有 ChassisCore_* 调用必须串行化（同一任务或临界区）；
     * ChassisHal_UartDmaSend 必须在返回前将 bytes 拷贝进 BSP 发送环形缓冲区，不可直接挂接调用者栈/结构体指针。 */
    ChassisCore_OnRxBytes(&g_core, bytes, len, now_ms);
    if (g_core.tx_len > 0U) {
        size_t sent = ChassisHal_UartDmaSend(g_core.tx_frame, g_core.tx_len); /* 即时 0x11 */
        ChassisCore_ConsumeTx(&g_core, sent);
    }
    Motor_SetWheelSpeed(g_core.cmd_wheel_mmps);
}

void App_Tick1kHz(uint32_t now_ms)
{
    float wheel_mmps[3];
    int16_t gyro_z = 0;
    bool imu_ready = Imu_ReadGyroZ(&gyro_z);
    Encoder_ReadWheelMmps(wheel_mmps);
    ChassisCore_Tick1kHz(&g_core, now_ms, wheel_mmps, imu_ready, gyro_z);
    Motor_SetWheelSpeed(g_core.cmd_wheel_mmps);
    if (g_core.tx_len > 0U) {
        size_t sent = ChassisHal_UartDmaSend(g_core.tx_frame, g_core.tx_len); /* 夹爪超时终态 0x11 */
        ChassisCore_ConsumeTx(&g_core, sent);
    }
}

void App_OnGripperDone(uint8_t terminal_status, int16_t pos_01deg)
{
    /* 到位传 CHASSIS_GRIPPER_REACHED，夹住物块堵转传 CHASSIS_GRIPPER_STALLED */
    ChassisCore_CompleteGripper(&g_core, terminal_status, pos_01deg);
    if (g_core.tx_len > 0U) {
        size_t sent = ChassisHal_UartDmaSend(g_core.tx_frame, g_core.tx_len);
        ChassisCore_ConsumeTx(&g_core, sent);
    }
}

void App_Tick100Hz(uint32_t now_ms)
{
    uint8_t frame[40];
    size_t len = ChassisCore_BuildTelemetryFrame(&g_core, now_ms, frame);
    ChassisHal_UartDmaSend(frame, len);
}
```

## 5. 联调自检

可使用 [serial_protocol_v2.md](../docs/serial_protocol_v2.md) 中的 4 组 Golden Hex Vectors 进行环回测试。
