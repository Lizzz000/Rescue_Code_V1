# Rescue_omni STM32 固件接入指南（纯执行器模式）

本目录用于后续编写 **三轮全向底盘 STM32 固件**。当前仅保留纯 C99 协议与 HAL 钩子契约（零 `.c` 实现文件），固件开发者可直接基于此契约创建 STM32CubeMX / CMake / Keil 工程。

## 1. 推荐 STM32 分层目录结构

```text
STM32/
├── Interface/                # [已提供] 与 Jetson 严格对齐的 C99 协议与回调钩子
│   ├── serial_frame.h
│   ├── chassis_protocol.h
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
3. **看门狗解锁握手**：锁存后仅当连续收到 **3 帧 `mode = CHASSIS_MODE_DISABLE (0)`** 时清除 `WATCHDOG_LATCHED`（Jetson 端 `omni_driver` 会自动执行解锁）。
4. **100 Hz 遥测周期** (`ChassisHal_Tick100Hz`)：打包发送 28 B `0x10` 帧。

## 4. 联调自检

可使用 [serial_protocol_v2.md](../docs/serial_protocol_v2.md) 中的 4 组 Golden Hex Vectors 进行环回测试。
