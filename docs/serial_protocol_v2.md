# STM32 串口通信协议 v2（三轮全向）

物理层：USB 转串口（CH340 / CP2102N / FT232），**`921600 bps, 8N1`**。Linux POSIX 串口端禁用 `HUPCL` 并开启 `ASYNC_LOW_LATENCY`，配合 `99-omni-chassis.rules` 将 FTDI `latency_timer` 设为 `1`。
C99 权威定义见：[serial_frame.h](../STM32/Interface/serial_frame.h)、[chassis_protocol.h](../STM32/Interface/chassis_protocol.h)、[chassis_core.h](../STM32/Interface/chassis_core.h)。

[C 板电机固件](../STM32/application/motor_chassis.c) 通过 USART6 收发。0x10 每 10 ms 发送，电机故障发生时提前上报。车体速度和里程由后轮、右前轮、左前轮反馈计算。当前不接 IMU、电池采样或夹爪，相关测量字段为 0，IMU_READY 清零，0x02 请求以 0x11 返回 REJECTED。

## 1. 帧格式

`SOF(0xA5) | VER(0x02) | MSG_ID(1B) | LEN(1B) | PAYLOAD(0..32B) | CRC16_IBM_LE(2B)`

- **CRC-16/IBM**：初值 `0xFFFF`，多项式 `0xA001`（反转），覆盖 `VER` 至 `PAYLOAD` 末尾。

## 2. 报文定义

| MSG_ID | 方向 | 长度 | 小端格式 | 字段说明 |
| --- | --- | --- | --- | --- |
| `0x01` | Jetson → STM32 | 9 B | `<HBhhh` | `seq`, `mode(0=DISABLE,1=ENABLE,2=ESTOP)`, `vx_mmps`, `vy_mmps`, `wz_mradps` |
| `0x02` | Jetson → STM32 | 9 B | `<IBhH` | `req_id`, `action(0=STOP,1=OPEN,2=CLOSE,3=RESET)`, `target_01deg`, `timeout_ms` |
| `0x10` | STM32 → Jetson | 28 B | `<IiihhhhhHhBB` | `stamp_ms`, `odom_x_mm`, `odom_y_mm`, `yaw_mrad`, `vx_mmps`, `vy_mmps`, `wz_mradps`, `gyro_z_mradps`, `battery_mv`, `gripper_pos_01deg`, `flags`, `gripper_state` |
| `0x11` | STM32 → Jetson | 7 B | `<IBh` | `req_id`, `status(0=IDLE,1=MOVING,2=REACHED,3=STALLED,4=TIMEOUT,5=REJECTED)`, `gripper_pos_01deg` |

`0x10` 状态位 `flags` 定义：`bit0 = ENABLED`、`bit1 = WATCHDOG_LATCHED`、`bit2 = IMU_READY`、`bit3 = MOTOR_FAULT`；IMU 就绪时 `gyro_z_mradps` 上报经零偏校准与死区滤波后的角速度。

本次连接收到有效 `0x10` 后驱动才报告 `link_online`。串口断开、连续 250 ms 没有有效遥测、**`stamp_ms` 回退超过 50 ms 或倒退至零（正常 32 位回绕除外）**或 **`stamp_ms` 连续超过 250 ms 无递增（时间戳冻结）**时判定离线，清除在途夹爪事务和旧速度并发送 `Disable`，已急停时保持主动刹车。小幅乱序帧不刷新在线时间。重启后收到新周期递增帧才恢复。夹爪回执不延长在线时间，且活跃 `0x02` 事务期间忽略 `0x10` 中滞后的 `gripper_state`。IMU 未就绪时清除就绪标志，底盘改用轮速积分，驱动暂停发布 IMU 消息。

同一夹爪请求在首次执行后 200 ms 内重传，且编号、动作、目标角和有效超时相同，STM32 只补发当前回执，不重启动作和计时。

## 3. Golden Hex Vectors

- `0x01`: `A50201090100012C016AFFDC05DB01`
- `0x02`: `A50202092A000000020CFEDC052290`
- `0x10`: `A502101C39300000DC05000012FDFFFF460CFA009CFFF401EF01C05D0CFE07025CCC`
- `0x11`: `A50211072A000000020CFEFEF9`
