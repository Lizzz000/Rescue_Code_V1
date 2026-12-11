# STM32 串口通信协议 v2（三轮全向）

物理层：USB 转串口（CH340 / CP2102N / FT232），**`921600 bps, 8N1`**。
C99 权威定义见：[serial_frame.h](../STM32/Interface/serial_frame.h)、[chassis_protocol.h](../STM32/Interface/chassis_protocol.h)、[chassis_hal_hooks.h](../STM32/Interface/chassis_hal_hooks.h)。

## 1. 帧格式

`SOF(0xA5) | VER(0x02) | MSG_ID(1B) | LEN(1B) | PAYLOAD(0..32B) | CRC16_IBM_LE(2B)`

- **CRC-16/IBM**：初值 `0xFFFF`，多项式 `0xA001`（反转），覆盖 `VER` 至 `PAYLOAD` 末尾。

## 2. 报文定义

| MSG_ID | 方向 | 长度 | 小端格式 | 字段说明 |
| --- | --- | --- | --- | --- |
| `0x01` | Jetson → STM32 | 9 B | `<HBhhh` | `seq`, `mode(0=DISABLE,1=ENABLE,2=ESTOP)`, `vx_mmps`, `vy_mmps`, `wz_mradps` |
| `0x02` | Jetson → STM32 | 9 B | `<IBhH` | `req_id`, `action(0=STOP,1=OPEN,2=CLOSE,3=RESET)`, `target_01deg`, `timeout_ms` |
| `0x10` | STM32 → Jetson | 28 B | `<IiihhhhhhhBB` | `stamp_ms`, `odom_x_mm`, `odom_y_mm`, `yaw_mrad`, `vx_mmps`, `vy_mmps`, `wz_mradps`, `gyro_z_mradps`, `battery_mv`, `gripper_pos_01deg`, `flags`, `gripper_state` |
| `0x11` | STM32 → Jetson | 7 B | `<IBh` | `req_id`, `status(0=IDLE,1=MOVING,2=REACHED,3=STALLED,4=TIMEOUT,5=REJECTED)`, `gripper_pos_01deg` |

## 3. Golden Hex Vectors

- `0x01`: `A50201090100012C016AFFDC05DB01`
- `0x02`: `A50202092A000000020CFEDC052290`
- `0x10`: `A502101C39300000DC05000012FDFFFF460CFA009CFFF401EF01C05D0CFE07025CCC`
- `0x11`: `A50211072A000000020CFEFEF9`
