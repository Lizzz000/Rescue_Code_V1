# STM32 串口通信协议 v2（三轮全向）

USB 转串口使用 **`921600 bps, 8N1`**。Jetson 默认连接 CDC-ACM 设备 `/dev/ttyACM0`。使用 CH340、CP2102N 或 FT232 时按实际设备设置 `serial.device`，可参考 [udev 规则](../Jetson/src/omni_control/udev/99-omni-chassis.rules)。Linux POSIX 串口端禁用 `HUPCL`，驱动支持时开启 `ASYNC_LOW_LATENCY`。FTDI 的 `latency_timer` 由规则设为 `1`。
C99 帧和协议定义见 [serial_frame.h](../STM32/Core/Communication/serial_frame.h) 和 [chassis_protocol.h](../STM32/Core/Communication/chassis_protocol.h)。控制接口与实现见 [chassis_core.h](../STM32/Core/Control/chassis_core.h) 和 [chassis_core.c](../STM32/Core/Control/chassis_core.c)。

[C 板电机固件](../STM32/Core/Task/chassis_task.c) 通过 USART1 收发。0x10 每 10 ms 发送，电机故障发生时提前上报。车体速度由三轮反馈计算，航向由 BMI088 与平面 ESKF 估计，电池电压由 C 板 ADC3_IN8 采样上报。夹爪测量字段为 0，0x02 请求以 0x11 返回 REJECTED。

## 1. 帧格式

`SOF(0xA5) | VER(0x02) | MSG_ID(1B) | LEN(1B) | PAYLOAD(0..32B) | CRC16_IBM_LE(2B)`

- **CRC-16/IBM**：初值 `0xFFFF`，多项式 `0xA001`（反转），覆盖 `VER` 至 `PAYLOAD` 末尾。

## 2. 报文定义

| MSG_ID | 方向 | 长度 | 小端格式 | 字段说明 |
| --- | --- | --- | --- | --- |
| `0x01` | Jetson → STM32 | 9 B | `<HBhhh` | `seq`, `mode(0=DISABLE,1=ENABLE,2=ESTOP)`, `vx_mmps`, `vy_mmps`, `wz_mradps` |
| `0x02` | Jetson → STM32 | 9 B | `<IBhH` | `req_id`, `action(0=STOP,1=OPEN,2=CLOSE,3=RESET)`, `target_01deg`, `timeout_ms` |
| `0x10` | STM32 → Jetson | 28 B | `<IiihhhhhHhBB` | `stamp_ms`, `odom_x_mm`, `odom_y_mm`, `yaw_mrad`, `vx_mmps`, `vy_mmps`, `wz_mradps`, `gyro_z_mradps`, `battery_mv`, `gripper_pos_01deg`, `flags`, `gripper_state` |
| `0x12` | STM32 → Jetson | 30 B | `<IH6i` | `stamp_ms`、最后收到的速度帧 `seq`、三轮累计角 mrad、三轮角速度 mrad/s |
| `0x11` | STM32 → Jetson | 7 B | `<IBh` | `req_id`, `status(0=IDLE,1=MOVING,2=REACHED,3=STALLED,4=TIMEOUT,5=REJECTED)`, `gripper_pos_01deg` |

`0x10` 状态位 `flags` 定义：`bit0 = ENABLED`、`bit1 = WATCHDOG_LATCHED`、`bit2 = IMU_READY`、`bit3 = MOTOR_FAULT`；IMU 就绪时 `gyro_z_mradps` 上报扣除启动零偏和静止期间估计的残余偏置后的竖直轴角速度。`yaw_mrad` 是融合后的相对航向。两者仅在生成遥测时取整，`wz_mradps` 仍为三轮正解角速度。

轮序为后、右前、左前。C 板按固件设置的 `2 × PMAX` 周期解绕位置，将三轮对齐到共同 CAN 采样时刻。累计角来自实测位置增量，角速度来自电调速度反馈。即使处于静止或失能状态，也上报实测轮角和原码换算的轮速。断档期间的位移不外推。反馈有效时先发 `0x12` 再发同时间戳的 `0x10`。Jetson 仅发布配对成功的 /joint_states，ChassisTelemetry.wheels_valid 标记本周期数据可用，command_seq 是收帧序号，不表示电机已到达目标。轮帧不单独续期。

本次连接收到有效 `0x10` 后驱动才报告 `link_online`。串口断开、连续 250 ms 没有有效遥测、**`stamp_ms` 回退超过 50 ms 或倒退至零（正常 32 位回绕除外）**或 **`stamp_ms` 连续超过 250 ms 无递增（时间戳冻结）**时判定离线，清除在途夹爪事务和旧速度并发送 `Disable`，已急停时保持主动刹车。小幅乱序帧不刷新在线时间。重启后收到新周期递增帧才恢复。夹爪回执不延长在线时间，且活跃 `0x02` 事务期间忽略 `0x10` 中滞后的 `gripper_state`。IMU 未就绪时清除就绪标志，底盘停止使能并冻结航向，驱动暂停发布 IMU 消息。

同一夹爪请求在首次执行后 200 ms 内重传，且编号、动作、目标角和有效超时相同，STM32 只补发当前回执，不重启动作和计时。

主动制动 `ESTOP` 后，C 板忽略直接跟随的 `ENABLE`，保持零速制动。恢复驱动前必须先发送 `DISABLE`。看门狗已锁存时仍需连续三帧 `DISABLE`。Jetson 的 `clear_estop` 切回禁用模式，即便随后立即切换到遥控，发送端也会先连续发三帧失能指令。

Jetson 底盘节点激活、驱动失能或解除急停后，需收到对应失能序号的近期配对反馈。三轮绝对速度均低于 0.25 rad/s 且竖直角速度绝对值低于 0.08 rad/s，连续保持 150 ms 后才接收新的速度指令。这段时间内的速度不排队。仅选择模式不会使能轮组。该检查防止失能回转期间再次驱动，无法消除回转本身。

## 3. Golden Hex Vectors

- `0x01`: `A50201090100012C016AFFDC05DB01`
- `0x02`: `A50202092A000000020CFEDC052290`
- `0x10`: `A502101C39300000DC05000012FDFFFF460CFA009CFFF401EF01C05D0CFE07025CCC`
- `0x12`: `A502121E39300000FFFF18FCFFFFB80B0000F401000090EEFEFF0000000039300000141F`
- `0x11`: `A50211072A000000020CFEFEF9`

## 4. 三电机调试采集

以下两帧仅在 USART6 单向调试口发送，沿用 v2 帧头和 CRC。USART1 收发接口不变。正常每 10 ms 依次发送 `0x12 / 0x10 / 0x13 / 0x14`，四帧的 `stamp_ms` 相同。除 `0x10` 外另三帧的 `seq` 相同。调试口拥塞、轮反馈缺失或故障时可能缺组，禁止把上次的数值配到新组。

| 消息 | 载荷 | 内容 |
| --- | --- | --- |
| `0x13` | 32 B | 小端 `<IHBB` 依次是板端毫秒、速度帧序号、当前模式、量程与诊断版本标记。低 7 位为 CAN ID，高位为 1 表示 MIT。其后按 CAN 1、2、3 各 8 B |
| `0x14` | 30 B | 小端 `<IH3h3h3f` 依次是板端毫秒、序号、三轮下发速度设定值（2 mrad/s 每码）、三轮 MIT 前馈力矩 `tor_set`（0.00001 N·m 每码）、本组指定电机的 PMAX、VMAX、TMAX（IEEE 754 单精度） |

旧记录中 `0x13` 标记高位为 0，`0x14` 的后三个有符号 16 位整数是旧速度控制的轮角修正（0.001 rad/s 每码）。新旧语义仅限调试口。即使合并了不同版本的日志，也要分段解码。

每轮 8 B 的前六字节保留达妙反馈原始格式。第 1 字节高四位是状态、低四位是 CAN ID。第 2–3 字节是大端 16 位 `p_int`。第 4–6 字节按大端拼接，高 12 位为 `v_int`，低 12 位为 `t_int`。第 7 字节为 CAN 反馈年龄（ms，255 表示无效），第 8 字节为接收计数低八位。采样时刻按 `stamp_ms − age_ms` 取 32 位模。下发速度反映控制器设定值，不表示电调已执行。

量程每次成功入队后轮换一台，单位依次为 rad、rad/s、N·m。换算公式为 `(2 × code / max_code − 1) × 对应量程`，位置的 max_code 为 65535，速度与转矩为 4095。位置按 `2 × PMAX` 解绕，相当于 65535 个码间距，65534 到 1 是正向两个间距。路线 A 上报固件设置的 `12.5 / 40 / 1`，不能代替电调参数读回。旧记录可能包含各轮不同的 TMAX，量程不全时保留原码，缺失的物理量留空。

原始值和设定值按物理 CAN 1 后、2 左前、3 右前排列，保留电机正负号。`0x12` 采用底盘逻辑顺序，依次为 −CAN 1、−CAN 3、−CAN 2。使用[采集工具](../tools/README.md#三轮原始反馈)时不要再次反转同一字段。
