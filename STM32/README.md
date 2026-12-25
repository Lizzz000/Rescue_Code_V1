# Rescue_omni STM32 电机层（大疆 C 板 + CAN1 + 达妙 DM-H3510）

严格参考 **大疆 RoboMaster 开发板 C 型官方例程（`14.CAN`）** 的目录与 `CAN1` 架构，以及 **达妙官方 STM32 v1.1 裸机例程（`dm_ctrl(f4) v1.1` / `dm_ctrl(h7 fdcan) v1.1`）** 的驱动与控制接口，仅实现 **DM-H3510 纯电机层**（`Interface/` 保留给上位机契约，不作修改）。

## 1. 目录结构（与大疆官方 C 板例程一致）

```text
STM32/
├── Interface/                # [只读契约] 与 Jetson 对齐的 C99 协议头
├── Inc/                      # main.h / can.h / tim.h / gpio.h / stm32f4xx_*
├── Src/                      # main.c / can.c / tim.c / gpio.c / stm32f4xx_*
├── Startup/                  # startup_stm32f407xx.s
├── Drivers/                  # 自包含 CMSIS + STM32F4xx_HAL_Driver (V1.28.3)
├── bsp/boards/               # struct_typedef.h / bsp_can.h / bsp_can.c
├── application/              # dm_motor_drv.h/.c / dm_motor_ctrl.h/.c
├── cmake/                    # arm-none-eabi-gcc 工具链
├── CMakeLists.txt
├── CMakePresets.json
└── STM32F407IGHx_FLASH.ld
```

## 2. 电机 ID 映射（`CAN1`: `PD0/PD1`, `1 Mbps`）

| 枚举 | 物理位置 | `CAN_ID` | `MST_ID` | 默认模式 | 默认映射极值（`PMAX / VMAX / TMAX`） |
| :---: | :---: | :---: | :---: | :---: | :---: |
| `Motor1` (`MOTOR_REAR`) | 后轮 | `0x01` | `0x11` | `mit_mode` | `12.5 rad / 280.0 rad/s / 1.0 N·m` |
| `Motor2` (`MOTOR_FRONT_RIGHT`) | 右前轮 | `0x02` | `0x12` | `mit_mode` | `12.5 rad / 280.0 rad/s / 1.0 N·m` |
| `Motor3` (`MOTOR_FRONT_LEFT`) | 左前轮 | `0x03` | `0x13` | `mit_mode` | `12.5 rad / 280.0 rad/s / 1.0 N·m` |

- 同时兼容出厂默认 `MST_ID = 0x00`（按 `rx_data[0] & 0x0F` 回退匹配）。
- 完整支持达妙官方 4 种控制模式（`MIT 0x000` / `POS_VEL 0x100` / `SPD 0x200` / `PSI 0x300`）、使能/失能/零点/清错命令及 `0x7FF` 寄存器读写保存。
- `TIM3` 定时 `1 kHz` 调用 `dm_motor_timer_1khz_callback()`（→ `dm_motor_ctrl_send_all(&hcan1)`），上电默认零速目标，仅在 RAM 中切换 MIT 模式并读取 `PMAX / VMAX / TMAX / CTRL_MODE`（不在启动时调用 `save_motor_data` 擦写 Flash）。
- 相比达妙旧版 F4 例程修复了 3 处底层问题：
  1. `bsp_can.c` 使用局部 `uint32_t send_mail_box`（修复将 `CAN_TX_MAILBOX0` 强转为指针的 Bug）；
  2. `float_to_uint` / `uint_to_float` 增加 `NaN` 检查、区间钳位与四舍五入；
  3. `read_motor_data / write_motor_data / save_motor_data` 统一按 `id & 0xFF`、`((id >> 8) & 0x07)` 编码，并在 `can1_rx_callback` 中严格区分寄存器应答帧与常规反馈帧。

## 3. 编译与验证

```powershell
# 交叉编译 STM32 Debug / Release
Set-Location STM32
cmake --preset stm32-debug
cmake --build --preset stm32-debug
cmake --preset stm32-release
cmake --build --preset stm32-release

# 宿主机 C99 回归测试（仓库根目录）
python tools/run_host_tests.py
```

产物位于 `STM32/build/{debug,release}/rescue_omni_stm32.{elf,hex,bin}`。
