# Rescue_omni STM32 电机层（大疆 C 板 + CAN1 + 达妙 DM-H3510）

C 板通过 USART1 接收 Jetson 串口 v2 帧，用三轮逆解驱动 CAN1 电机。三轮反馈用于平移和轮速推算角速度，BMI088 用于航向估计和角速度闭环。夹爪命令返回 REJECTED，不能单靠这版固件完成自动抓放。

## 1. 工程结构

```text
STM32/
├── Core/
│   ├── Algorithm/      # 四元数姿态解算、陀螺仪零偏计算、航向 ESKF
│   ├── Bsp/            # CAN、USART、ADC、DWT、加热 PWM、LED 和硬件接口
│   ├── Communication/  # 串口帧、底盘协议
│   ├── Control/        # 三轮运动学、分轮标定、电机控制
│   ├── Devices/        # BMI088 和 DM-H3510 驱动
│   ├── Inc/            # 主程序、外设初始化及中断头文件
│   ├── Src/            # main、外设初始化、中断、系统支持
│   └── Task/           # 底盘任务、电机配置和联锁
├── Startup/            # STM32F407 启动汇编
├── Drivers/            # CMSIS 和 HAL
├── cmake/                    # arm-none-eabi-gcc 工具链
├── CMakeLists.txt
├── CMakePresets.json
└── STM32F407IGHx_FLASH.ld
```

在 CLion 中打开 STM32 目录，使用 Debug 和 F407-DAPLink。运行前自动编译 rescue_omni_stm32，随后通过 SWD（480 kHz）下载。默认未接 NRST，使用系统软件复位。

## 2. 电机 ID 映射（`CAN1`: `PD0/PD1`, `1 Mbps`）

| 驱动枚举与轮位别名 | 物理位置 | `CAN_ID` | `MST_ID` | 运行模式 | 默认映射极值（`PMAX / VMAX / TMAX`） |
| :---: | :---: | :---: | :---: | :---: | :---: |
| `Motor1` (`MOTOR_REAR`) | 后轮 | `0x01` | `0x11` | `MIT (1)` | `12.5 rad / 40.0 rad/s / 1.0 N·m` |
| `Motor3` (`MOTOR_FRONT_RIGHT`) | 右前轮 | `0x03` | `0x13` | `MIT (1)` | `12.5 rad / 40.0 rad/s / 1.0 N·m` |
| `Motor2` (`MOTOR_FRONT_LEFT`) | 左前轮 | `0x02` | `0x12` | `MIT (1)` | `12.5 rad / 40.0 rad/s / 1.0 N·m` |

**首次使用路线 A 前，先在电调端核对并保存上表中的 CMODE、ESC_ID、MST_ID 和三个量程，逐台读回。** 旧速度固件启动时会把 CMODE 改回 3，早期右前轮 TMAX 为 2 N·m。路线 A 按统一 TMAX 为 1 N·m 编解码。若右前轮仍为 2，同一非零转矩码在电调侧对应约两倍的前馈力矩。新固件不在上电时改写、读回或保存电调寄存器。调试口上报固件使用的量程，不能据此确认电调 Flash。

三台电机使用 1 Mbps 经典 CAN 和指令应答反馈，关闭周期主动上报。只接收表内反馈 ID 并校验帧内电机编号。反馈 ID 不共享。总线物理断开时，电机侧超时停机需独立验证。

### 路线 A 的控制与反馈

- 保留 1 kHz 裸机主循环，100 Hz 发送 MIT。逻辑轮序为后、右前、左前，对应 CAN 1、3、2，收发方向均为 −1。MIT 的位置、Kp 为零，Kd 依次为 0.22、0.27、0.22。启用后等待三台电机的新反馈，未收到全部确认以及主动制动时，仅发送零速阻尼。沿用首次使能的 30 ms 确认期限，超时后退出驱动，防止迟到的反馈启动旧目标。
- 平移速度由 Jetson 规划。C 板用等比例限幅后的平移目标按实际发送间隔差分。历史有效且间隔在 (0, 50] ms 内才计算惯性前馈，合加速度限于 0.75 m/s²，等效质量为 1.8 kg。按三轮切向力合力通过车心来分配力矩。平移时另加平滑摩擦项，系数依次为 0、0.015、0.015 N·m。电机轴总前馈限制为 ±0.05 N·m。
- 平移直接切到使能零速时，首拍可能含减速惯性项，后续零速前馈为零。主动制动和未确认使能时前馈立即为零。速度目标不再经过第二次低通或轮速斜率限制。
- 名义轮心半径 115 mm、轮半径 35 mm、等效旋臂 100.4 mm。各轮轮缘速度上限为 `min(VMAX × r, 800 + 3.5 × L)`，当前为 1151.4 mm/s。任一轮超限时三轮等比例缩放。
- 参考 [gc-rescue-combined 的编码器里程计](https://github.com/Lizzz000/gc-rescue-combined/blob/8e5d87fac63da50757ea5a7c3ee0a5ff62c67d8d/STM32/project/Core/Control/Chassis/chassis_odometry.c)，按 `2 × PMAX` 解绕位置码，插值到三轮共同覆盖的 CAN 时刻。编码器只用于轮角和结合 IMU 航向的 SE(2) 里程计。首帧、断档和不可信跳变重建基准。轮速由电调原码解码，静止时仍可见量化噪声。
- 三个发送邮箱全部空闲才提交一批。邮箱不足时跳过，连续忙满 250 ms 置 MOTOR_FAULT 并失能。退出驱动时撤销未发旧帧。任一电机超过 30 ms 无反馈、回报错误码或运行中丢失使能，仍会停止驱动。失能后每 10 ms 查询反馈，对仍回报使能的电机每 50 ms 重发一次失能。每轮独立计时，失能确认超过 30 ms 不单独触发故障。

## 3. 串口与电机联调

工程的 `rescue_omni_stm32.ioc` 记录了实际串口引脚和方向。收发、镜像和中断由 `Core/Bsp/bsp_usart.c` 与 `Core/Src` 自行实现。使用 CubeMX 生成代码时须保留这些入口，避免重复初始化或重复定义中断。

四针 USART1 使用 PA9 TX、PB7 RX 和 GND，串口收发交叉连接，921600 8N1。Jetson 默认设备为 `/dev/ttyACM0`。命令、遥测、CRC 和单位详见[串口 v2](../docs/serial_protocol_v2.md)。CAN1 使用 PD1 TX 和 PD0 RX。

- TIM3 每毫秒设置一次待处理标志。主循环空闲时执行 `__WFI()`，醒来后只处理最新一拍，按顺序解析 CAN 快照、推进 ADC、执行底盘控制、推进调试镜像并喂狗。CAN1_RX0 将带接收时间戳的原始帧写入双缓冲。主循环切换缓冲区后独立解码，溢出时整批丢弃并将三轮标记为离线。BMI088 以序列号保护中断发布的快照。
- USART1 由手写 BSP 独占 DMA2 的通道 4，Stream 2 循环接收 256 字节，Stream 7 发送。空闲中断、半满和整圈中断配合主循环跟踪接收进度。环溢出或传输出错时，丢弃不完整数据，重置解析器并清零指令。抢占优先级依次为 CAN1_RX0 1、TIM3 2、EXTI9_5 3、USART1 和两个 DMA 流 4、USART6 5。
- 遥测 100 Hz。三针 USART6 的 PG14 TX 向 DAP-Link 单向镜像普通轮帧和遥测，默认在同一批次追加[电机诊断](../docs/serial_protocol_v2.md#4-三电机调试采集)。36 + 34 + 38 + 36 = 144 字节，分四段发送，每两拍最多 36 字节。调试口忙时跳过整组追加帧，主口 DMA 和 CAN 发送独立运行。配置 CMake 时设 `-DCHASSIS_MOTOR_DIAGNOSTICS=OFF` 可恢复纯镜像。
- ADC1 和 ADC3 并行采集内部参考与 PF10 分压，主循环按拍检查完成状态。每 64 组计算一次电压，每 100 ms 更新遥测字段。优先读取 `VREFINT_CAL`（`0x1FFF7A2A`），校准码缺失或超出合理范围时按 1210 mV 估算。上电未收齐样本、转换超时或数据异常时返回 0。

C 板水平安装，+Z 朝上。上电保持静止，陀螺仪连续采满 512 个静止样本才允许使能。左转时检查 gyro_z_rad_s 为正。掉线或样本过期时停止驱动。

偏航指令非零、已使能且 IMU 就绪时，沿用[原版的单边超速抑制](https://github.com/Lizzz000/gc-rescue-combined/blob/8e5d87fac63da50757ea5a7c3ee0a5ff62c67d8d/STM32/project/Core/Control/Chassis/chassis.c#L1286)。角速度低通时间常数 25 ms，超速死区 0.025 rad/s，增益 0.90，最大削减为 0.30 rad/s 与参考幅值 40% 的较小值。仅削减量按 1.6 rad/s² 平滑介入和释放。无超速且没有待释放的削减量时，直接跟随 Jetson 的角速度规划。换向时清除旧方向的削减量，纯平移、零命令、IMU 未就绪、失能、急停和看门狗超时均清空滤波及削减量。三轮仍按原比例限幅。

[chassis_task.c](Core/Task/chassis_task.c) 中的 `wheel_drive` 按后、右前、左前映射到电机。三轮符号均为 −1，发送和反馈共用。烧录后先将轮子架空，逐项核对下表，保持其他两个速度分量为零。表内符号为 `0x12` 上报的逻辑轮速。运动学参数见 [chassis_calibration.h](Core/Control/chassis_calibration.h)，估算依据见[联合标定流程](../Jetson/tools/chassis_calibration/README.md)。

| 车体指令 | 后轮 | 右前轮 | 左前轮 |
| --- | --- | --- | --- |
| +vx | 0 | + | − |
| +vy | − | + | + |
| +wz | + | + | + |

核对主动急停时三轮目标为零、失能时退出 MIT 阻尼。主动急停后直接发送 Enable 不会解除制动，先发送 Disable。重新使能后，三轮都要收到本次使能后的有效确认，才允许下发非零速度。相邻有效速度命令间隔超过 250 ms 时，看门狗锁存。解除需要连续三帧 Disable。车轮静止时检查里程无持续漂移，手动拨动时核对遥测方向。未接夹爪时，自动任务的启动夹爪确认不会通过。

历史速度模式的架空和落地短测均观察到失能后约 0.1 s 的轮速变化。遥测 ENABLED 位清零也可能表示正在主动制动，不能代替电调状态和实际轮速检查。应分别核对零速保持、主动制动和失能后的轮速与陀螺仪，避免在回转期间重新使能。纯自转的修正限幅只影响使能阶段。

调试 IMU 时，若数据就绪中断停止，控制拍在样本过期（5 ms）后关断加热。芯片 ID 异常、测温失败、温度低于 −40 °C 或达到 50 °C 时，本次温控采样清空积分并关断加热。CPU 故障处理和 `Error_Handler` 入口直接清零 TIM10 的加热占空比。

上电等待和 BMI088 初始化结束后启动独立看门狗。每个控制拍完成后喂狗，按标称 LSI 频率计算的超时约为 200 ms。若调试器没有冻结 IWDG，长时间断点暂停也可能使单片机复位。串口指令超时仍由单独的 250 ms 软件看门狗处理。

### 航向估计与故障诊断

- 上电时加速度计先用 200 Hz、OSR4，陀螺仪保持 1 kHz。512 拍窗口要求三轴各自的峰值不超过 131 LSB、极差不超过 0.040 rad/s、均值绝对值不超过 0.010 rad/s。加速度模长与重力的偏差、窗口内模长极差都不得超过 0.50 m/s²。读数无效或运动会重启窗口。静止通过后，分拍恢复 800 Hz、Normal，核对寄存器并等待切换满 10 ms 才允许使能。带宽切换失败时保持失能，检查 SPI 后重新上电。
- 解算输出浮点相对航向与世界系竖直轴角速度。四元数航向与陀螺预测的最短弧偏差超过 5° 时暂用预测，累计连续异常达到 5 ms 后锁存失效，检查安装和传感器后重新上电。角速度绝对值超过 8 rad/s、无效步长或样本过期时禁止使能。恢复时保留最后有效航向，不补算丢失区间。
- 平面误差状态卡尔曼滤波器（ESKF）估计航向与残余角速度偏置。按 DWT 有效间隔预测，最多每 10 ms 使用一次四元数航向。同源六轴观测只修正航向，预测替代帧不参与观测。行驶时不把轮速当成航向基准。ESKF 航向观测残差超过 5° 时，当拍停止驱动并清空静止窗口。下一个有效的非预测样本按保留的航向重建相对基准，恢复跟踪后需新的使能指令才能驱动。滤波器内部状态非有限或协方差异常仍锁存故障。
- 接入电机后，零偏学习要求零运动指令、三轮均有新反馈且各轮速度绝对值不超过 0.06 rad/s（VMAX 为 40 rad/s 时约为 3 个速度码）、相邻有效观测间隔不超过 15 ms。竖直轴瞬时角速度绝对值达到 0.020 rad/s 或短时均方根超过 0.010 rad/s 时重新计时。均方值按 8 ms 时间常数滤波。连续静止 300 ms 后，用至少 100 ms 的时间加权均值修正零偏。融合时瞬时值和均值的绝对值均不得超过 0.010 rad/s。仅静止判定使用该滤波，运动中的陀螺仪反馈和航向积分保持原始时序。
- 缺少轮反馈时，只维持姿态估计和温控。ESKF 不进行单板静止零偏学习或偏置温度斜率补偿。
- 六轴系统没有绝对北向参考。无指令时的极慢外力转动可能与零偏难以区分。噪声参数和静止门限为初值，请在实车上记录冷启动、恒温后静置、原地正反转与急停时的航向。架空验证静止、慢转上电、IMU 断采失能、正常跨越 ±π，再进行地面低速联调。

### 官方资料

- [C 板 BMI088 引脚表，第 20 页](https://rm-static.djicdn.com/tem/35228/RoboMaster%20Development%20Board%20Type%20C%20User%20Manual.pdf#page=20)
- [Bosch BMI088 寄存器与量程](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf)

- [DJI C 板手册第 19 页](https://rm-static.djicdn.com/tem/35228/RoboMaster%20Development%20Board%20Type%20C%20User%20Manual.pdf#page=19)
- [达妙 DM-H3510 产品页](https://www.dmbot.cn/index.php?c=show&id=117)
- [达妙 DM-H3510 手册与配套资料](https://gitee.com/kit-miao/DM-H3510/tree/2daed704862721ee8980047e2487778b06783d61)
- [达妙 F4 控制例程](https://gitee.com/kit-miao/motor-control-routine/tree/aa4b7a18e814fe60c228d16c51cbdf57275a84b9)
- [RoboMaster C 板底盘例程，输入滤波与等比限幅](https://github.com/RoboMaster/Development-Board-C-Examples/blob/59d12b1adcd321dbf1f9e9166aef5eb95ab657bf/20.standard_robot/application/chassis_task.c)
- [达妙 F4 v1.1 例程](https://github.com/dmBots/motor-control-routine/blob/ae6c1031056908d3d8059f003bd015a9d6b21894/stm32%E4%BE%8B%E7%A8%8B/dm_ctrl%28f4%29%20v1.1%20%E8%A3%B8%E6%9C%BA/User/dm_motor_drv.c)
- [达妙 DMH3510 映射参数表](https://github.com/dmBots/motor-control-routine/blob/ae6c1031056908d3d8059f003bd015a9d6b21894/ROS1%20%E4%BE%8B%E7%A8%8B/u2can/src/dm_hw/src/damiao.cpp)

## 4. 编译与验证

```powershell
# 交叉编译 STM32 Debug / Release
Set-Location STM32
cmake --preset stm32-debug
cmake --build --preset stm32-debug
cmake --preset stm32-release
cmake --build --preset stm32-release

# 返回仓库根目录运行完整宿主机回归
Set-Location ..
python tools/run_host_tests.py
```

产物位于 `STM32/build/{debug,release}/rescue_omni_stm32.{elf,hex,bin}`。
