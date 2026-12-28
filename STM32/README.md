# Rescue_omni STM32 电机层（大疆 C 板 + CAN1 + 达妙 DM-H3510）

C 板通过 USART1 接收 Jetson 串口 v2 帧，用三轮逆解驱动 CAN1 电机。三轮反馈用于平移和轮速推算角速度，BMI088 用于航向估计和角速度闭环。夹爪命令返回 REJECTED，不能单靠这版固件完成自动抓放。

## 1. 目录结构（与大疆官方 C 板例程一致）

```text
STM32/
├── Interface/                # C99 协议、三轮运动学、分轮标定与 BMI088 零偏解码
├── Inc/                      # main.h / can.h / tim.h / gpio.h / stm32f4xx_*
├── Src/                      # main.c / can.c / tim.c / gpio.c / stm32f4xx_*
├── Startup/                  # startup_stm32f407xx.s
├── Drivers/                  # 自包含 CMSIS + STM32F4xx_HAL_Driver (V1.28.3)
├── bsp/boards/               # struct_typedef.h / bsp_can / bsp_usart / bsp_adc / bsp_dwt / bsp_imu_pwm / bsp_led
├── components/devices/       # BMI088reg.h / BMI088driver.c/.h（SPI1 6 轴 + TIM10 40°C 恒温）
├── components/algorithm/     # quaternion_ins.c/.h（三轴零偏 + 重力门控四元数姿态解算）、heading_eskf.c/.h
├── application/              # chassis_task / detect_task / dm_motor_drv / dm_motor_ctrl
├── cmake/                    # arm-none-eabi-gcc 工具链
├── CMakeLists.txt
├── CMakePresets.json
└── STM32F407IGHx_FLASH.ld
```

## 2. 电机 ID 映射（`CAN1`: `PD0/PD1`, `1 Mbps`）

| 枚举 | 物理位置 | `CAN_ID` | `MST_ID` | 运行模式 | 默认映射极值（`PMAX / VMAX / TMAX`） |
| :---: | :---: | :---: | :---: | :---: | :---: |
| `Motor1` (`MOTOR_REAR`) | 后轮 | `0x01` | `0x11` | `spd_mode` | `12.5 rad / 280.0 rad/s / 1.0 N·m` |
| `Motor2` (`MOTOR_FRONT_RIGHT`) | 右前轮 | `0x02` | `0x12` | `spd_mode` | `12.5 rad / 280.0 rad/s / 1.0 N·m` |
| `Motor3` (`MOTOR_FRONT_LEFT`) | 左前轮 | `0x03` | `0x13` | `spd_mode` | `12.5 rad / 280.0 rad/s / 1.0 N·m` |

预先设置上述电机接收 ID 和 1 Mbps 经典 CAN。三台电机使用指令应答反馈，关闭周期主动上报。只接收表内反馈 ID 且检查数据内的电机编号，不接受共享的 0x00。CAN 物理断开时 C 板无法再下发制动帧，电机侧超时停机需单独验证。

- 上电自检后，经 0x7FF 逐项写入并读回电机 RAM 中的反馈 ID、速度模式（3）、TIMEOUT（寄存器值 2000）、KP_ASR（0.009）和 KI_ASR（0.002），再读取三项映射参数。实测三轮 VMAX 均为 40 rad/s，按各自读回值解码。配置失败保持失能并报告 MOTOR_FAULT。检查电机供电、ID 和固件后重新启动。
- 速度环参数来自三轮架空测试，落地带载前需重新验证。启动流程不会写电机 Flash。更改电机持久参数时请同步核对 `application/chassis_task.c` 内的启动值，避免上电后被 RAM 配置覆盖。
- 控制拍 1 kHz，三轮速度帧 500 Hz。速度模式使用 0x201、0x202、0x203，负载为小端 float32 的 rad/s。三个电机均确认使能后才发送非零速度。失能期间每 10 ms 发起一次反馈查询。
- 轮心安装半径 115 mm，名义轮半径 35 mm，按直驱计算。正方向为车头向前、左移和逆时针转动。轮速等比例限幅，轮缘速度上限为 1.2025 m/s，同时受电机 VMAX 约束。沿用 Jetson 的加速度规划，不在下位机叠加另一套速度斜坡。
- 超过 30 ms 无有效轮速反馈、驱动报警或总线发送失败时停止驱动。测量不全时暂停平移积分并清零上报速度。打滑时轮速里程仍可能偏大。

## 3. 串口与电机联调

四针 USART1 使用 PA9 TX、PB7 RX 和 GND，串口收发交叉连接，921600 8N1。Jetson 默认设备为 /dev/ttyACM0。命令、遥测、CRC 和单位详见[串口 v2](../docs/serial_protocol_v2.md)。TIM3 读取串口接收环并更新控制，USART1 中断收发，遥测 100 Hz。三针 USART6 的 PG14 TX 向 DAP-Link 单向镜像同速率的二进制帧，调试口忙时可丢帧。CAN1 使用 PD1 TX 和 PD0 RX。

C 板水平安装，+Z 朝上。上电保持静止，陀螺仪连续采满 512 个静止样本才允许使能。左转时检查 gyro_z_rad_s 为正。掉线或样本过期时停止驱动。角速度比例增益 CHASSIS_YAW_RATE_KP 初值 0.15，需从低速空载开始核验，再观察持物时的偏航、振荡和停止距离。

先将轮子架空，使用底盘调试入口逐项确认下表，保持其他两个速度分量为零。正负号指车轮对底盘产生的切向速度。若实际接线方向不同，在 chassis_task.c 的 wheel_sign 按轮修改，发送和反馈共用同一组符号。名义尺寸由 robot.yaml 和固件同步维护。分轮实测值只存入 [chassis_calibration.h](Interface/chassis_calibration.h)，见[联合标定流程](../Jetson/tools/chassis_calibration/README.md)。

| 车体指令 | 后轮 | 右前轮 | 左前轮 |
| --- | --- | --- | --- |
| +vx | 0 | + | − |
| +vy | − | + | + |
| +wz | + | + | + |

核对主动急停时三轮目标为零、失能时退出速度环。重新使能后，三轮都要收到本次使能后的有效确认，才允许下发非零速度。相邻有效速度命令间隔超过 250 ms 时，看门狗锁存。解除需要连续三帧 Disable。车轮静止时检查里程不增长，手动拨动时核对遥测方向。未接夹爪时，自动任务的启动夹爪确认不会通过。

调试 IMU 时，若数据就绪中断停止，TIM3 控制拍在样本过期（5 ms）后关断加热。温控采样时加速度计芯片 ID 校验失败或测温传输超时，也会关闭加热输出。

### 航向估计与故障诊断

- 上电时加速度计先用 200 Hz、OSR4，陀螺仪保持 1 kHz。512 拍窗口要求三轴各自的峰值不超过 131 LSB、极差不超过 0.040 rad/s、均值绝对值不超过 0.010 rad/s。加速度模长与重力的偏差、窗口内模长极差都不得超过 0.50 m/s²。读数无效或运动会重启窗口。静止通过后，分拍恢复 800 Hz、Normal，核对寄存器并等待切换满 10 ms 才允许使能。带宽切换失败时保持失能，检查 SPI 后重新上电。
- 解算输出浮点相对航向与世界系竖直轴角速度。四元数航向与陀螺预测的最短弧偏差超过 5° 时暂用预测，累计连续异常达到 5 ms 后锁存失效，检查安装和传感器后重新上电。角速度绝对值超过 8 rad/s、无效步长或样本过期时禁止使能。恢复时保留最后有效航向，不补算丢失区间。
- 平面误差状态卡尔曼滤波器（ESKF）估计航向与残余角速度偏置。按 DWT 有效间隔预测，最多每 10 ms 使用一次四元数航向。同源六轴观测只修正航向，预测替代帧不参与观测。接入电机后，要求零运动指令、健康且持续更新的三轮零速反馈以及低角速度维持 300 ms，再用至少 100 ms 的角速度均值修正偏置。行驶时不把轮速当成航向基准。
- 单板测试时，只有首轮电机配置全部超时、从未收到电机反馈、底盘禁用且无运动指令，才使用独立的 IMU 静止观测。电机故障标志保留。部分应答、装车后离线或急停均不允许进入此分支。
- 单板每 500 ms 检查一次三轴角速度。各轴峰值、均值绝对值、均方根上限分别为 0.035、0.003、0.009 rad/s。低通后的各轴加速度极差不得超过 0.45 m/s²，模长偏离重力不得超过 0.50 m/s²。通过检查后才用整窗竖直轴角速度均值校正偏置。缺采、预测帧和温度异常会中断窗口。航向保持连续。
- 单板以启动后首次有效温度为参考，按 0.5 s 时间常数滤波。温差达到 2 °C 后，静止观测才可更新偏置温度斜率。拒绝绝对值超过 0.0003 rad/s/°C 的斜率。运动时只沿用已有斜率补偿温度变化。学习值保存在 RAM，重启后重新估计。调试时可查看 `chassis_move.heading` 下的 `standalone_updates`、`bias_rad_s`、`filtered_temp_c` 和 `slope_rad_s_c`。测漂移期间避免暂停 CPU。
- 六轴系统没有绝对北向参考。无指令时的极慢外力转动可能与零偏难以区分。噪声参数和静止门限为初值，请在实车上记录冷启动、恒温后静置、原地正反转与急停时的航向。架空验证静止、慢转上电、IMU 断采失能、正常跨越 ±π，再进行地面低速联调。

### 官方资料

- [C 板 BMI088 引脚表，第 20 页](https://rm-static.djicdn.com/tem/35228/RoboMaster%20Development%20Board%20Type%20C%20User%20Manual.pdf#page=20)
- [Bosch BMI088 寄存器与量程](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf)

- [DJI C 板手册第 19 页](https://rm-static.djicdn.com/tem/35228/RoboMaster%20Development%20Board%20Type%20C%20User%20Manual.pdf#page=19)
- [达妙 DM-H3510 产品页](https://www.dmbot.cn/index.php?c=show&id=117)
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
