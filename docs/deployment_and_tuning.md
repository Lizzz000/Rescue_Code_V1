# Rescue_omni 部署与调参指南

## 1. TensorRT 引擎准备

将训练导出的 FP16 引擎放到 [Jetson/Models/](../Jetson/Models/README.md) 下的 `seg.fp16.trt`（或使用 `ros2 run omni_vision vision_engine_build` 从 ONNX 构建）。

## 2. udev 固定串口别名

```bash
sudo cp Jetson/src/omni_driver/udev/99-omni-chassis.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

## 3. Jetson 端构建与启动

```bash
cd Jetson
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-skip omni_recorder --cmake-args -DBUILD_TESTING=ON -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc
source install/local_setup.bash

# 推荐使用 use_composable:=true 启用 vision/track/select/mission 单进程零拷贝通信
ros2 launch omni_bringup bringup.launch.py profile:=autonomy use_composable:=true serial_device:=/dev/ttyUSB0 baudrate:=921600 departure_zone:=left_red
```

`departure_zone` 可取 `left_red`、`right_red`、`left_blue`、`right_blue`。留空时使用 [robot.yaml](../Jetson/src/omni_bringup/config/robot.yaml) 的 `match.active_departure_zone`。所选出发区的 `use_blue_interior` 会覆盖 `detect_node` 的场地内部颜色。

没有下位机时，可以在 Jetson 上用虚拟串口把 15 个任务状态跑通：

```bash
cd Jetson
python3 tools/mock_stm32_chassis.py
# 终端会打印从设备路径，例如 /dev/pts/4
ros2 launch omni_bringup bringup.launch.py profile:=autonomy serial_device:=/dev/pts/4
```

然后打开 Web 控制台和 RViz。模拟器按 100 Hz 积分三轮全向里程计，250 ms 无速度指令会锁存看门狗，连续 3 帧 `DISABLE` 解锁；夹爪先回 `MOVING`，约 250 ms 后张开回 `REACHED`、闭合抓物回 `STALLED`。Windows 上没有 pty，用 `python tools/mock_stm32_chassis.py --self-test` 做内存环回。

## 4. 关键校准项

现场调参都在 `robot.yaml`。坐标以场地中心物块堆为原点，`+X` 向前、`+Y` 向左，`yaw_deg` 逆时针为正。可选途经点写成 `"x1,y1,yaw_deg1;x2,y2,yaw_deg2"`，直达时留空字符串，不要写空列表。

- **相机与场地 Lab 阈值**：在 [robot_advanced.yaml](../Jetson/src/omni_bringup/config/robot_advanced.yaml) 调整 `vision.field` 中的 `purple_hue_range_deg` 与 `red_hue_range_deg`。
- **物块对位**：调整 `control.cargo_target_xy` 与 `control.cargo_align_tol_xy`。
- **安全区视觉目标**：`drop.whole_target_xy` 对准整框 `whole_center`；`drop.left_half_target_xy` / `drop.right_half_target_xy` 只在该半区第一次投放前使用。
- **盲推与后退**：`drop.blind_push_speed_mps` 配 `drop.blind_push_duration_s`，放货后用 `drop.retreat_speed_mps` 与 `drop.retreat_duration_s`。这两段按时间走，不依赖里程计走满距离。后退后对准 `whole_center`，再用 `OdometryCalibrator` 清掉撞散和盲推积累的平移误差。`drop.realign_update_yaw` 为 false 时保留 IMU 航向。
- **夹爪 ROI**：把一块已知物块放进闭合的夹爪，看 `/detect_node/seg/detections` 的归一化框，把 `gripper.roi.xywh_norm` 收成爪膛窗口。`confirm_frames` 是闭爪后采样的新帧数，`min_pass_frames` 达到即可提前通过。蓝块只要碰到窗口边缘（交集占检测框 25% 以上）也会判失败。失败后的张开、后退和偏转在 `gripper.roi_fail_recovery`。
