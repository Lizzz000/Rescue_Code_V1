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
ros2 launch omni_bringup bringup.launch.py profile:=autonomy use_composable:=true serial_device:=/dev/ttyUSB0 baudrate:=921600
```

## 4. 关键校准项

- **相机与场地 Lab 阈值**：在 [robot_advanced.yaml](../Jetson/src/omni_bringup/config/robot_advanced.yaml) 调整 `vision.field` 中的 `purple_hue_range_deg` 与 `red_hue_range_deg`。
- **对位目标像素**：调整 `mission.whole_target_x`、`mission.whole_target_y` 与 `mission.cargo_target_x`、`mission.cargo_target_y`。
