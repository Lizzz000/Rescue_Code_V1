# Rescue_omni — Jetson ROS 2 Jazzy 上位机工作区

## 功能包清单（`src/`，5 个精简功能包）

| 包名 | 职责 |
| --- | --- |
| `omni_interfaces` | 统一消息、服务（含 `LifecycleSummary` / `LifecycleControl`）与纯 C++ / Jazzy Lifecycle 公共头文件（`common/`） |
| `omni_perception` | `DetectNode`（GStreamer NVMM + TensorRT YOLO Seg + CUDA/OpenCV 场地识别）与融合 `TargetTrackerNode`（OC-SORT 跟踪 + 安全目标选择，零跳转） |
| `omni_control` | `ChassisNode`（低延迟串口 v2 会话 + 2D S 曲线与防静摩擦 `VelocityArbiter`）与 `MissionNode`（50 Hz 14 状态全向自主搬运状态机，单通道 `/cmd_vel/autonomy`） |
| `omni_system` | 统一配置编译（含 `schema.json`、波特率/速度约束校验与出发区/安全区归一化）、参数化 URDF/Xacro、ROS 2 Jazzy `lifecycle_manager` 编排、Web 控制台（`http://127.0.0.1:8092/`，WASD+QE 与 JPEG 快照预览）与 `bringup.launch.py` |
| `omni_recorder` | 独立相机 MJPEG 推流与 PC 端 H.264 MP4 录制工具 |

模型目录位于 [`models/`](models/README.md)。

## 宿主机无硬件校验（仓库根目录执行）

```bash
python tools/run_host_tests.py
python tools/protocol/serial_codec_cli.py self-test
```
