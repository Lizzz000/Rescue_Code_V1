# Rescue_omni — Jetson ROS 2 上位机工作区

## 功能包清单（`src/`）

| 包名 | 职责 |
| --- | --- |
| `omni_interfaces` | 统一消息、服务与共享纯 C++ 头文件（`common/`） |
| `omni_description` | 三轮 120° 全向 URDF/Xacro 模型与 TF 树 |
| `omni_driver` | `ChassisSession` + 3-DOF `VelocityArbiter`（矢量限幅与三轮逆解） |
| `omni_vision` | GStreamer NVMM 零拷贝采集 + TensorRT YOLO Seg + CUDA/OpenCV Lab 场地识别 |
| `omni_tracking` | OC-SORT 多目标跟踪与安全目标选择 |
| `omni_mission` | 12 状态全向自主搬运状态机（含 `RELOCALIZE_HOME` 漂移清零） |
| `omni_console` | 非抢串口 Web 控制台（`http://127.0.0.1:8092/`，支持 WASD+QE 与 MJPEG 预览） |
| `omni_recorder` | 独立相机录制与回放工具 |
| `omni_bringup` | 全量必选参数编译与 `observe / teleop / autonomy` 启动入口 |

## 宿主机无硬件校验

```bash
python tools/run_host_tests.py
python tools/serial_codec_cli.py self-test
```
