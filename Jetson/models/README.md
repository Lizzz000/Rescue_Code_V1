# Jetson/models

请将用于 `omni_perception` 分割推理的 TensorRT 引擎文件放置于本目录：

- `seg.fp16.trt`（对应 [robot.yaml](../src/omni_system/config/robot.yaml) 中的 `vision.seg_model_path: models/seg.fp16.trt`）

若需从 ONNX 重新生成 FP16 引擎，可在 Jetson 板端编译后执行：

```bash
ros2 run omni_perception vision_engine_build --help
```
