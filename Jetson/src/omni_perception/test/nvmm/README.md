# NVMM 像素入口与生命周期回归

只需 C++17 编译器和 CMake，Windows/Linux 均可运行，不需要 ROS、OpenCV 或 Jetson SDK。

```sh
cmake -S Jetson/src/omni_perception/test/nvmm -B /path/to/build/nvmm
cmake --build /path/to/build/nvmm
ctest --test-dir /path/to/build/nvmm --output-on-failure
```

测试直接调用采集路径使用的 `camera/gstreamer/nvmm_pixels.hpp`。桩仅提供 SDK
结构和 map/sync/unmap 调用结果，不重写生产校验。覆盖默认 I420、全范围 I420、BGRx，
拒绝 NV12/RGBA、损坏平面和尺寸，以及失败/异常路径的解除映射。
同一入口也测试 `camera/gstreamer/nvmm_replay.hpp` 的冻结图上传，覆盖 BGRx 像素顺序、带行填充的内存布局、设备同步失败和共享所有权。
`test_nvmm_lifetime` 将 `runtime/nvmm_lifetime.hpp` 与真实邮箱、阶段切换和工作线程组一起运行，
覆盖最后一个引用释放、待推理帧覆盖、重连等待，以及停机时的推理异常和线程回收。
系统内存色转和自定义管线的格式约束由 [GStreamer 主机回归](../gstreamer/test_capture_startup.cpp) 覆盖。
板端 GStreamer、NEON 色转和 CUDA 集成需要在 Jetson 验证。
