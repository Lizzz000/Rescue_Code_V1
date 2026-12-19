# 录制端宿主机回归测试

本目录包含两个不依赖 ROS、GStreamer、FFmpeg 或相机的纯 C++17 宿主机测试：

- `test_control_requests.cpp`：直接编译生产 `control_requests.hpp`，验证 `RecordConsole::start()` / `stop()` 在多页面请求、旧请求乱序、幂等重试与无符号代次溢出下的行为。
- `test_stream_protocol.cpp`：直接编译生产 `stream_protocol.cpp`，验证推流协议帧解析、边界与异常输入处理。

从仓库根目录执行：

```sh
cmake -S Jetson/src/omni_recorder/test/host -B /tmp/gc-record-control-tests
cmake --build /tmp/gc-record-control-tests
ctest --test-dir /tmp/gc-record-control-tests --output-on-failure
```

也可直接通过 `python tools/run_host_tests.py` 一并运行。
