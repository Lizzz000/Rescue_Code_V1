# 跟踪与选块宿主机测试

本目录测试直接编译生产 OC-SORT 跟踪层、值适配层及目标选择逻辑，不依赖 ROS 或硬件设备：

- OC-SORT 跟踪与适配层测试：依赖 Eigen 3.x 与 GoogleTest，覆盖关联、遮挡恢复以及 2^24、2^31、2^53 整数 ID 边界。
- `test_selector_host.cpp`：验证 `TargetSelector` 锁定策略、蓝块避让间隙、资格变化解锁与拥挤度评分。

```sh
cmake -S Jetson/src/omni_perception/test/tracking -B /tmp/track-tests -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/track-tests
ctest --test-dir /tmp/track-tests --output-on-failure
```

板端在 `BUILD_TESTING` 下由 `omni_perception` 登记同一组测试；宿主机也可直接运行 `python tools/run_host_tests.py`（可通过 `EIGEN3_INCLUDE_DIR` 指定 Eigen 路径）。
