# 安全区测试（test/field）

核心测试直接驱动使用 OpenCV 的 `FieldLocator::update`，无需 ROS/TensorRT。CUDA 对照测试另需 CUDA 工具链与兼容 GPU。
编译需要 C++17；从生产 YAML 生成参数头需要 Python 3，PyYAML 可选。`corners` 模式只需要 C++ 编译器。

每帧可以分别提交整区、左半区和右半区。整区使用紫框和地面内沿，半区以可见的三侧围边及黑带中线闭合。测试检查缺失区域的角点数组为空、半区和分界线端点一致，以及上一帧整区不会填补当前缺失的区域。实拍半区用同一张带标注照片裁切，便于核对两侧识别与中线误差。

| 测试 | 内容 | 退出码 |
| --- | --- | --- |
| `test_field_matrix` | 单帧矩阵：干扰/视角/成像/物块网格/负例；每帧按中线可见性标为可判/边界/不可判 | 0 通过，1 有失败 |
| `test_field_sequence` | 序列：静止抖动与翻转、单/双帧干扰后恢复、自动曝光爬坡与跳变 | 0/1 |
| `test_field_replay` | 实拍回放：`data/<clip>/labels.yaml`，格式见 `data/README.md` | 无数据返回 77（跳过） |
| `test_field_colour` | 红/蓝分类、Lab 复用与逐像素判据一致，覆盖非连续 ROI 和向量尾部 | 0/1 |
| `test_corner_order` | 角点排列、窄长倾斜、透视和连续微扰 | 0/1 |
| `test_field_centers` | 半区真值与生产投影中心计算一致 | 0/1 |
| `test_field_truth` | 整侧出画、单角出画、贴线物块和完全遮挡的真值分类 | 0/1 |
| `test_field_split` | 高光、单侧贴线物块、不同内部颜色和遮挡负例的黑带识别 | 0/1 |
| `test_field_geometry` | 内沿独立采样、近边物理约束、背景粘连、不同输入尺寸及几何负例 | 0/1 |
| `test_field_regions` | 红蓝场地双向斜视接近、反色排除、首次搜索状态、远边与半区中心、单边裁切、遮挡与实拍裁切 | 0/1 |
| `test_field_cuda` | 红蓝掩膜、非连续 ROI、形态学边界、整区与半区几何在 CPU 和 CUDA 上逐项一致 | 0/1 |

## 运行

```bash
./run.sh                    # 全部；或 ./run.sh matrix --report [--filter 物块]
```

Windows：`.\run.ps1 matrix --report`；可用 `--case-index 0` 单独运行基线，避免终端中文参数编码差异。
筛选没有匹配任何场景时返回 2，不视为通过。
CMake 独立构建：`cmake -S . -B build && cmake --build build && ctest --test-dir build`。
板端 colcon：`colcon test --packages-select omni_perception`（`BUILD_TESTING` 下由 `omni_perception` 登记）。

只构建 CUDA 对照测试时，在 `Jetson/` 下执行以下命令（`87` 对应 Orin，其他 GPU 改为对应架构值）：

```bash
cmake -S src/omni_perception/test/field -B build/field-cuda -DFIELD_TEST_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=87
cmake --build build/field-cuda --target test_field_cuda
build/field-cuda/test_field_cuda --benchmark
```

## 离线平移裁切脚本

`simulate_translation.py` 用针孔相机沿地面平移（4 直向 + 4 斜向），基于标准外框 660 × 360 mm、内框 600 × 300 mm、紫围栏高 20 mm 与中央黑带 300 × 20 × 20 mm 离线生成裁切评估样本。需要 Python、OpenCV 和 NumPy：

```bash
python3 simulate_translation.py --output /tmp/field-crop
python3 simulate_translation.py --missing-fraction 0.20
python3 simulate_translation.py --planar --missing-fraction 0.20
```

## 口径

- 算法参数（N、滤波系数、`field_max_fps`）由 `field_config.py` 从 `robot.yaml`/`robot_advanced.yaml` 生成，不写死；测试常量与阈值全部在 `scene_params.hpp`。
- 实物黑带宽度配置为 `vision.field.black_width_m: 0.020`（20 mm）；合成场景采用相同实测宽度，贴线物块位置按带宽和物块半宽计算。
- 中线可判性：有/无中线两次渲染差分得到可见中线像素，与干净场景比较按米均匀采样计可见比例；不可判的帧必须输出无效。
- 外框准确度：算法四条边在画内的采样点到真值内沿线的平均距离；画外角点不计。
- 整条内沿完全出画时属于几何不完整，不能提交外框；只有单个角点出画而四条边仍可见时不作此降级。
- 半区中心按黑带中线划分，以对角线交点计算。矩阵对有效帧的左右中心平均误差执行 4 像素门槛。
- 计时只做本机相对比较：设 `FIELD_TIMING_REFERENCE_MS=<同机基线中位数>` 时检查不超过 1.2 倍；绝对值需在板端实测。
- 生成器 `../host/field_scene.hpp` 的角点真值由 Jetson 端维护；本目录的内沿真值在 `visibility.hpp` 独立计算。
