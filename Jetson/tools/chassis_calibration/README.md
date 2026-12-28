# 三轮实车标定

在水平、有自然纹理、无物块和行人的空地运行。让车辆保持静止完成上电零偏采样，确认轮序和驱动方向正确，停用自动任务及控制台。**运行第二条命令会让车辆移动**，请留足四周空间并准备好实车急停。

先用实测值填写 `robot.yaml` 的 `shared.image` 和 `camera.projection`。投影采用与任务相同的针孔模型，相机朝前且只考虑俯角。相机高度、畸变或俯角有误会直接影响轮径和旋臂的尺度，独立复测也无法排除共同的尺度偏差。若输入为未矫正原图，可在 camera.projection.distortion 填写 OpenCV 顺序的 4、5 或 8 个畸变系数用于标定，已矫正图像留空。实车可用地面已知距离核对投影。

在已构建并加载 ROS 2 工作区、安装 Python 版 OpenCV、NumPy 和 PyYAML 的 Jetson 上，从仓库根目录在两个终端依次运行。若使用自定义配置，启动时传 `config:=绝对路径`，标定时传同一文件的 `--config 绝对路径`。

```bash
ros2 launch omni_system bringup.launch.py profile:=calibration
python3 Jetson/tools/chassis_calibration/calibrate.py --output chassis_calibration.h
```

工具先禁用底盘，采集静止数据，再申请遥控模式。各动作持续约 0.95 秒，依次执行前后、左右各约 13 cm、正反转各约 26°，最后用两段额外的斜向带转动动作复测。累计轮角来自 `/joint_states`，转角由 `/chassis/telemetry` 的陀螺积分，地面位移用相机光流估计。结束或 Ctrl-C 时发送零速度并请求禁用。

默认订阅 `/detect_node/calibration_gray`。视觉节点按原算法先将宽高各缩小一半，再转成灰度图。使用旧版视觉节点时，给标定脚本加上 `--image-topic /detect_node/image_raw`，脚本会在本地完成相同处理。

每轮拟合 `Δφ = (cos θ · Δx + sin θ · Δy + L · Δyaw) / r`，其中 Δx、Δy 为逐帧累加的车体系位移。后、右前、左前轮各输出有效半径 mm、驱动方向角 °、等效旋臂 mm。拟合和复测的每段误差初限为每轴 6 mm、转角 0.025 rad，待实车核验。若出现打滑、纹理不足、时间戳断档或复测失败，请排查原因后重测。失败不会刷新已有输出文件。

复测验证的是新参数对独立数据的预测。检查本次输出后，用它替换 `STM32/Core/Control/chassis_calibration.h`，重新编译、烧录并在场地上复核实际直行和转向。脚本不写板端参数，也不会自动烧录。
