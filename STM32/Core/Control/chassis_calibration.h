#ifndef RESCUE_CHASSIS_CALIBRATION_H
#define RESCUE_CHASSIS_CALIBRATION_H

/* 逻辑顺序为后、右前、左前。每行是轮半径 mm、滚动方向角 °、等效旋臂 mm。
 * 失能手转测得三轮平均 L/r = 2.8683，按标称轮半径 35 mm 折算。 */
static const float chassis_calibration[3][3] = {
    {35.0f, -90.0f, 100.4f},
    {35.0f,  30.0f, 100.4f},
    {35.0f, 150.0f, 100.4f}
};

#endif
