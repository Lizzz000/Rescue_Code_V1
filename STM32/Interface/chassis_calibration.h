#ifndef RESCUE_CHASSIS_CALIBRATION_H
#define RESCUE_CHASSIS_CALIBRATION_H

/* CAN ID 1/2/3 依次为后、右前、左前。每行是轮半径 mm、正切向相对 +X 的角度 °、轮心力臂 mm。 */
static const float chassis_calibration[3][3] = {
    {35.0f, -90.0f, 115.0f},
    {35.0f,  30.0f, 115.0f},
    {35.0f, 150.0f, 115.0f}
};

#endif
