#ifndef RESCUE_MOTOR_CHASSIS_H
#define RESCUE_MOTOR_CHASSIS_H

#include <stdint.h>

void motor_chassis_init(void);
void motor_chassis_tick(uint32_t now_ms);

#endif
