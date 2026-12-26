#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 对齐大疆官方 chassis_task 架构：上电初始化与 1 kHz 控制节拍入口。 */
void chassis_task_init(void);
void chassis_task_tick(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_TASK_H */
