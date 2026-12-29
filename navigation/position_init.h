#ifndef _POSITION_INIT_H_
#define _POSITION_INIT_H_

#include <stdbool.h>

/**
 * @brief 位置传感器初始化（气压计 + GPS + EKF + 读取线程）
 */
void position_sensor_init(void);

/* 单位 m，气压高度以 101325 Pa 为基准。任一数据无效或过期时返回 false 并清零输出。 */
bool position_get_snapshot(float *north, float *east, float *alt);

#endif /* _POSITION_INIT_H_ */
