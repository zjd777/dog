#ifndef WALK_IMU_H
#define WALK_IMU_H

#include "walk.h"

#ifdef __cplusplus
extern "C" {
#endif

// 使用当前控制拍已发布的姿态，不重新读取传感器。
float Roll_Level_Error_Deg(void);
float Walk_Roll_Transfer_N(float previous_n);
float Walk_Yaw_Correction(GaitParam *params, Euler *euler, bool use_stick, float limit_m);

#ifdef __cplusplus
}
#endif
#endif
