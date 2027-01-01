#ifndef DOG_TURN_H
#define DOG_TURN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 两种主动转向暂不接入固件。
// 换步时调用，航向单位为度，左转为正。
float Walk_Turn_Target_Deg(float yaw_deg, bool starting, bool use_stick);

typedef struct
{
    uint8_t swing_mask; // 位序为右前、右后、左后、左前
    float step_m[4];
    float lift_m;
    float duration_s;
} PivotTurnPlan;

// 预留原地转向规划，方向 +1 左、-1 右、0 停。尚未接入遥控和步态执行。
PivotTurnPlan Pivot_Turn_Plan(int direction, bool second_pair);

#ifdef __cplusplus
}
#endif
#endif
