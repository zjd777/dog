#include "turn.h"
#include "bsp_sbus.h"
#include <math.h>

// CH1 左推读数减小。偏离中心 320 启动，回到 200 以内释放。
static int turn_direction(int previous)
{
    const int left = SBUS_MID - g_sbus_channels[0];
    if (left >= SBUS_STICK_THRESHOLD)
        return 1;
    if (left <= -SBUS_STICK_THRESHOLD)
        return -1;
    return left * previous > 200 ? previous : 0;
}

float Walk_Turn_Target_Deg(float yaw_deg, bool starting, bool use_stick)
{
    static int direction;
    static float heading_deg;
    const int previous = starting ? 0 : direction;
    direction = use_stick ? turn_direction(previous) : 0;

    // 持杆时目标跟随机头，始终超前 2°，按 4 mm/° 得到单侧 8 mm 差动。
    if (direction)
        return remainderf(yaw_deg + direction * 2.0f, 360.0f);

    // 起步或松杆时锁定当前朝向，后续直行保持这个方向。
    if (starting || previous)
        heading_deg = yaw_deg;
    return heading_deg;
}

// 只在一组对角腿落稳后规划下一组。左右等量反向，纵向平均步长为零。
PivotTurnPlan Pivot_Turn_Plan(int direction, bool second_pair)
{
    if (!direction)
        return (PivotTurnPlan){0};

    const float right = direction * 0.020f;
    return (PivotTurnPlan){
        .swing_mask = second_pair ? 0x0A : 0x05,
        .step_m = {right, right, -right, -right},
        .lift_m = 0.025f,
        .duration_s = 0.600f,
    };
}
