#include "walk_imu.h"
#include "imu.h"
#include <math.h>

static const float yaw_kp_m_per_deg = 0.004f; // 单侧步长修正（m/°）

// 正值表示右倾，静站和 Crawl 共用 ±0.5° 死区。姿态过期时两者各自平滑退回零。
float Roll_Level_Error_Deg(void)
{
    if (!IMU_IsAttitudeFresh())
        return 0.0f;
    const float roll = Euler_Angle.Roll;
    return copysignf(fmaxf(fabsf(roll) - 0.5f, 0.0f), roll);
}

// 返回低侧应增加的总载荷（N），正值向右。具体能转移多少由支撑腿分载决定。
float Walk_Roll_Transfer_N(float previous_n)
{
    const float limit_n = 2.0f; // 低侧合计最多增加 2 N
    const float roll = 0.5f * Roll_Level_Error_Deg(); // 死区外 0.5 N/°
    const float request = fmaxf(-limit_n, fminf(limit_n, roll));
    return previous_n + 0.05f * (request - previous_n);
}

// 算单侧步长修正量（m）。返回正值时机头左转，负值时右转。
float Walk_Yaw_Correction(GaitParam *params, Euler *euler, float limit_m)
{
    // IMU 数据过期时两侧等步长，保留上一次航向参考。
    if (!IMU_IsAttitudeFresh())
        return 0.0f;

    // 只在起步时锁定首次有效航向，行走中仅按 IMU 偏差纠正直线。
    if (!params->yaw_reference_ready)
    {
        euler->Target_Yaw = euler->Yaw;
        params->yaw_reference_ready = true;
    }

    // Target_Yaw 是目标，Yaw 是 IMU 实测。remainderf 取最短角差，例如 359° 到 1° 只差 +2°。
    const float error_deg = remainderf(euler->Target_Yaw - euler->Yaw, 360.0f);
    const float delta = yaw_kp_m_per_deg * error_deg;
    return fminf(limit_m, fmaxf(-limit_m, delta));
}
