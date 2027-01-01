#include "walk_imu.h"
#include "imu.h"
#include "bsp_sbus.h"
#include <math.h>

static const float yaw_kp_m_per_deg = 0.004f; // 单侧步长修正（m/°）
static const float stick_deadband_deg = 3.0f;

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

static float walk_start_yaw_deg; // 起步时的 IMU 航向（度），本次行走中保持不变

// 算摇杆偏角（度）。以正前推或正后拉为 0°，机头左转为正，右转为负。
static float walk_stick_angle_deg(void)
{
    // CH1 左推读数减小，CH2 前推读数增大。
    const float left = SBUS_MID - g_sbus_channels[0];
    const float longitudinal = g_sbus_channels[1] - SBUS_MID;

    // 纵向取绝对值，正后拉也按 0° 算。
    const float angle = atan2f(left, fabsf(longitudinal)) / CHANGE_TO_RADIAN;

    // 小幅左右偏移按 0° 处理。此处只处理摇杆，IMU 仍会纠正机身偏差。
    return fabsf(angle) <= stick_deadband_deg ? 0.0f : angle;
}

// 算单侧步长修正量（m）。返回正值时机头左转，负值时右转。
float Walk_Yaw_Correction(GaitParam *params, Euler *euler, bool use_stick, float limit_m)
{
    // IMU 数据过期时两侧等步长，保留已记录的起步方向。
    if (!IMU_IsAttitudeFresh())
        return 0.0f;

    // 每次进入 Walk，只用第一次有效的 IMU 读数记录起步朝向。
    if (!params->yaw_reference_ready)
    {
        walk_start_yaw_deg = euler->Yaw;
        params->yaw_reference_ready = true;
    }

    // Crawl 锁定起步航向，Trot 叠加摇杆偏角。
    euler->Target_Yaw = walk_start_yaw_deg + (use_stick ? walk_stick_angle_deg() : 0.0f);

    // Target_Yaw 是目标，Yaw 是 IMU 实测。remainderf 取最短角差，例如 359° 到 1° 只差 +2°。
    const float error_deg = remainderf(euler->Target_Yaw - euler->Yaw, 360.0f);
    const float delta = yaw_kp_m_per_deg * error_deg;
    return fminf(limit_m, fmaxf(-limit_m, delta));
}
