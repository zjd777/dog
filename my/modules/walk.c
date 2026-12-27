/*
 * 工程文件说明（注释整理，不修改程序逻辑）
 * 文件：Corgi_for_ROBOCON/corgi/My/walk.c
 * 作用：四腿步态与方向修正。
 * 用途：管理摆动/支撑相、轨迹时序及方向/姿态修正；依赖原模型和实时反馈。
 * 主要符号（节选）：Pitch_Pos_Offest、Yaw_Pos_Crol、gait、Walk_Away、Set_Target_Yaw、Set_Walk_Dire、Set_Walk_Length。
 * 依赖：dog.h、walk.h、action.h、math.h、timer.h、delay_DWT.h、pos_ctrl.h 等（完整依赖见下方 include）。
 * 注意：仅统一编码并补注释，不修复原算法、通信、超时或安全联锁问题；移植前按当前硬件检查依赖。
 * 编码：UTF-8；原作者、版权声明和自动生成标记保留。
 */
/*
 * 文件：walk.c
 * 用途：行走步态与姿态修正。
 * 说明：生成四腿摆动相和支撑相轨迹，依据俯仰与偏航反馈修正足端和步长，并实现行走状态回调。
 */
#include "dog.h"
#include "walk.h"
#include "action.h"
#include "math.h"
// #include "timer.h"
#include "delay_DWT.h"
#include "pos_ctrl.h"
#include "imu.h"
#include "bsp_sbus.h"
// #include "A1_motor.h"
#include "pos_ctrl.h"

// 步长为前后端点的总距离，单位 m。
#define step_length_m 0.060f // 正常行走前后各 3 cm
#define step_height_m 0.015f // 正常抬脚高度
#define low_step_length_m 0.040f
#define low_step_height_m 0.005f
static const float rear_step_height_m = 0.030f; // 仅承重原地踏步的后腿步高（m）
static const float low_walk_center_x_m = -0.020f; // 低姿态行走和收步中心，髋轴后方 20 mm
static const float hold_s = LOAD_POSTURE_ACTIVE ? 0.20f : 0.10f; // 半周期首尾各一次承重转移或悬空保持（s）
// 已有 PD 静差承担四脚站立载荷，只补对角支撑时增加的部分（N）。
static const float front_support_z = -22.0f;
static const float rear_support_z = -31.0f;
static float swing_ground_x[4]; // 原地踏步从起摆实测 X 抬脚，落脚恢复期仍保留（m）
static float step_finish_s; // 四脚回中的开始时刻（相对 Walk，负值表示未开始）
static float swing_ground_z[4]; // 摆动和落脚共用的 Z 基准（m），原地踏步在卸载结束时采集

// 力控转向：摇杆指定机头朝向，IMU 测出还差多少度，再调整左右腿的步长。
#define yaw_kp_m_per_deg  0.001f // 航向每差 1°，一侧步长加 1 mm，另一侧减 1 mm
#define yaw_limit_m  0.005f      // 单侧最多调 5 mm，左右步长最多相差 10 mm
static const float stick_deadband_deg = 3.0f; // 摇杆偏角在 ±3° 内，目标为起步朝向

GaitParam gait_param = {
    .Leg_State = {Swing, Stance, Swing, Stance}, // 腿的状态
    .Walk_State = First,                         // walk状态
    .Dire = Front,
    .stance_height = 0.20f, // 仅位控使用（m）
    .step_length = {step_length_m, step_length_m, step_length_m, step_length_m},
    .step_height = loaded_step_test ? 0.020f : step_height_m, // 承重原地踏步的前腿步高 20 mm
    .step_height_down = 0,
    .std_step_length = step_length_m,

    .swing_percent = 0.99f, // 仅位控使用，力控按四脚过渡时间计算摆动时长。
    // 承重原地踏步每半周期换载 0.2 s、摆动 0.3 s、恢复 0.2 s。
    .term = loaded_step_test ? 1.4f : (LOAD_POSTURE_ACTIVE ? 1.6f : 1.2f),
    .t = 0,                // 当前时间
    .last_t = 0,           // 暂存上次的时间,用于支撑摆动腿切换
    //摆动参数
    .VMC_Swing_Walk = {foot_pd, foot_pd, foot_pd, foot_pd},
    //支撑参数
    .VMC_Stance_Walk = {foot_pd, foot_pd, foot_pd, foot_pd},

    // 旧位控 Yaw_Pos_Crol 使用，力控采用上方的步长修正参数。
    .VMC_Euler_Walk = {0.0035, 0.000005, 0.5},
    .Yaw_max = 0.05,
    .Posctrl_Stance = {.kp = 0.04f, .kw = 1.5f},
    .Posctrl_Swing = {.kp = 0.04f, .kw = 1.5f},
    .Scope = {0, 0.2},
};

extern float data2send[10];

/**
 * @brief 把陀螺仪的反馈Pitch叠加到步高和步态x方向对称轴上提高走坡时稳定性
 * @param Euler 欧拉角结构体,用于读取当前偏航角和目标偏航角
 * @param gait_param 步态结构体,步态x方向对称轴位置
 * @warning 由于这里直接在step_length基础上-的,如果step_length不基于std_step_length一直更新数据(这里是用Yaw_Pos_Crol)
 *          实现更新的,那么步长会一直减小到离谱的程度,会损坏结构！！！！
 */
void Pitch_Pos_Offest(Euler *Euler, GaitParam *gait_param)
{
//    if (Euler->Pitch >= 5.0f || Euler->Pitch <= -5.0f)
//    {
//        gait_param->stance_height = STAND_HEIGHT - ((fabs(Euler->Pitch) - 5.0f) / 10.0f) * (STAND_HEIGHT - gait_param->Scope.Std_Height);
//        gait_param->Scope.Axis_Offset = gait_param->stance_height * tanf(Euler->Pitch * 0.017453) * 0.8f;

//        if (gait_param->Dire == Back)
//        {
//            gait_param->Scope.Axis_Offset = -gait_param->Scope.Axis_Offset;
//        }

//        if (gait_param->Leg_State[0] == Swing)
//            gait_param->step_length[0] = gait_param->step_length[0] + gait_param->Scope.Axis_Offset;
//        else if (gait_param->Leg_State[0] == Stance)
//            gait_param->step_length[0] = gait_param->step_length[0] - gait_param->Scope.Axis_Offset;

//        if (gait_param->Leg_State[1] == Swing)
//            gait_param->step_length[1] = gait_param->step_length[1] + gait_param->Scope.Axis_Offset;
//        else if (gait_param->Leg_State[1] == Stance)
//            gait_param->step_length[1] = gait_param->step_length[1] - gait_param->Scope.Axis_Offset;

//        if (gait_param->Leg_State[2] == Swing)
//            gait_param->step_length[2] = gait_param->step_length[2] + gait_param->Scope.Axis_Offset;
//        else if (gait_param->Leg_State[2] == Stance)
//            gait_param->step_length[2] = gait_param->step_length[2] - gait_param->Scope.Axis_Offset;

//        if (gait_param->Leg_State[3] == Swing)
//            gait_param->step_length[3] = gait_param->step_length[3] + gait_param->Scope.Axis_Offset;
//        else if (gait_param->Leg_State[3] == Stance)
//            gait_param->step_length[3] = gait_param->step_length[3] - gait_param->Scope.Axis_Offset;
//    }
//    else
//    {
//        gait_param->stance_height = STAND_HEIGHT;
//    }
}

/**
 * @brief 把陀螺仪的反馈Yaw叠加到步长上矫正偏航角
 * @param Euler 欧拉角结构体,用于读取当前偏航角和目标偏航角
 * @param gait_param 步态结构体,修改步长
 * @param Upper_Limit 在步长基准std_step_length以外最大可增大步长
 * @param Lower_Limit 在步长基准std_step_length以外最大可减小步长
 */
void Yaw_Pos_Crol(Euler *Euler, GaitParam *gait_param, float Max_Changable_Step_Length)
{
    // 计算误差error
    gait_param->VMC_Euler_Walk.err_x = Euler->Target_Yaw - Euler->Yaw;

    // 计算不完全D项
    gait_param->VMC_Euler_Walk.differ_x = gait_param->VMC_Euler_Walk.Kd_x * (1 - gait_param->VMC_Euler_Walk.k_x) *
                                              (gait_param->VMC_Euler_Walk.err_x - gait_param->VMC_Euler_Walk.last_err_x) +
                                          gait_param->VMC_Euler_Walk.k_x * gait_param->VMC_Euler_Walk.last_differ_x;

    // 计算输出
    float Delta_p = gait_param->VMC_Euler_Walk.Kp_x * gait_param->VMC_Euler_Walk.err_x + gait_param->VMC_Euler_Walk.differ_x;

    // 传递参数
    gait_param->VMC_Euler_Walk.last_err_x = gait_param->VMC_Euler_Walk.err_x;
    gait_param->VMC_Euler_Walk.last_differ_x = gait_param->VMC_Euler_Walk.differ_x;

    if (gait_param->Dire == Front)
    {
        gait_param->step_length[0] = gait_param->std_step_length - Delta_p;
        gait_param->step_length[1] = gait_param->std_step_length - Delta_p;
        gait_param->step_length[2] = gait_param->std_step_length + Delta_p;
        gait_param->step_length[3] = gait_param->std_step_length + Delta_p;

        for (int i = 0; i <= 3; i++)
        {
            if (gait_param->step_length[i] >= (Max_Changable_Step_Length + gait_param->std_step_length))
            {
                gait_param->step_length[i] = Max_Changable_Step_Length + gait_param->std_step_length;
            }
            else if (gait_param->step_length[i] <= 0)
            {
                gait_param->step_length[i] = 0;
            }
        }
    }
    if (gait_param->Dire == Back)
    {
        gait_param->step_length[0] = -gait_param->std_step_length - Delta_p;
        gait_param->step_length[1] = -gait_param->std_step_length - Delta_p;
        gait_param->step_length[2] = -gait_param->std_step_length + Delta_p;
        gait_param->step_length[3] = -gait_param->std_step_length + Delta_p;

        for (int i = 0; i <= 3; i++)
        {
            if (gait_param->step_length[i] <= (-Max_Changable_Step_Length - gait_param->std_step_length))
            {
                gait_param->step_length[i] = -Max_Changable_Step_Length - gait_param->std_step_length;
            }
            else if (gait_param->step_length[i] >= 0)
            {
                gait_param->step_length[i] = 0;
            }
        }
    }
}

/*
void Yaw_Pos_Crol(Euler *Euler, GaitParam *gait_param, float Upper_Limit, float Lower_Limit)
{
        float Delta_p = gait_param->VMC_Euler_Walk.Kp_yaw * (Euler->Target_Yaw - Euler->Yaw) - gait_param->VMC_Euler_Walk.Kw_yaw * (Euler->Last_Yaw - Euler->Yaw);
        if (Delta_p >= Max_Changable_Step_Length)
    {
        Delta_p = Max_Changable_Step_Length;
    }
    else if (Delta_p <= -Max_Changable_Step_Length)
    {
        Delta_p = -Max_Changable_Step_Length;
    }

    if (gait_param->Dire == Front)
    {
        gait_param->step_length[0] = gait_param->std_step_length - Delta_p;
        gait_param->step_length[1] = gait_param->std_step_length - Delta_p;
        gait_param->step_length[2] = gait_param->std_step_length + Delta_p;
        gait_param->step_length[3] = gait_param->std_step_length + Delta_p;
    }
    if (gait_param->Dire == Back)
    {
        gait_param->step_length[0] = -gait_param->std_step_length - Delta_p;
        gait_param->step_length[1] = -gait_param->std_step_length - Delta_p;
        gait_param->step_length[2] = -gait_param->std_step_length + Delta_p;
        gait_param->step_length[3] = -gait_param->std_step_length + Delta_p;
    }
}
*/
static void hold_walk_foot(GaitParam *params, uint8_t id, Point target, Point velocity, const PD *gains)
{
    params->Leg_State[id] = Stance;
    Get_Now_Pos_Spd(id);
    leg[id].Foot_Target.p = target;
    leg[id].Foot_Target.v = velocity;
    Apply_Foot_Target_Force(&leg[id], gains);
}

// 换成支撑腿后再回中，最后一组落脚后四腿共用这段轨迹。
static void center_step_foot(GaitParam *params, uint8_t id, float start_x, float u, const PD *gains)
{
    const float dx = stand_x_m - start_x;
    const float x = start_x + dx * u * u * (3.0f - 2.0f * u);
    const float vx = dx * 6.0f * u * (1.0f - u) / hold_s;
    const Point target = {.x = x, .z = -Action_Param.stand_height[id]};
    hold_walk_foot(params, id, target, (Point){.x = vx}, gains);
}
static void gait(uint8_t legid, GaitParam *gait_param, const Point start, bool swing_pair,
                 float phase_time, float half_cycle)
{
    // 两个端点相对行走中心各偏半个步长，倒退时步长为负。
    const bool low = Is_Low_Posture();
    const float center_x = low ? low_walk_center_x_m : (loaded_step_test ? stand_x_m : 0.0f);
    const float half_step = gait_param->step_length[legid] * 0.5f;
    const float ground_z = low ? Action_Param.squat_z[legid] : -Action_Param.stand_height[legid];
    const float end_time = half_cycle - hold_s;
    const float duration = end_time - hold_s;
    const float end_x = center_x + (swing_pair ? half_step : -half_step);
    const bool before = phase_time < hold_s;
    const bool transferring = before || phase_time >= end_time;
    const bool loaded_swing = LOAD_POSTURE_ACTIVE && swing_pair;
    const bool front = legid == Leg_Front_Right || legid == Leg_Front_Left;
    PD gains = swing_pair ? gait_param->VMC_Swing_Walk[legid] : gait_param->VMC_Stance_Walk[legid];

    // 首段从 0 增至 1，末段从 1 退至 0。使用本拍副本，前馈不带入下一相。
    const float u = transferring ? (before ? phase_time : half_cycle - phase_time) / hold_s : 1.0f;
    const float share = u * u * (3.0f - 2.0f * u);
    if (LOAD_POSTURE_ACTIVE && !swing_pair)
    {
        gains.Feedforward_z = (front ? front_support_z : rear_support_z) * share;
    }
    gait_param->feedforward_z[legid] = gains.Feedforward_z;

    if (transferring)
    {
        if (loaded_step_test && before && !swing_pair)
        {
            center_step_foot(gait_param, legid, start.x, u, &gains);
            return;
        }
        Point target = before ? start : (Point){end_x, 0.0f, ground_z};
        float vz = 0.0f;
        if (loaded_step_test && swing_pair && before)
        {
            // 两轴同步卸载位置刚度，保留速度阻尼。
            gains.Kp_z *= 1.0f - share;
        }
        else if (loaded_swing)
        {
            // 落脚后从摆动基准平滑恢复站立目标。连续行走仍按位置卸载。
            if (loaded_step_test)
                target.x = swing_ground_x[legid];
            const float dz = swing_ground_z[legid] - target.z;
            target.z += dz * share;
            vz = dz * 6.0f * u * (1.0f - u) / (before ? hold_s : -hold_s);
        }
        hold_walk_foot(gait_param, legid, target, (Point){.z = vz}, &gains);
        return;
    }

    // 卸载期间腿状态为 Stance。起摆首拍以实测 Z 为起点，目标速度为零。
    const bool first_swing_tick = loaded_step_test && swing_pair && gait_param->Leg_State[legid] == Stance;
    if (first_swing_tick)
    {
        Get_Now_Pos_Spd(legid);
        swing_ground_x[legid] = leg[legid].Foot.p.x;
        swing_ground_z[legid] = leg[legid].Foot.p.z;
    }
    gait_param->Leg_State[legid] = swing_pair ? Swing : Stance;
    const float motion_time = first_swing_tick ? 0.0f : phase_time - hold_s;
    const float path_z = loaded_swing ? swing_ground_z[legid] : ground_z;
    // 贝塞尔局部 Z 向下，抬脚传负偏移，下压传正偏移。
    float lift = low ? low_step_height_m : gait_param->step_height;
    if (loaded_step_test && !low && !front)
        lift = rear_step_height_m;
    // 支撑腿已回中，不能再用上一半步留下的 X 作为曲线起点。
    const float step_x = swing_pair && loaded_step_test ? swing_ground_x[legid] : stand_x_m;
    Bezier(legid, loaded_step_test ? step_x : start.x, loaded_swing ? path_z : start.z,
           loaded_step_test ? step_x : end_x, path_z,
           swing_pair ? -lift : gait_param->step_height_down, 0, path_z, duration, motion_time, &gains);
}

static float tick_start = 0; // 行走计时起点（s），跨周期等待回中时暂停推进步态。
static bool yaw_reference_ready; // 本次行走是否已经记下起步朝向
static float walk_start_yaw_deg; // 起步时的 IMU 航向（度），本次行走中保持不变

// 算摇杆偏角（度）。以正前推或正后拉为 0°，机头左转为正，右转为负。
static float walk_stick_angle_deg(void)
{
    // 两轴中值都是 992。按 CH1 左推读数减小、CH2 前推读数增大计算。
    // 例：CH1 = 592、CH2 = 1685，得到向左 400 格、向前 693 格。
    const float left = SBUS_MID - g_sbus_channels[0];
    const float longitudinal = g_sbus_channels[1] - SBUS_MID;

    // atan2f(横向偏移, 纵向偏移) 求夹角，结果是弧度，除以每度的弧度数得到角度。
    // 纵向取绝对值，正后拉也按 0° 算。上例 atan2f(400, 693) 换算后约为 +30°。
    const float angle = atan2f(left, fabsf(longitudinal)) / CHANGE_TO_RADIAN;

    // 小幅左右偏移按 0° 处理。此处只处理摇杆，IMU 仍会纠正机身偏差。
    return fabsf(angle) <= stick_deadband_deg ? 0.0f : angle;
}

// 算单侧步长修正量（m）。返回正值时机头左转，负值时右转。
static float walk_yaw_correction(Euler *euler)
{
    // IMU 数据过期时两侧等步长，保留已记录的起步方向。
    if (!IMU_IsAttitudeFresh())
        return 0.0f;

    // 每次进入 Walk，只用第一次有效的 IMU 读数记录起步朝向。
    if (!yaw_reference_ready)
    {
        walk_start_yaw_deg = euler->Yaw;
        yaw_reference_ready = true;
    }

    // 例：起步朝向 20°，左斜推 30°，目标就是 50°。一直这样推，目标仍是 50°。
    // 保持前推并把左右打正，摇杆偏角变成 0°，目标就回到起步时的 20°。
    euler->Target_Yaw = walk_start_yaw_deg + walk_stick_angle_deg();

    // Target_Yaw 是目标，Yaw 是 IMU 实测。remainderf 取最短角差，例如 359° 到 1° 只差 +2°。
    const float error_deg = remainderf(euler->Target_Yaw - euler->Yaw, 360.0f);
    // 目标 50°、实测 47°，还需左转 3°，单侧修正量为 +0.003 m。
    const float delta = yaw_kp_m_per_deg * error_deg;
    // 先用 fmaxf 限制下限，再用 fminf 限制上限，最终范围为 -5 mm 到 +5 mm。
    return fminf(yaw_limit_m, fmaxf(-yaw_limit_m, delta));
}

//控制四条腿行走的函数
void Walk_Away(GaitParam *gait_param, action_param *Action_Param, Euler *Euler_Angle, float t)
{
    // [Codex 修改] 首拍和跨过半周期边界时，重新记录四脚起点。
    gait_param->last_t = gait_param->t;
    gait_param->t = fmodf(t, gait_param->term);

    SetDogChangeAble(DISABLE);
    // 完整步态周期结束时，取余后的时间从周期末回到接近 0，因此 t 小于 last_t。
    const bool cycle_ended = gait_param->t < gait_param->last_t;
    const float half_cycle = 0.5f * gait_param->term;
    const bool half_ended = cycle_ended || (gait_param->last_t < half_cycle && gait_param->t >= half_cycle);
    // 两周期完成或主动停步到达半步边界后，最后一组腿没有下一支撑相，单独回中。
    if (loaded_step_test && step_finish_s < 0.0f &&
        (t >= 2.0f * gait_param->term || (half_ended && gait_param->Walk_State == Stop)))
    {
        step_finish_s = t;
        gait_param->Walk_State = Stop;
        for (uint8_t i = 0; i < 4; ++i)
            Action_Param->Init_Pos[i] = leg[i].Foot_Target.p;
    }
    if (loaded_step_test && step_finish_s >= 0.0f)
    {
        const float u = fminf((t - step_finish_s) / hold_s, 1.0f);
        for (uint8_t i = 0; i < 4; ++i)
        {
            gait_param->feedforward_z[i] = 0.0f;
            center_step_foot(gait_param, i, Action_Param->Init_Pos[i].x, u, &Action_Param->VMC_Swing_Stand[i]);
        }
        if (u >= 1.0f)
        {
            ChangeDogState(Keep);
            SetDogChangeAble(ENABLE);
        }
        return;
    }
    // 若此时摇杆回中还不足 150 ms，保持四脚落地，等待确认后再决定是否起步。
    const bool waiting = cycle_ended && gait_param->Walk_State == WalkCenterPending;
    if (cycle_ended && gait_param->Walk_State == Stop)
        Action_Param->Launch_Flag = Finish;
    if (waiting || Action_Param->Launch_Flag == Finish)
    {
        // 等待回中确认和停止时保持四脚的周期末目标。
        for (uint8_t i = 0; i < 4; ++i)
            hold_walk_foot(gait_param, i, leg[i].Foot_Target.p, (Point){0}, &gait_param->VMC_Stance_Walk[i]);
        if (waiting)
        {
            // 承重时冻结计时，重新推杆后保留完整的起步保持时间。
            tick_start += LOAD_POSTURE_ACTIVE ? gait_param->t : fmaxf(0.0f, gait_param->t - hold_s);
            gait_param->t = gait_param->last_t;
        }
        else if (Is_Low_Posture() || gait_param->t >= hold_s)
        {
            ChangeDogState(Keep);
            SetDogChangeAble(ENABLE);
        }
        return;
    }
    if (cycle_ended && gait_param->Walk_State == WalkCenterRequested)
    {
        // 临近周期末才回中时，150 ms 确认可能跨周期。确认后从头计满收步半周期。
        gait_param->Walk_State = WalkCentering;
        tick_start += t;
        gait_param->t = 0.0f;
    }
    const bool centering = gait_param->Walk_State == WalkCentering;
    if (centering && gait_param->t >= half_cycle)
    {
        ChangeDogState(Keep);
        SetDogChangeAble(ENABLE);
        return;
    }
    const bool first_pair_swings = gait_param->t < half_cycle;
    // 起步或两组对角腿交换摆动时才更新步长。
    if (gait_param->Walk_State == First || half_ended)
    {
        if (gait_param->Walk_State == First)
            gait_param->Walk_State = Later;

        const float length = Is_Low_Posture() ? low_step_length_m : gait_param->std_step_length;
        // 原地踏步和收步都不加航向修正，四脚目标保持在行走中心。
        const bool zero_step = loaded_step_test || centering;
        const float step = gait_param->Dire == Back ? -length : length;
        const float correction = !zero_step && gait_param->Walk_State == Later
                                     ? walk_yaw_correction(Euler_Angle) : 0.0f;
        for (uint8_t i = 0; i < 4; ++i)
        {
            // 承重时沿用上一拍目标，连续行走另存换相时的实测高度。
            Get_Now_Pos_Spd(i);
            Action_Param->Init_Pos[i] = (LOAD_POSTURE_ACTIVE || centering) ? leg[i].Foot_Target.p : leg[i].Foot.p;
            if (LOAD_POSTURE_ACTIVE && !loaded_step_test)
                swing_ground_z[i] = leg[i].Foot.p.z;
            if (zero_step)
            {
                gait_param->step_length[i] = 0.0f;
                continue;
            }
            // 右腿（0、1）加修正量，左腿（2、3）减修正量。
            // 例：前进 60 mm，修正 +3 mm，右腿 63 mm、左腿 57 mm，机头向左转。
            // 倒退时同样加减：右腿 -57 mm、左腿 -63 mm，右腿少退，机头仍向左转。
            const bool right = i == Leg_Front_Right || i == Leg_Rear_Right;
            gait_param->step_length[i] = step + (right ? correction : -correction);
        }
    }

    const float phase_time = first_pair_swings ? gait_param->t : gait_param->t - half_cycle;
    for (uint8_t i = 0; i < 4; ++i)
    {
        const bool first_pair = i == Leg_Front_Right || i == Leg_Rear_Left;
        gait(i, gait_param, Action_Param->Init_Pos[i], first_pair == first_pair_swings,
             phase_time, half_cycle);
    }
}
// 外部函数修改Walk参数的接口
void Set_Target_Yaw(float Target_Yaw)
{
    Euler_Angle.Target_Yaw = Target_Yaw;
}

void Set_Walk_Dire(dire_state Dire)
{
    gait_param.Dire = Dire;
}

void Set_Walk_Length(float Walk_Length)
{
    gait_param.std_step_length = Walk_Length;
}

void Request_Walk_Stop(void)
{
    gait_param.Walk_State = Stop;
}

void Set_Turning_Kp(float Kp)
{
    gait_param.VMC_Euler_Walk.Kp_x = Kp;
}


void walk_enter()
{
    gait_param.t = 0.0f;
    gait_param.last_t = 0.0f;
    step_finish_s = -1.0f;
    SetDogChangeAble(DISABLE);     // 动作完成前禁止切换状态
    gait_param.Walk_State = First; // 设置walk状态为第一次迈步
    Action_Param.Launch_Flag = Launch;
    GetTick();
    tick_start = Time_Points_Param.Now_Tick; // 获取当前时间
    // 力控行走从当前站高起步，每次进入 Walk 重新记录航向。
    if (Get_Now_Ctrl_State() == Force_Ctrl)
    {
        yaw_reference_ready = false;
        const Pos_motor pure_torque = {0};
        Change_Dog_Pitch_State(Follow_Dog);
        Set_All_Motor_Param(&pure_torque);
        return;
    }

    for (int i = 0; i <= 3; i++)
    {
        Get_Now_Pos_Spd(i);
        Euler_Update(&Euler_Angle);
        Coordinate_Transform(&leg[i].Foot.p, &Action_Param.Init_Pos[i], -Euler_Angle.Pitch, &leg[i], i);
    }
    Set_All_Motor_Param(&gait_param.Posctrl_Stance);
}

void walk_run()
{
    SetDogChangeAble(DISABLE);
    GetTick();
    float t = Time_Points_Param.Now_Tick - tick_start;

    if (Get_Now_Ctrl_State() == Force_Ctrl)
    {
        Walk_Away(&gait_param, &Action_Param, &Euler_Angle, t); // 力控
    }
    if (Get_Now_Ctrl_State() == Pos_Ctrl)
    {
        Walk_Away_Posctrl(&gait_param, &Action_Param, &Euler_Angle, t); // 位控
    }
}

void walk_exit()
{
}
