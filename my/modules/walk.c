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
#include "walk.h"
#include "walk_imu.h"
#include "control_task.h"
#include "delay_DWT.h"
#include "pos_ctrl.h"
#include "imu.h"
#include <math.h>

// 直立步态共用一个换腿时段。Trot 每轮两段，Crawl 每轮四段。
static const float step_length_m = 0.120f;
static const float step_slot_s = 0.600f;
static const float lift_only_s = 0.040f;
static const float land_only_s = 0.050f;
static const float x_ramp_s = 0.060f;
static const float stop_hold_s = 0.20f;

typedef struct
{
    float unload_s, recover_s; // 摆动时间由时段减去卸载、恢复得到
    float lift_m, front_land_s;
    float yaw_limit_m;          // 单侧航向纠偏上限
} WalkProfile;

static const WalkProfile trot_profile = {
    .unload_s = 0.090f, .recover_s = 0.150f,
    .lift_m = 0.050f, .front_land_s = land_only_s, .yaw_limit_m = 0.020f,
};
static const WalkProfile crawl_profile = {
    .unload_s = 0.120f, .recover_s = 0.120f,
    .lift_m = 0.035f, .front_land_s = 0.080f, .yaw_limit_m = 0.020f,
};
static const WalkProfile low_profile = {
    .unload_s = 0.120f, .recover_s = 0.160f,
    .lift_m = 0.020f, .front_land_s = land_only_s, .yaw_limit_m = trot_profile.yaw_limit_m,
};
static const float low_period_s = 1.10f;
static const float low_step_length_m = 0.080f;

// 机身参数，以四髋中心为原点，前、左为正。质心尚未称重标定。
static const struct
{
    float weight_n, hip_span_m, track_m, com_x_m, com_y_m;
} body = {
    .weight_n = 10.0f * 9.81f, .hip_span_m = 0.43874f, .track_m = 0.326f,
    //前正后负    右负左正
    .com_x_m = -0.065f, .com_y_m = -0.0165f,
};

// Trot 对角支撑固定前馈（N），Crawl 保留三足分载和右前单腿补偿。
static const float front_support_z = -21.0f;
static const float rear_support_z = -30.0f;
// 第二轮起，跨侧换载两端各多 15 ms，同侧各少 15 ms。摆动消化 70% 移重。
static const float crawl_transfer_delta_s = 0.015f;
static const float crawl_swing_shift_share = 0.70f;
// 仅 Crawl 的落点偏置，右前、左后向后，另两脚向前。单位 m。
static const float crawl_diagonal_m = 0.022f;
static const float crawl_rf_step_height_m = 0.040f;
static const float crawl_rf_extra_m = 0.0216f; // 前进时右前落点额外前移上限
static const float crawl_load_gain = 0.25f;
static const float crawl_trim_limit_n = 3.0f; // 每条支撑腿承重修正上限（N）

//Trot
volatile Gait forward_gait = Crawl; // 直立前后共用，保留原调试变量名，进入 Walk 时锁定
static bool crawl_active;
static float swing_ground_z[4];

// [Codex 修改] 行走两相独立调参：刚度 N/m，阻尼 N·s/m；静态起立、保持和下蹲使用 foot_pd。
#if LOAD_POSTURE_ACTIVE
// 摆动相参数：提高抬脚时 Z 方向的跟踪刚度。
static const PD walk_swing_pd = {
    .Kp_x = 750.0f, .Kd_x = 6.5f,
    .Kp_z = 1200.0f, .Kd_z = 16.0f, // 摆动腿提高 Z 跟踪刚度
};
// 支撑相参数：X 方向刚度可根据蹬地效果单独调整。
static const PD walk_stance_pd = {
    .Kp_x = 750.0f, .Kd_x = 6.f,
    .Kp_z = 1000.0f, .Kd_z = 16.0f,
};
#else
// 正式悬空行走继续使用悬空 PD 参数。
static const PD walk_swing_pd = foot_pd;
static const PD walk_stance_pd = foot_pd;
#endif

GaitParam gait_param = {
    .Leg_State = {Swing, Stance, Swing, Stance}, // 腿的状态
    .Walk_State = First,                         // walk状态
    .Dire = Front,
    .stance_height = 0.20f, // 仅位控使用（m）
    .step_length = {step_length_m, step_length_m, step_length_m, step_length_m},
    .step_height = trot_profile.lift_m, // 保留 Trot 前腿运行时调节入口
    .step_height_down = 0,
    .std_step_length = step_length_m,

    .swing_percent = 0.99f, // 仅位控使用，力控按四脚过渡时间计算摆动时长。
    // 悬空和位控沿用原周期，承重力控在 walk_enter 按姿态选周期。
    .term = 1.10f,
    .t = 0,                // 当前时间
    .last_t = 0,           // 暂存上次的时间,用于支撑摆动腿切换
    // [Codex 修改] 两相各有四腿独立参数，按右前、右后、左后、左前排列。
    .VMC_Swing_Walk = {walk_swing_pd, walk_swing_pd, walk_swing_pd, walk_swing_pd},
    // 支撑参数（按腿号排列）
    .VMC_Stance_Walk = {walk_stance_pd, walk_stance_pd, walk_stance_pd, walk_stance_pd},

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
// [Codex 修改] 支撑 X 轨迹跨越两个半周期，计划落脚后持续后蹬，直到下次起摆。
typedef struct
{
    float start_x, end_x; // 起点和终点（m）
    float start_t; // 支撑用周期时间，摆动用起摆后的时间（s）
    float duration; // 水平运动时长（s）
} WalkX;

static WalkX stance_x[4];
// 水平运动开始前和结束后保持端点，目标速度为零。
static void walk_x_target(const WalkX *path, float t, Point *target, Point *velocity)
{
    const float elapsed = fmaxf(t - path->start_t, 0.0f);
    // [Codex 修改] 首摆卸载最短只有 90 ms，首尾变速段不能重叠。
    const float ramp = fminf(x_ramp_s, 0.5f * path->duration);
    // 两段平均速度均为匀速的一半，等效匀速时长为总时长减去一段变速时间。
    const float cruise = (path->end_x - path->start_x) / (path->duration - ramp);
    const float remaining = fmaxf(path->duration - elapsed, 0.0f);
    if (elapsed >= ramp && remaining >= ramp)
    {
        target->x = path->start_x + cruise * (elapsed - 0.5f * ramp);
        velocity->x = cruise;
        return;
    }

    // 速度按 3u²−2u³ 变化，位置取其积分；减速段从终点反算剩余距离。
    const bool braking = remaining < ramp;
    const float u = (braking ? remaining : elapsed) / ramp;
    const float distance = cruise * ramp * u * u * u * (1.0f - 0.5f * u);
    target->x = braking ? path->end_x - distance : path->start_x + distance;
    velocity->x = cruise * u * u * (3.0f - 2.0f * u);
}

// 同一控制拍的四条腿共用一次相位计算。share 为卸载比例，摆动中保持 1。
typedef struct
{
    bool before, swing;
    float land_s, swing_s, local_s, interval_s;
    float u, progress, rate, share;
} StepPhase;

static StepPhase step_phase(const WalkProfile *profile, float slot_s, float t)
{
    StepPhase phase;
    phase.land_s = slot_s - profile->recover_s;
    phase.swing_s = phase.land_s - profile->unload_s;
    phase.before = t < profile->unload_s;
    phase.swing = !phase.before && t < phase.land_s;
    const bool recovery = !phase.before && !phase.swing;
    phase.interval_s = phase.before ? profile->unload_s : (phase.swing ? phase.swing_s : profile->recover_s);
    phase.local_s = phase.before ? t : t - (phase.swing ? profile->unload_s : phase.land_s);
    // Trot 恢复段按剩余时间求比例，Crawl 还要用正向进度推进 X，保留原浮点运算顺序。
    const bool countdown = recovery && !crawl_active;
    const float u = (countdown ? slot_s - t : phase.local_s) / phase.interval_s;
    phase.u = u;
    phase.progress = u * u * (3.0f - 2.0f * u);
    phase.rate = 6.0f * u * (1.0f - u) / phase.interval_s;
    phase.share = phase.swing ? 1.0f : (recovery && !countdown ? 1.0f - phase.progress : phase.progress);
    return phase;
}

// 换载时从支撑目标过渡到实测脚高，落地后反向恢复。速度沿用各步态原有的乘除顺序。
static void transfer_z(foot *target, float ground_z, const StepPhase *phase)
{
    const float dz = ground_z - target->p.z;
    target->p.z += dz * phase->share;
    if (crawl_active)
        target->v.z = dz * (phase->before ? phase->rate : -phase->rate);
    else
        target->v.z = dz * 6.0f * phase->u * (1.0f - phase->u) /
                      (phase->before ? phase->interval_s : -phase->interval_s);
}

// 两种直立步态共用垂直起落和水平匀速段，保留 Trot 前腿动态步高与 Crawl 右前补偿。
static void upright_swing(const GaitParam *params, uint8_t id, float x0, float x1, float z,
                          float advance, float shift_delta, const StepPhase *phase)
{
    const WalkProfile *profile = crawl_active ? &crawl_profile : &trot_profile;
    const bool front = id == Leg_Front_Right || id == Leg_Front_Left;
    float lift = profile->lift_m;
    if (crawl_active && id == Leg_Front_Right)
        lift = crawl_rf_step_height_m;
    else if (!crawl_active && front)
        lift = params->step_height;
    const float land_s = front ? profile->front_land_s : land_only_s;
    WalkX swing_x = {x0, x1, lift_only_s, phase->swing_s - lift_only_s - land_s};
    if (advance != 0.0f)
    {
        // 摆动中移重也会增加髋系水平行程，延长水平窗口，避免与摆脚峰速叠加。
        // 移重已计入机身轨迹，落点只补推进量，避免重复相加。
        const float extra_s = (advance + shift_delta) * (swing_x.duration - x_ramp_s) / (x1 - x0);
        swing_x.start_t -= 0.5f * extra_s;
        swing_x.duration += extra_s;
        swing_x.end_x += advance;
    }
    foot *target = &leg[id].Foot_Target;
    target->p = bezier_trajectory(id, x0, z, x1, z, -lift, 0, z, phase->swing_s, phase->local_s, &target->v);
    walk_x_target(&swing_x, phase->local_s, &target->p, &target->v);
}

// [Codex 修改] 换载只混合本拍增益，不改变两相参数表。
static PD transfer_gains(const GaitParam *params, uint8_t id, float share)
{
    PD gains = params->VMC_Swing_Walk[id];
    const PD *stance = &params->VMC_Stance_Walk[id];
    gains.Kp_x = stance->Kp_x + (gains.Kp_x - stance->Kp_x) * share;
    gains.Kd_x = stance->Kd_x + (gains.Kd_x - stance->Kd_x) * share;
    gains.Kp_z = stance->Kp_z + (gains.Kp_z - stance->Kp_z) * share;
    gains.Kd_z = stance->Kd_z + (gains.Kd_z - stance->Kd_z) * share;
    return gains;
}

// 规划完成后统一发布实际相位、前馈与力矩指令。
static void apply_walk_foot(GaitParam *params, uint8_t id, leg_state state, const PD *gains)
{
    params->Leg_State[id] = state;
    params->feedforward_z[id] = gains->Feedforward_z;
    Apply_Foot_Target_Force(&leg[id], gains);
}

static void hold_walk_foot(GaitParam *params, uint8_t id, Point position, float vx)
{
    leg[id].Foot_Target = (foot){.p = position, .v = {vx, 0.0f, 0.0f}};
    params->Leg_State[id] = Stance;
    // 停步均使用原支撑增益。日志沿用原约定，Crawl 清零，Trot 保留末拍前馈。
    if (crawl_active) params->feedforward_z[id] = 0.0f;
    Apply_Foot_Target_Force(&leg[id], &params->VMC_Stance_Walk[id]);
}

// Trot 每个时段释放一对对角腿，另一对保持连续后蹬。
static void trot_target(GaitParam *params, uint8_t id, Point start, bool swing_pair,
                        float phase_time, float center_x, const StepPhase *phase)
{
    const bool low = Is_Low_Posture();
    const bool front = id == Leg_Front_Right || id == Leg_Front_Left;
    const float half_step = 0.5f * params->step_length[id];
    const float end_x = center_x + (swing_pair ? half_step : -half_step);
    const float ground_z = low ? Action_Param.squat_z[id] : Upright_Support_Z(id);
    const bool unloading = LOAD_POSTURE_ACTIVE && swing_pair;
    const float path_z = unloading ? swing_ground_z[id] : ground_z;
    foot *target = &leg[id].Foot_Target;

    if (swing_pair && phase->swing)
    {
        const float start_x = stance_x[id].end_x;
        if (unloading && !low)
            upright_swing(params, id, start_x, end_x, path_z, 0.0f, 0.0f, phase);
        else
        {
            // 下蹲和悬空仍使用原贝塞尔轨迹与坐标变换。
            float lift = front ? params->step_height : trot_profile.lift_m;
            if (low) lift = LOAD_POSTURE_ACTIVE ? low_profile.lift_m : 0.005f;
            Point v;
            Point p = bezier_trajectory(id, start_x, unloading ? path_z : start.z, end_x, path_z,
                                        -lift, 0, path_z, phase->swing_s, phase->local_s, &v);
            Coordinate_Transform(&p, &target->p, Euler_Angle.Pitch, &leg[id], id);
            Coordinate_Transform(&v, &target->v, Euler_Angle.Pitch, &leg[id], id);
        }
        apply_walk_foot(params, id, Swing, &params->VMC_Swing_Walk[id]);
        return;
    }

    PD gains = swing_pair ? transfer_gains(params, id, phase->share) : params->VMC_Stance_Walk[id];
    if (LOAD_POSTURE_ACTIVE && !swing_pair)
        gains.Feedforward_z = (front ? front_support_z : rear_support_z) * phase->share;

    if (phase->swing)
        target->p = bezier_trajectory(id, start.x, start.z, end_x, path_z, params->step_height_down,
                                      0, path_z, phase->swing_s, phase->local_s, &target->v);
    else
    {
        *target = (foot){.p = phase->before ? start : (Point){end_x, 0.0f, ground_z}};
        if (unloading)
            transfer_z(target, path_z, phase);
    }

    // 落脚首拍锁定支撑端点，跨周期时延续同一段后蹬轨迹。
    if (swing_pair && !phase->before && params->Leg_State[id] == Swing)
        stance_x[id] = (WalkX){end_x, center_x - half_step, params->t - phase_time + phase->land_s,
                               params->term - phase->swing_s};
    float t = params->t;
    if (t < stance_x[id].start_t)
        t += params->term;
    walk_x_target(&stance_x[id], t, &target->p, &target->v);
    apply_walk_foot(params, id, Stance, &gains);
}

static float tick_start = 0; // 行走计时起点（s），跨周期等待回中时暂停推进步态。

// 同侧沿行进方向先迈靠后的脚。偶数时段先迈，奇数时段跟进。
static const LegId crawl_forward[] = {Leg_Rear_Right, Leg_Front_Right, Leg_Rear_Left, Leg_Front_Left};
static const LegId crawl_backward[] = {Leg_Front_Right, Leg_Rear_Right, Leg_Front_Left, Leg_Rear_Left};
typedef struct
{
    float shift_x; // 起摆或落脚时的额外移重（髋系 m）
    float vx, ax; // 髋系 X 速度（m/s）和加速度（m/s²）
} CrawlXBoundary;

static struct
{
    const LegId *order;
    float sign;         // 前进 +1，后退 -1。X 坐标和力臂始终在机身系计算。
    uint8_t slot;
    uint8_t startup_slots; // 每次进入 Walk，前四段沿用原换载时序和移重
    WalkProfile profile;   // 本段的卸载与恢复时间
    uint8_t lead_in;    // 剩余排脚次数，齐脚起步 2 次，Trot 错脚时 4 次
    uint32_t slot_start_tick; // 本段起始 DWT 计数
    float start_x[4];   // 本时段四脚保持目标，髋系 m
    float end_x[4];     // 恢复完成时的脚位，预估下一段方向和实际换腿共用
    float entry_vx, exit_vx; // 换腿边界四脚共同的 X 速度（m/s）
    CrawlXBoundary lift, land;
    float swing_advance; // 正常摆动在地面系补入的有符号行程，排脚时为 0
    float cancel_vx[4]; // 取消抬腿时接住上一拍各脚速度（含差动及右前补偿）
    float ground_z;     // 本次起摆前的实测 Z
    float contact_since_s; // 前脚连续受阻的起始时间，负值表示未开始
    float blocked_height;  // 确认受阻时，规划脚高距原落点的余量（m）
    float yaw_delta;      // 本时段锁定的单侧步长修正（m），正值右侧多走
    float roll_n;         // 正值将支撑从左侧移到右侧（N）
    float trim_n[4];      // 实测承重相对三足目标的前馈修正（N）
    uint32_t last_pair_ms[4]; // 已用于修正的膝电机反馈时刻
    uint32_t trim_ms;     // 上次三条支撑腿同时更新的时刻
    float right_ratio;    // 相对标称步长的单侧增量，左侧取反
    float rf_extra;       // 本次右前实际增加的行程，下一时段平滑收回（m）
    float landing_x;    // 本次落脚点
    float before, during, after; // 卸载、摆动、恢复时机身计划前移量（m）
    float align;        // 从 Trot 错脚起步时，第二侧两脚之间每段的移重量（m）
    bool staggered;
    bool paused;        // 已停止换腿，保留下一腿序号供再起步使用
} crawl;

bool Is_Crawl_Active(void)
{
    return crawl_active;
}

// [Codex 修改] 同侧共用航向修正比例，右前的额外行程在 crawl_targets 单独处理。
static float crawl_travel(uint8_t id, float distance)
{
    const bool right = id == Leg_Front_Right || id == Leg_Rear_Right;
    return distance * (right ? 1.0f + crawl.right_ratio : 1.0f - crawl.right_ratio);
}

// 后腿起摆前机身前移，前腿起摆前机身后移。
// 对角边在质心 Y 处的交点争取留 11 mm 纵向余量，实际调平量由三足分载限制。
static float crawl_support_shift(uint8_t id, const float start_x[4], float travel, bool preview)
{
    const bool right = id == Leg_Rear_Right || id == Leg_Front_Right;
    // 首轮保留原排脚轨迹。第二轮起左侧也按实测支撑斜边补足余量。
    if (!right && crawl.startup_slots)
        return 0.0f;
    const bool rear = id == Leg_Rear_Right || id == Leg_Rear_Left;
    const int single = id ^ 1U;     // 同侧另一腿
    const int opposite = 3U - id;   // 对侧同排腿
    const float sign = rear ? -1.0f : 1.0f;
    const float w = 0.5f + (right ? -body.com_y_m : body.com_y_m) / body.track_m;
    // 时段决定最不利的时刻，实际腿号决定斜边和移重方向。
    const float xs = start_x[single] - crawl_travel(single, travel) - sign * 0.5f * body.hip_span_m;
    const float xd = start_x[opposite] - crawl_travel(opposite, travel) + sign * 0.5f * body.hip_span_m;
    const float edge = w * xs + (1.0f - w) * xd;
    // 预估时还没有下一段的实测脚位，实际换腿仍重新计算跟踪偏差。
    const float lag = preview ? 0.0f : w * (leg[single].Foot.p.x - start_x[single]) +
                                      (1.0f - w) * (leg[opposite].Foot.p.x - start_x[opposite]);
    const float gap = sign * (edge - body.com_x_m) + fminf(0.0f, sign * lag);
    // 左侧最多补 9 mm，换载剩余 2.7 mm，给短侧 3.125 mm 的推进留余量。
    const float limit = right ? 0.021f : 0.009f;
    return sign * fminf(limit, fmaxf(0.0f, 0.011f - gap));
}

static float crawl_landed_x(uint8_t i)
{
    return i == crawl.order[crawl.slot] ? crawl.landing_x :
           crawl.start_x[i] - crawl_travel(i, crawl.before) - crawl_travel(i, crawl.during);
}

// 同侧两腿之间只留 30% 移重，跨侧一端仍保留全量。首轮沿用原轨迹。
static float crawl_same_side_shift(float shift)
{
    return crawl.startup_slots ? shift : shift * (1.0f - crawl_swing_shift_share);
}

// 恢复和下一次卸载同向时共享边界速度。两侧都按较短行程限速，避免短侧倒走。
static float crawl_join_vx(float d)
{
    if (crawl.staggered && crawl.lead_in > 1)
        return 0.0f; // 错脚排脚有独立的对齐轨迹
    const uint8_t next = crawl.order[(crawl.slot + 1U) % 4U];
    const bool first = (crawl.slot & 1U) != 0; // 下一腿是同侧首腿
    const float before = first ? d : 0.25f * d;
    const float travel = before + (first ? 0.0f : d);
    const float shift = crawl_support_shift(next, crawl.end_x, travel, true);
    const float out = -crawl.land.shift_x - crawl.after;
    const float in = (first ? shift : crawl_same_side_shift(shift)) - before;
    if (out * in <= 0.0f)
        return 0.0f;
    const float out_min = fabsf(out) - fabsf(crawl.after * crawl.right_ratio);
    const float in_min = fabsf(in) - fabsf(before * crawl.right_ratio);
    // 沿用短侧平均速度的 1.5 倍作为换腿限速。
    // 连续行走时，本腿恢复和下一腿卸载等长。首轮末仍按原时间计算出口速度。
    const float t = crawl.profile.recover_s;
    const float speed = fminf(out_min / t, in_min / t);
    const float limit = 1.5f * fmaxf(speed, 0.0f);
    // 换腿点是两段换载的中点。取对称五次轨迹的中点速度，再按短侧限速。
    const float distance = crawl.sign * fminf(fabsf(crawl.after), fabsf(out));
    const float mid = 1.875f * distance / t + 0.875f * crawl.land.vx + 0.125f * t * crawl.land.ax;
    return copysignf(fminf(fabsf(mid), limit), out);
}

// 抬落脚时仍按整步平均速度前进。换侧走 2d，同侧走 d/2，两次摆动各走 d。
// 两个换载段关于换腿点对称，令其与摆动段交界处的加加速度相等，解出两端加速度。
static void crawl_plan_x(float d, bool first)
{
    crawl.swing_advance = 0.0f;
    // 齐脚首步和 Trot 错脚排脚仍在抬落时停住，随后接入连续直行。
    if (!crawl.lead_in || (!crawl.staggered && !first))
    {
        // 同侧首腿先跨侧卸载，再同侧恢复。后退时腿序相反，时序仍按换侧关系取。
        const float cross_s = 2.0f * (first ? crawl.profile.unload_s : crawl.profile.recover_s);
        const float same_s = 2.0f * (first ? crawl.profile.recover_s : crawl.profile.unload_s);
        const float s = step_slot_s - (crawl.profile.unload_s + crawl.profile.recover_s);
        const float v = 2.25f * d / step_slot_s;
        const float ac = 12.0f / cross_s + 9.0f / s, as = 12.0f / same_s + 9.0f / s;
        const float b = 3.0f / s;
        const float swing = 60.0f * (v * s - d) / (s*s*s);
        const float cross = 60.0f * (2.0f * d - v * cross_s) / (cross_s*cross_s*cross_s) + swing;
        const float same = 60.0f * (0.5f * d - v * same_s) / (same_s*same_s*same_s) + swing;
        const float cross_ax = (as * cross - b * same) / (ac*as - b*b);
        const float same_ax = (ac * same - b * cross) / (ac*as - b*b);
        // 仅同侧换载尚未消化的移重量占用短行程。
        const float remaining = first ? crawl.land.shift_x : crawl.lift.shift_x;
        const float same_scale = fmaxf(0.0f, 1.0f - fabsf(remaining) / (0.25f * fabsf(d)));
        crawl.swing_advance = crawl.during;
        crawl.lift.vx = first ? -v : -v * same_scale;
        crawl.land.vx = first ? -v * same_scale : -v;
        crawl.lift.ax = first ? cross_ax : same_ax * same_scale;
        crawl.land.ax = first ? -same_ax * same_scale : -cross_ax;
    }
    crawl.exit_vx = crawl_join_vx(d);
}

static bool crawl_can_lift(uint8_t id, bool at_lift);

// d=15 mm。稳态一脚从落地到下次离地，另外三次摆动走 3d，
// 两次同侧换腿各走 d/2，两次换侧各走 2d，合计 8d=120 mm。
static void crawl_plan_slot(GaitParam *params)
{
    const uint8_t id = crawl.order[crawl.slot];
    const bool first = (crawl.slot & 1U) == 0;
    const float delta_s = crawl.startup_slots ? 0.0f : (first ? crawl_transfer_delta_s : -crawl_transfer_delta_s);
    crawl.profile = crawl_profile;
    crawl.profile.unload_s += delta_s;
    crawl.profile.recover_s -= delta_s;
    const float d = crawl.sign * params->std_step_length / 8.0f;
    // Trot 错脚时支撑斜边更长，首次换侧两段各多移 3 mm，补足横向余量。
    const float extra = crawl.staggered ? 0.2f * d : 0.0f;
    crawl.ground_z = leg[id].Foot.p.z;
    // 换腿时前馈已退到零，不沿用上一支撑组合的出力偏差。
    for (int i = 0; i < 4; ++i)
        crawl.trim_n[i] = 0.0f;
    crawl.contact_since_s = -1.0f;
    crawl.blocked_height = 0.0f;
    // 起步先锁航向，排脚期保留原三角形。进入正常循环后再差动。
    const float correction = Walk_Yaw_Correction(params, &Euler_Angle, crawl_profile.yaw_limit_m);
    // 每次换腿向新方向最多推进 20 mm。满幅反向时先归零，再向另一侧纠偏。
    const float yaw_step = 0.020f;
    if (crawl.lead_in)
        crawl.yaw_delta = 0.0f;
    else if (correction > 0.0f)
        crawl.yaw_delta = fminf(correction, fmaxf(0.0f, crawl.yaw_delta + yaw_step));
    else
        crawl.yaw_delta = fmaxf(correction, fminf(0.0f, crawl.yaw_delta - yaw_step));
    params->yaw_correction_m = crawl.yaw_delta; // [Codex 修改] 排脚时记录实际采用的 0
    // 左转始终要求右侧多前进，后退时右侧少退。
    crawl.right_ratio = params->std_step_length > 0.0f ? crawl.sign * crawl.yaw_delta / params->std_step_length : 0.0f;
    crawl.before = first ? d : 0.25f * d;
    crawl.during = d;
    crawl.after = first ? 0.25f * d : d;
    // 偏置只改落点基准，不累加到每步行程。Trot 错脚切入先沿用原排脚轨迹。
    const bool align = crawl.staggered && crawl.lead_in;
    const bool rear_offset = id == Leg_Front_Right || id == Leg_Rear_Left;
    const float offset = align ? 0.0f : (rear_offset ? -crawl_diagonal_m : crawl_diagonal_m);
    crawl.landing_x = stand_x_m + offset + crawl_travel(id, 4.0f * d);
    if (!align && crawl.lead_in && first)
    {
        // 齐脚首步原地卸载，摆动期间沿行进方向移动 7 mm。
        crawl.before = 0.0f;
        crawl.during = crawl.sign * crawl_diagonal_m - d;
    }
    else if (align && crawl.lead_in <= 2)
    {
        crawl.during = 0.0f;
        if (first)
        {
            crawl.before += extra;
            crawl.after = crawl.align;
            crawl.landing_x = stand_x_m + 2.5f * d + 2.0f * crawl.align;
        }
        else
            crawl.before = crawl.align;
    }
    else if (align && first)
    {
        // 支撑斜边由同侧另一腿和另一侧同排腿构成。
        const float edge = 0.5f * (crawl.start_x[id ^ 1U] + crawl.start_x[3U - id]);
        crawl.before = crawl.sign * fmaxf(0.0f, crawl.sign * (edge - stand_x_m + d));
        crawl.during = crawl.after = 0.0f;
        const uint8_t opposite = crawl.order[(crawl.slot + 3U) % 4U];
        const float far_x = crawl.start_x[opposite] - crawl.before - stand_x_m;
        crawl.landing_x = stand_x_m + 2.0f * (d + extra) - far_x;
        crawl.align = 0.5f * (2.0f * d - far_x);
    }
    else if (align)
    {
        crawl.before = crawl.during = 0.0f;
        crawl.after += extra;
        crawl.landing_x = stand_x_m + 1.5f * d + 2.0f * (crawl.align + extra);
    }
    const float lift_x = crawl.start_x[id] - crawl_travel(id, crawl.before);
    // 首腿起摆时需要全量移重，摆动中回收 70%。跟进腿反过来，在落脚时达到全量。
    const float shift = crawl_support_shift(id, crawl.start_x, crawl.before + (first ? 0.0f : crawl.during), false);
    const float residual = crawl_same_side_shift(shift);
    crawl.lift = (CrawlXBoundary){.shift_x = first ? shift : residual};
    crawl.land = (CrawlXBoundary){.shift_x = first ? residual : shift};
    // 已知整段支撑不足时直接按停步轨迹减速，不先卸载再恢复。
    if (!crawl_can_lift(id, false))
    {
        params->Walk_State = WalkSupportBlocked;
        params->yaw_correction_m = 0.0f;
        crawl.paused = true;
        return;
    }
    // 差动极值反向时，上一步的脚位也会影响本步行程。
    crawl.landing_x = params->Dire == Back ? fmaxf(crawl.landing_x, lift_x - 0.150f)
                                          : fminf(crawl.landing_x, lift_x + 0.150f);
    if (params->Dire == Front && id == Leg_Front_Right)
    {
        // [Codex 修改] 直接前移落点。偏航反向切换时只使用原离线验收 150 mm 内的余量。
        crawl.rf_extra = fminf(crawl_rf_extra_m, fmaxf(0.0f, .150f - (crawl.landing_x - lift_x)));
        crawl.landing_x += crawl.rf_extra;
    }
    params->step_length[id] = crawl.landing_x - lift_x;
    for (uint8_t i = 0; i < 4; ++i)
        crawl.end_x[i] = crawl_landed_x(i) - crawl_travel(i, crawl.after);
    if (id == Leg_Rear_Left)
        crawl.end_x[Leg_Front_Right] -= crawl.rf_extra;
    crawl_plan_x(d, first);
}

static void crawl_enter(GaitParam *params)
{
    crawl.startup_slots = 4;
    crawl.roll_n = 0.0f;
    crawl.entry_vx = 0.0f;
    // 回中后 Keep 沿用末拍目标时继续下一腿。经起立或其他步态后重新排脚。
    const float sign = params->Dire == Back ? -1.0f : 1.0f;
    const bool reversing = sign != crawl.sign;
    crawl.sign = sign;
    crawl.order = params->Dire == Back ? crawl_backward : crawl_forward;
    bool resume = crawl.paused;
    for (uint8_t i = 0; i < 4; ++i)
    {
        const float x = leg[i].Foot_Target.p.x;
        resume = resume && x == crawl.start_x[i];
        crawl.start_x[i] = x;
        params->feedforward_z[i] = 0.0f;
        params->step_length[i] = sign * params->std_step_length;
    }
    if (resume && reversing)
    {
        // 反向起步先抬刚落下的脚。新腿序中同侧两腿互换，索引末位取反。
        crawl.slot = ((crawl.slot + 3U) % 4U) ^ 1U;
        crawl.rf_extra = 0.0f;
        crawl.lead_in = 0;
    }
    else if (!resume)
    {
        crawl.rf_extra = 0.0f;
        // 从 Trot 错脚切入时，后退同时交换前后腿和行进方向，两条斜边仍按同一规则比较。
        const float right_edge = crawl.start_x[Leg_Front_Right] + crawl.start_x[Leg_Rear_Left];
        const float left_edge = crawl.start_x[Leg_Front_Left] + crawl.start_x[Leg_Rear_Right];
        // 两条对角边齐平时先抬左后，减小右偏质心下的起步移重。
        crawl.slot = right_edge < left_edge ? 0 : 2;
        const uint8_t opposite = crawl.order[(crawl.slot + 3U) % 4U];
        crawl.staggered = sign * (crawl.start_x[opposite] - stand_x_m) > 0.0f;
        crawl.lead_in = crawl.staggered ? 4 : 2;
    }
    crawl.paused = false;
    crawl.slot_start_tick = Time_Points_Param.DWT_tick;
    params->term = 4.0f * step_slot_s;
    params->Walk_State = Later;
    crawl_plan_slot(params);
}

// 三支点竖直反力（N，向上为正）。左右足迹各在一条直线上，先平衡横滚，
// 再按实测前后力臂平衡俯仰。质心越过支撑边时只能退到边界，不能用负反力纠正。
static float loads_at_x(uint8_t swing, const float x[4], float roll_n, CrawlSupport *support)
{
    float *load = support->load_n;
    const bool right = swing == Leg_Front_Right || swing == Leg_Rear_Right;
    const uint8_t single = swing ^ 1U; // 同侧剩下的一只脚
    const uint8_t front = right ? Leg_Front_Left : Leg_Front_Right;
    const uint8_t rear = right ? Leg_Rear_Left : Leg_Rear_Right;
    const float half = 0.5f * body.hip_span_m;
    const float xs = x[single] + (single == Leg_Front_Right || single == Leg_Front_Left ? half : -half);
    const float xf = x[front] + half;
    const float xr = x[rear] - half;
    load[swing] = 0.0f;
    const float fraction = 0.5f + (right ? -body.com_y_m : body.com_y_m) / body.track_m;
    load[single] = body.weight_n * fraction;
    // 在质心 Y 处求对角边的 X，再把纵向距离投影到边的法线。
    const bool rear_swing = single == Leg_Front_Right || single == Leg_Front_Left;
    const float xd = rear_swing ? xr : xf;
    const float edge = fraction * xs + (1.0f - fraction) * xd;
    const float gap = rear_swing ? body.com_x_m - edge : edge - body.com_x_m;
    support->diagonal_margin_m = gap * body.track_m / hypotf(body.track_m, xs - xd);
    const float other = body.weight_n - load[single];
    const float moment = body.weight_n * body.com_x_m - load[single] * xs - other * xr;
    load[front] = fminf(other, fmaxf(0.0f, moment / (xf - xr)));
    load[rear] = other - load[front];

    // 右倾时向右转移承重。按力臂分摊反向变化，调平增量不改变总重和俯仰力矩。
    const float ds = right ? roll_n : -roll_n;
    const float df = ds * (xr - xs) / (xf - xr);
    const float dr = -ds - df;
    // 对侧任一脚分载将变负时，三条腿的调节量同比缩小。
    float scale = 1.0f;
    if (df < -load[front]) scale = -load[front] / df;
    if (dr < -load[rear]) scale = fminf(scale, -load[rear] / dr);
    load[single] += scale * ds;
    load[front] += scale * df;
    load[rear] += scale * dr;
    support->roll_request_n = roll_n;
    support->roll_allowed_n = scale * roll_n;
    return gap; // 收步前沿 X 移重所用的纵向余量（m）
}

static float crawl_loads(uint8_t swing, float roll_n, CrawlSupport *support)
{
    float x[4];
    for (int i = 0; i < 4; ++i) x[i] = leg[i].Foot.p.x;
    return loads_at_x(swing, x, roll_n, support);
}

// 左后摆动时右前的额外后蹬不在支撑斜边上，不影响这条边的判断。
static bool crawl_has_margin(uint8_t id, float travel, float shift)
{
    float x[4];
    for (int i = 0; i < 4; ++i)
        x[i] = leg[i].Foot.p.x + shift - crawl_travel(i, travel);
    CrawlSupport support;
    return loads_at_x(id, x, 0.0f, &support) > 0.0f;
}

// 起摆复查只计尚未执行的位移。摆动中移重变化时，两端都要有余量。
static bool crawl_can_lift(uint8_t id, bool at_lift)
{
    const float before = at_lift ? 0.0f : crawl.before;
    const float applied = at_lift ? crawl.lift.shift_x : 0.0f;
    const bool first = (crawl.slot & 1U) == 0;
    const bool moving = crawl.lift.shift_x != crawl.land.shift_x;
    // 恒定移重时首腿看起摆，跟进腿看落脚。
    if ((first || moving) && !crawl_has_margin(id, before, crawl.lift.shift_x - applied))
        return false;
    if ((!first || moving) && !crawl_has_margin(id, before + crawl.during, crawl.land.shift_x - applied))
        return false;
    return true;
}

// 髋膝轮询中间的半拍不能混用两轮力矩。
static bool measured_load(uint8_t i, uint32_t now, uint32_t knee_ms, float *load)
{
    const uint32_t hip_ms = motor_feedback_tick[2*i];
    if (now - hip_ms > 8U || knee_ms - hip_ms > 2U)
        return false;
    const Order torque = {motor[2*i].measure.T, motor[2*i + 1].measure.T};
    Point reaction;
    if (!Estimate_Foot_Reaction(&leg[i], &torque, &reaction))
        return false;
    *load = reaction.z;
    return true;
}

// 每条腿每 4 ms 先收髋、再收膝。三脚都有新配对才更新，跳过新髋配旧膝的半拍。
static bool crawl_load_errors(uint8_t swing, const float load[4], uint32_t now, float error[4])
{
    uint32_t knee_ms[4];
    for (uint8_t i = 0; i < 4; ++i)
    {
        if (i == swing) continue;
        knee_ms[i] = motor_feedback_tick[2*i + 1];
        float measured;
        if (knee_ms[i] == crawl.last_pair_ms[i] || !measured_load(i, now, knee_ms[i], &measured))
            return false;
        // 反力向上为正，偏小则增加下压。直接比较总反力，避免扣错异步发送的前馈。
        error[i] = measured - load[i];
    }
    for (uint8_t i = 0; i < 4; ++i)
        if (i != swing) crawl.last_pair_ms[i] = knee_ms[i];
    return true;
}

static void crawl_update_trim(uint8_t swing, const float load[4])
{
    const uint32_t now = HAL_GetTick();
    float error[4] = {0};
    if (!crawl_load_errors(swing, load, now, error))
    {
        // 正常轮询空拍保持原值，超过两个轮询周期仍未更新则平滑退出。
        if (now - crawl.trim_ms > 8U)
            for (int i = 0; i < 4; ++i) crawl.trim_n[i] *= 0.95f;
        return;
    }
    crawl.trim_ms = now;
    // 三脚同比例修正合力和力矩误差，避免某一脚独立截断改变修正方向。
    float peak = 0.0f;
    for (int i = 0; i < 4; ++i)
        peak = fmaxf(peak, fabsf(error[i]));
    const float gain = peak * crawl_load_gain > crawl_trim_limit_n ? crawl_trim_limit_n / peak : crawl_load_gain;
    // 3 ms 控制与 4 ms 轮询正常每 6 ms 配对一次，滤波约 60 ms。
    for (int i = 0; i < 4; ++i)
        crawl.trim_n[i] += 0.10f * (gain * error[i] - crawl.trim_n[i]);
}

static float support_feedforward(float load, float baseline_n, float spring_n)
{
    // 仅用位置弹力中超过 5 N 的部分减载，保留速度阻尼。
    const float ff = baseline_n - load;
    return fminf(ff, fmaxf(0.0f, spring_n - 5.0f));
}

static float crawl_support_ff(uint8_t i, float load, float share, float last_ff, const PD *gains)
{
    const float spring_n = gains->Kp_z * (leg[i].Foot.p.z - leg[i].Foot_Target.p.z);
    const float ff = support_feedforward(load, 0.25f * body.weight_n + crawl.trim_n[i], spring_n);
    // 换载和姿态修正合计每拍最多变化 1.08 N。
    return last_ff + fmaxf(-1.08f, fminf(1.08f, share * ff - last_ff));
}

// 每次切姿态先检查四脚，再校正共同偏移。单腿收步后回 Keep 重读遥控请求。
typedef enum { CheckSupport, CenterBody, ShiftToSupport, CloseFoot, CheckLoad, ShiftBack, CheckFoot } ClosingPhase;
static struct
{
    ClosingPhase phase;
    uint8_t id;
    uint32_t tick, pair_ms[4];
    float load_n[4], spring_n[4];
    Point lift;
    float center, shift, shift_s, ground_z, release_x, settled_s;
    bool centered, swinging, failed;
} closing;

static float posture_center(uint8_t i)
{
    return Is_Low_Posture() ? Action_Param.squat_x[i] : stand_x_m;
}

// 直立和下蹲中心相差 35 mm，由姿态轨迹整体移动。这里只看当前姿态。
static uint8_t posture_mask_after(float shift)
{
    uint8_t mask = 0;
    for (uint8_t i = 0; i < 4; ++i)
        if (!Abs_Diff_Judge(leg[i].Foot.p.x + shift, posture_center(i), Action_Param.Max_Diff))
            mask |= 1U << i;
    return mask;
}

uint8_t Posture_Step_Mask(void)
{
    return posture_mask_after(0.0f);
}

static void closing_phase(ClosingPhase phase)
{
    closing.phase = phase;
    closing.tick = HAL_GetTick();
    closing.settled_s = 0.0f;
}

void align_feet_enter(void)
{
    SetDogChangeAble(DISABLE);
    closing.centered = closing.failed = closing.swinging = false;
    closing.shift = 0.0f;
    for (int i = 0; i < 4; ++i)
    {
        Action_Param.Init_Pos[i] = leg[i].Foot_Target.p;
        closing.load_n[i] = 0.0f;
    }
    closing_phase(CheckSupport);
}

static void finish_closing(bool failed)
{
    posture_timed_out = failed;
    ChangeDogState(Keep);
    SetDogChangeAble(ENABLE);
}

// 若四脚能同时进入容差带，取两端中点，让最差的一脚也有尽量多的余量。
static float common_shift(void)
{
    float sum = 0.0f, lo = INFINITY, hi = -INFINITY;
    for (uint8_t i = 0; i < 4; ++i)
    {
        const float dx = leg[i].Foot.p.x - posture_center(i);
        sum += dx;
        lo = fminf(lo, dx);
        hi = fmaxf(hi, dx);
    }
    if (hi - lo < 2.0f * Action_Param.Max_Diff)
        return -0.5f * (lo + hi);
    // 无法一次摆正时，用中间两脚估计共同偏移，避免单腿偏差拖动其余三脚。
    return -0.5f * (sum - lo - hi);
}

static bool shift_reachable(float shift)
{
    Kine q = {0};
    for (uint8_t i = 0; i < 4; ++i)
    {
        foot support = {.p = leg[i].Foot.p};
        support.p.x += shift;
        if (!Kinematic_Inversion_Try(&leg[i].const_param, &support, &q))
            return false;
    }
    return true;
}

static bool swing_reachable(uint8_t id, float x, float z, float end_x, float end_z)
{
    Kine q = {0};
    for (int n = 0; n <= 8; ++n)
    {
        foot target = {.p = bezier_trajectory(id, x, z, end_x, end_z, -low_profile.lift_m, 0, end_z, 8, n, NULL)};
        if (!Kinematic_Inversion_Try(&leg[id].const_param, &target, &q))
            return false;
    }
    return true;
}

// 沿用 Crawl 的 11 mm 纵向余量。前后腿抬起时，移重方向相反。
static float support_shift(uint8_t i, const float x[4], CrawlSupport *support)
{
    const float gap = loads_at_x(i, x, 0.0f, support);
    const bool front = i == Leg_Front_Right || i == Leg_Front_Left;
    return (front ? 1.0f : -1.0f) * fmaxf(0.0f, 0.011f - gap);
}

// 同时考虑本脚和收完它后下一脚所需的移重。只预测顺序，下一脚仍按实测重新规划。
static bool choose_closing_foot(uint8_t mask)
{
    float x[4];
    for (int i = 0; i < 4; ++i) x[i] = leg[i].Foot.p.x;
    float best = INFINITY, best_margin = -INFINITY;
    for (uint8_t i = 0; i < 4; ++i)
    {
        if (!(mask & (1U << i))) continue;
        CrawlSupport support;
        const float shift = support_shift(i, x, &support);
        const float center = posture_center(i);
        if (!shift_reachable(shift) || !swing_reachable(i, x[i] + shift, leg[i].Foot.p.z, center + shift, leg[i].Foot.p.z))
            continue;

        float next = INFINITY;
        x[i] = center;
        for (uint8_t j = 0; j < 4; ++j)
        {
            if (j == i || !(mask & (1U << j))) continue;
            CrawlSupport predicted;
            next = fminf(next, fabsf(support_shift(j, x, &predicted)));
        }
        x[i] = leg[i].Foot.p.x;
        const float cost = fabsf(shift) + (isfinite(next) ? next : 0.0f);
        if (cost < best || (cost == best && support.diagonal_margin_m > best_margin))
        {
            best = cost;
            best_margin = support.diagonal_margin_m;
            closing.id = i;
            closing.center = center;
            closing.shift = shift;
        }
    }
    return isfinite(best);
}

static void plan_closing(void)
{
    const uint8_t mask = Posture_Step_Mask();
    if (!mask)
    {
        finish_closing(false);
        return;
    }
    // 只有能消除超差且不引入新超差时才整体平移。实测复查后不重复下发同一次平移。
    closing.shift = common_shift();
    const uint8_t after = posture_mask_after(closing.shift);
    if (!closing.centered && after != mask && !(after & ~mask) && shift_reachable(closing.shift))
        closing_phase(CenterBody);
    else if (choose_closing_foot(mask))
        closing_phase(ShiftToSupport);
    else
    {
        finish_closing(true);
        return;
    }
    // 四脚着地慢移机身，水平速度不超过 120 mm/s。
    closing.shift_s = 2.0f * x_ramp_s + fabsf(closing.shift) / 0.120f;
}

// 卸载末拍锁定实测起点。摆动前 90 ms 平滑消除上一拍指令与实测之间的残差。
static void closing_swing(foot *target, const StepPhase *phase)
{
    const uint8_t id = closing.id;
    const float z = closing.ground_z;
    const float dx = closing.release_x - closing.lift.x;
    const float dz = z - closing.lift.z;
    target->p = bezier_trajectory(id, closing.lift.x, closing.lift.z, closing.center + closing.shift, z,
                                  -low_profile.lift_m, 0, z, phase->swing_s, phase->local_s, &target->v);
    const float blend_s = 0.25f * phase->swing_s;
    const float u = fminf(1.0f, phase->local_s / blend_s);
    const float remaining = 1.0f - u * u * (3.0f - 2.0f * u);
    const float rate = -6.0f * u * (1.0f - u) / blend_s;
    target->p.x += dx * remaining;
    target->p.z += dz * remaining;
    target->v.x += dx * rate;
    target->v.z += dz * rate;
}

static bool support_loaded(void)
{
    // 三足分载中最轻的一脚可能不足 5 N，沿用触地观测的 2 N 离地阈值。
    for (uint8_t i = 0; i < 4; ++i)
        if (i != closing.id && closing.load_n[i] < 2.0f)
            return false;
    return true;
}

static void closing_step(float t, const PD *gains)
{
    static const WalkProfile profile = {.unload_s = .20f, .recover_s = .20f};
    const float swing_s = step_slot_s - crawl_profile.unload_s - crawl_profile.recover_s;
    const float duration = profile.unload_s + swing_s + profile.recover_s;
    const uint8_t id = closing.id;
    CrawlSupport support;
    const float gap = crawl_loads(id, 0.0f, &support);
    if (!closing.swinging && !closing.failed)
    {
        if (gap <= 0.0f)
            closing.failed = true;
        else if (t >= profile.unload_s)
        {
            closing.lift = leg[id].Foot.p;
            closing.swinging = support_loaded() && swing_reachable(id, closing.lift.x, closing.lift.z,
                                                                  closing.center + closing.shift, closing.ground_z);
            closing.failed = !closing.swinging;
        }
    }
    // 卸载时支撑不足，跳过摆动并按原曲线恢复承重。
    if (closing.failed && t >= profile.unload_s)
        t += swing_s;
    const StepPhase phase = step_phase(&profile, duration, fminf(t, duration));
    for (uint8_t i = 0; i < 4; ++i)
    {
        foot target = {.p = Action_Param.Init_Pos[i]};
        target.p.x += closing.shift;
        PD pd = gains[i];
        if (i != id)
        {
            // 以卸载前各腿的静态弹力为基准，保留后续 PD 刚度和速度阻尼。
            const float spring = pd.Kp_z * (leg[i].Foot.p.z - target.p.z);
            pd.Feedforward_z = phase.share * support_feedforward(support.load_n[i], closing.spring_n[i], spring);
        }
        else if (phase.swing)
            closing_swing(&target, &phase);
        else
        {
            if (phase.before || closing.failed)
            {
                // 卸载时从旧目标平滑接到实测位置，取消抬脚时原路恢复。
                const WalkX path = {phase.before ? target.p.x : closing.release_x,
                                    phase.before ? closing.release_x : target.p.x, 0.0f, phase.interval_s};
                walk_x_target(&path, phase.local_s, &target.p, &target.v);
            }
            else
                target.p.x = closing.center + closing.shift;
            transfer_z(&target, closing.ground_z, &phase);
        }
        leg[i].Foot_Target = target;
        Apply_Foot_Target_Force(&leg[i], &pd);
    }
    if (t >= duration)
    {
        if (!closing.failed)
            Action_Param.Init_Pos[id].x = closing.center;
        closing_phase(CheckLoad);
    }
}

static bool foot_loaded_and_still(uint8_t i)
{
    const Point v = leg[i].Foot.v;
    return closing.load_n[i] > 5.0f && hypotf(v.x, v.z) < .050f;
}

static void check_closing(float t)
{
    Judge_Keep_State();
    bool ready;
    if (closing.phase == CheckLoad)
    {
        // 接载结束后先保持移重位置，脚高、足端速度和估算反力均稳定才回移。
        const uint8_t id = closing.id;
        ready = support_loaded() && foot_loaded_and_still(id) &&
                Abs_Diff_Judge(leg[id].Foot.p.z, closing.ground_z, .015f);
    }
    else
    {
        ready = !(keep_error_mask & 0xf0U);
        for (int i = 0; i < 4; ++i)
            ready = ready && foot_loaded_and_still(i);
        if (closing.phase == CheckFoot)
            ready = ready && !(keep_error_mask & (1U << closing.id));
    }
    if (!ready)
        closing.settled_s = 0.0f;
    else if (closing.settled_s == 0.0f)
        closing.settled_s = t;
    const float hold_s = closing.phase == CheckLoad ? .060f : .20f;
    if (closing.settled_s > 0.0f && t >= closing.settled_s + hold_s)
    {
        if (closing.phase == CheckSupport)
            plan_closing();
        else if (closing.phase == CheckLoad)
            closing_phase(ShiftBack);
        else
            finish_closing(false);
    }
    else if (t >= 2.0f)
        finish_closing(true);
}

static void move_closing_body(float t, const PD *gains)
{
    const bool returning = closing.phase == ShiftBack;
    const WalkX path = {returning ? closing.shift : 0.0f, returning ? 0.0f : closing.shift,
                        0.0f, closing.shift_s};
    Point offset, speed;
    walk_x_target(&path, t, &offset, &speed);
    for (uint8_t i = 0; i < 4; ++i)
    {
        foot target = {.p = Action_Param.Init_Pos[i]};
        target.p.x += offset.x;
        target.v.x = speed.x;
        leg[i].Foot_Target = target;
        Apply_Foot_Target_Force(&leg[i], &gains[i]);
    }
    if (t < closing.shift_s)
        return;
    if (closing.phase == CenterBody)
    {
        // 共同偏移校正后保留新脚位，临时移重则必须移回。
        for (int i = 0; i < 4; ++i) Action_Param.Init_Pos[i] = leg[i].Foot_Target.p;
        closing.centered = true;
        closing_phase(CheckSupport);
        return;
    }
    if (returning)
    {
        if (closing.failed)
            finish_closing(true);
        else
            closing_phase(CheckFoot);
        return;
    }
    CrawlSupport support;
    if (crawl_loads(closing.id, 0.0f, &support) <= 0.0f || !support_loaded())
    {
        closing.failed = true;
        closing_phase(ShiftBack);
        return;
    }
    closing.ground_z = leg[closing.id].Foot.p.z;
    closing.release_x = leg[closing.id].Foot.p.x;
    for (int i = 0; i < 4; ++i)
        closing.spring_n[i] = gains[i].Kp_z * (leg[i].Foot.p.z - leg[i].Foot_Target.p.z);
    closing_phase(CloseFoot);
}

void align_feet_run(void)
{
    const PD *gains = Is_Low_Posture() ? Action_Param.VMC_Stance_Keep : Action_Param.VMC_Swing_Stand;
    const uint32_t now = HAL_GetTick();
    const float t = (now - closing.tick) * .001f;
    for (uint8_t i = 0; i < 4; ++i)
    {
        Get_Now_Pos_Spd(i);
        // 正常轮询半拍沿用上次配对，超过两轮未更新则不再视作承重。
        const uint32_t knee = motor_feedback_tick[2*i + 1];
        if (measured_load(i, now, knee, &closing.load_n[i]))
            closing.pair_ms[i] = knee;
        else if (now - closing.pair_ms[i] > 8U)
            closing.load_n[i] = 0.0f;
    }
    if (closing.phase == CloseFoot)
        closing_step(t, gains);
    else if (closing.phase == CheckSupport || closing.phase == CheckLoad || closing.phase == CheckFoot)
    {
        for (int i = 0; i < 4; ++i)
            Apply_Foot_Target_Force(&leg[i], &gains[i]);
        check_closing(t);
    }
    else
        move_closing_body(t, gains);
}

void align_feet_exit(void)
{
    // 收步改变了落脚点，下一次 Crawl 重新排脚。
    crawl.paused = false;
}

// [Codex 修改] 只改 Crawl 前腿下降段。摆动时触地标志被屏蔽，用本拍反馈力矩反算。
static void crawl_front_descent(uint8_t id, float t)
{
    foot *target = &leg[id].Foot_Target;
    // 未确认受阻时保留原曲线的净空。Z 向上为正，余量相对本次起摆前实测脚高。
    const float height = target->p.z - crawl.ground_z;
    if (crawl.blocked_height == 0.0f)
    {
        const Order torque = {motor[2 * id].measure.T, motor[2 * id + 1].measure.T};
        Point reaction;
        // 脚比目标高超过 5 mm 且估计反力超过 10 N，连续 20 ms 才确认受阻。
        if (leg[id].Foot.p.z - target->p.z <= 0.005f ||
            !Estimate_Foot_Reaction(&leg[id], &torque, &reaction) || reaction.z <= 10.0f)
        {
            crawl.contact_since_s = -1.0f;
            return;
        }
        if (crawl.contact_since_s < 0.0f)
            crawl.contact_since_s = t;
        if (t - crawl.contact_since_s < 0.020f || height <= 0.0f)
            return;
        crawl.blocked_height = height;
    }

    // 余程 H 内速度比例从 1 降到 0，积分后只再下降 H/2。X 和换腿时刻不变。
    const float h = crawl.blocked_height;
    target->p.z = crawl.ground_z + 0.5f * (h + height * height / h);
    target->v.z *= height / h;
}

// 共用的髋系 X 位移与速度。五次插值同时满足两端的位置、速度、加速度。
static float crawl_body_x(const StepPhase *phase, float travel, float *x, float *vx)
{
    const bool recover = !phase->before && !phase->swing;
    const float t = phase->interval_s, u = phase->u, w = 1.0f - u;
    CrawlXBoundary start = crawl.lift, end = crawl.land;
    if (phase->before)
    {
        start = (CrawlXBoundary){.vx = crawl.entry_vx};
        end = crawl.lift;
    }
    else if (recover)
    {
        start = crawl.land;
        end = (CrawlXBoundary){.vx = crawl.exit_vx};
    }
    const float v0 = t * start.vx, v1 = t * end.vx;
    const float a0 = 0.5f * t*t * start.ax, a1 = 0.5f * t*t * end.ax;
    const float progress = u*u*u * (10.0f + u * (6.0f*u - 15.0f));
    const float rate = 30.0f * u*u * w*w;
    // 与推进共用五次曲线，移重速度在起摆和落脚处均为零。
    const float delta_shift = end.shift_x - start.shift_x;
    const float shift = recover ? start.shift_x * (1.0f - progress) : start.shift_x + delta_shift * progress;
    // 错脚排脚同时需要大幅移重，保留原三次推进，避免两项峰速重叠。
    if (crawl.staggered && crawl.lead_in && v0 == 0.0f && v1 == 0.0f)
    {
        *x = shift - travel * phase->progress;
        *vx = delta_shift * rate / t - travel * phase->rate;
        return shift;
    }
    *x = shift - travel * progress
       + u*w*w*w * (v0 * (1.0f + 3.0f*u) + a0*u)
       + u*u*u*w * (a1*w - v1 * (1.0f + 3.0f*w));
    *vx = ((delta_shift - travel) * rate
         + v0*w*w * (1.0f + 2.0f*u - 15.0f*u*u) + v1*u*u * (1.0f + 2.0f*w - 15.0f*w*w)
         + a0*u*w*w * (2.0f - 5.0f*u) + a1*u*u*w * (3.0f - 5.0f*u)) / t;
    return shift;
}

// 卸载后实测支撑不够，跳过摆动，用恢复段把四脚平滑接回本步起点。
static void crawl_cancel_lift(GaitParam *params, float elapsed)
{
    const uint8_t id = crawl.order[crawl.slot];
    // 支撑拦截仍用原来的 120 ms 回移。
    const float u = fminf(elapsed / crawl_profile.recover_s, 1.0f);
    const float share = 1.0f - u * u * (3.0f - 2.0f * u);
    const float rate = -6.0f * u * (1.0f - u) / crawl_profile.recover_s;
    params->support.shift_x_m = crawl.lift.shift_x * share;
    crawl_loads(id, crawl.roll_n, &params->support);
    for (int i = 0; i < 4; ++i)
    {
        const float dx = crawl.end_x[i] - crawl.start_x[i];
        const float z = Upright_Support_Z(i);
        const float dz = i == id ? crawl.ground_z - z : 0.0f;
        // 三次插值的起点切线。末端位置和速度仍回到原停步点。
        const float v = crawl.cancel_vx[i] * (1.0f - u);
        const float x = crawl.start_x[i] + dx * share + v * crawl_profile.recover_s * u * (1.0f - u);
        leg[i].Foot_Target = (foot){.p = {x, 0, z + dz * share},
                                    .v = {dx * rate + v * (1.0f - 3.0f*u), 0, dz * rate}};
        PD gains = i == id ? transfer_gains(params, id, share) : params->VMC_Stance_Walk[i];
        gains.Feedforward_z = i == id ? 0.0f : crawl_support_ff(i, params->support.load_n[i], share,
                                                               params->feedforward_z[i], &gains);
        apply_walk_foot(params, i, Stance, &gains);
    }
    if (u >= 1.0f)
    {
        crawl.paused = true;
        ChangeDogState(Keep);
        SetDogChangeAble(ENABLE);
    }
}

static void crawl_targets(GaitParam *params, float t)
{
    const uint8_t id = crawl.order[crawl.slot];
    const StepPhase phase = step_phase(&crawl.profile, step_slot_s, t);
    // 起摆首拍按实测位置复查，此时卸载段位移已执行，不能重复计算。
    if (phase.swing && params->Leg_State[id] == Stance && params->Walk_State != WalkSupportBlocked &&
        !crawl_can_lift(id, true))
    {
        params->Walk_State = WalkSupportBlocked;
        params->yaw_correction_m = 0.0f;
        for (int i = 0; i < 4; ++i)
        {
            crawl.end_x[i] = leg[i].Foot_Target.p.x;
            crawl.cancel_vx[i] = leg[i].Foot_Target.v.x;
        }
    }
    if (params->Walk_State == WalkSupportBlocked)
    {
        crawl_cancel_lift(params, t - crawl.profile.unload_s);
        return;
    }
    const bool before = phase.before, swing = phase.swing;
    const float u = phase.u, share = phase.share;
    const float travel = swing ? crawl.during : (before ? crawl.before : crawl.after);
    float body_x, body_vx;
    params->support.shift_x_m = crawl_body_x(&phase, travel, &body_x, &body_vx);
    crawl.roll_n = Walk_Roll_Transfer_N(crawl.roll_n);
    crawl_loads(id, crawl.roll_n, &params->support);
    if (swing)
        crawl_update_trim(id, params->support.load_n);

    for (uint8_t i = 0; i < 4; ++i)
    {
        foot *target = &leg[i].Foot_Target;
        PD gains = params->VMC_Stance_Walk[i];
        const float x0 = before ? crawl.start_x[i] :
                         (swing ? crawl.start_x[i] - crawl_travel(i, crawl.before) : crawl_landed_x(i));
        // 差动部分只在本段内推进，交界处四腿共用机身速度。
        const float diff = crawl_travel(i, travel) - travel;
        target->p = (Point){x0 + body_x - diff * phase.progress, 0.0f, Upright_Support_Z(i)};
        target->v = (Point){body_vx - diff * phase.rate, 0.0f, 0.0f};
        // [Codex 修改] 右前落地后，趁左后换腿在 600 ms 内消化补偿。
        // 若只改落点，下一轮起点也会前移，实际摆幅就会恢复到 120 mm。
        if (i == Leg_Front_Right && id == Leg_Rear_Left)
        {
            const float progress = t / step_slot_s;
            target->p.x -= crawl.rf_extra * progress * progress * (3.0f - 2.0f * progress);
            target->v.x -= crawl.rf_extra * 6.0f * progress * (1.0f - progress) / step_slot_s;
        }
        if (i != id)
        {
            gains.Feedforward_z = crawl_support_ff(i, params->support.load_n[i], share, params->feedforward_z[i], &gains);
        }
        else
        {
            gains = transfer_gains(params, i, share);
            gains.Feedforward_z = 0.0f;
            if (swing)
            {
                // 原地排脚不带机身速度，正常摆动在落地前与支撑脚同速。
                const float advance = crawl.swing_advance;
                upright_swing(params, i, x0, crawl.landing_x, crawl.ground_z, advance,
                              crawl.land.shift_x - crawl.lift.shift_x, &phase);
                target->p.x += advance != 0.0f ? body_x : crawl.lift.shift_x;
                if (advance != 0.0f) target->v.x += body_vx;
                if ((i == Leg_Front_Right || i == Leg_Front_Left) && u >= 0.70f)
                    crawl_front_descent(i, phase.local_s);
            }
            else
            {
                // 受阻后从减速轨迹的实际终点接入恢复段。
                transfer_z(target, crawl.ground_z + 0.5f * crawl.blocked_height, &phase);
            }
        }
        apply_walk_foot(params, i, i == id && swing ? Swing : Stance, &gains);
    }
}

// 换腿时才知道要停。四脚支撑下接住边界速度，60 ms 内回到原停步点，末速为零。
static void crawl_stop(GaitParam *params, float elapsed)
{
    const float duration = 0.060f;
    const float u = crawl.entry_vx == 0.0f ? 1.0f : fminf(elapsed / duration, 1.0f);
    const float dx = crawl.entry_vx * duration * u * (1.0f - u) * (1.0f - u) * (1.0f + 0.5f * u);
    const float vx = crawl.entry_vx * (1.0f - 3.0f * u + 2.0f * u * u * u);
    params->support = (CrawlSupport){.shift_x_m = dx};
    for (uint8_t i = 0; i < 4; ++i)
    {
        const Point end = {crawl.start_x[i] + dx, 0.0f, Upright_Support_Z(i)};
        hold_walk_foot(params, i, end, vx);
    }
    if (u >= 1.0f)
    {
        ChangeDogState(Keep);
        SetDogChangeAble(ENABLE);
    }
}

static void crawl_run(GaitParam *params)
{
    // 先取本段的周期差再转秒，避免长时间运行后浮点累计秒数丢失单拍精度。
    const uint32_t now = Time_Points_Param.DWT_tick;
    const uint32_t slot_ticks = (uint32_t)(SystemCoreClock * step_slot_s);
    if (!crawl.paused && now - crawl.slot_start_tick >= slot_ticks)
    {
        for (uint8_t i = 0; i < 4; ++i)
            crawl.start_x[i] = crawl.end_x[i];
        if (crawl.order[crawl.slot] == Leg_Rear_Left)
            crawl.rf_extra = 0.0f;
        crawl.entry_vx = crawl.exit_vx;
        crawl.slot = (crawl.slot + 1U) % 4U;
        if (crawl.lead_in)
            --crawl.lead_in;
        if (crawl.startup_slots)
            --crawl.startup_slots;
        crawl.slot_start_tick += slot_ticks;
        crawl.paused = params->Walk_State != Later || !Crawl_Direction_Requested(params->Dire == Back);
        if (crawl.paused)
        {
            params->Walk_State = Stop;
            params->yaw_correction_m = 0.0f;
        }
        else
            crawl_plan_slot(params);
    }
    params->last_t = params->t;
    const float elapsed = (float)(now - crawl.slot_start_tick) / SystemCoreClock;
    params->t = crawl.slot * step_slot_s + (crawl.paused ? 0.0f : elapsed);
    if (crawl.paused)
        crawl_stop(params, elapsed);
    else
        crawl_targets(params, elapsed);
}

static void trot_run(GaitParam *params, action_param *action, Euler *euler, float t)
{
    // 保留 Trot 原周期取余和回中冻结时刻。
    params->last_t = params->t;
    params->t = fmodf(t, params->term);

    SetDogChangeAble(DISABLE);
    // 完整步态周期结束时，取余后的时间从周期末回到接近 0，因此 t 小于 last_t。
    const bool cycle_ended = params->t < params->last_t;
    // 若此时摇杆回中还不足 150 ms，保持四脚落地，等待确认后再决定是否起步。
    const bool waiting = cycle_ended && params->Walk_State == WalkCenterPending;
    if (cycle_ended && params->Walk_State == Stop)
        action->Launch_Flag = Finish;
    if (waiting || action->Launch_Flag == Finish)
    {
        params->yaw_correction_m = 0.0f;
        // 等待回中确认和停止时保持四脚的周期末目标。
        for (uint8_t i = 0; i < 4; ++i)
            hold_walk_foot(params, i, leg[i].Foot_Target.p, 0.0f);
        if (waiting)
        {
            // 承重时冻结计时，重新推杆后保留完整的起步保持时间。
            tick_start += LOAD_POSTURE_ACTIVE ? params->t : fmaxf(0.0f, params->t - trot_profile.unload_s);
            params->t = params->last_t;
        }
        else if (Is_Low_Posture() || params->t >= stop_hold_s)
        {
            ChangeDogState(Keep);
            SetDogChangeAble(ENABLE);
        }
        return;
    }
    const float half_cycle = 0.5f * params->term;
    const bool low_walk = LOAD_POSTURE_ACTIVE && Is_Low_Posture();
    const WalkProfile *profile = low_walk ? &low_profile : &trot_profile;
    const float center_x = low_walk ? squat_x_m : stand_x_m;
    if (cycle_ended && params->Walk_State == WalkCenterRequested)
    {
        params->yaw_correction_m = 0.0f;
        ChangeDogState(Keep);
        SetDogChangeAble(ENABLE);
        return;
    }
    const bool first_half = params->t < half_cycle;
    const bool was_first_half = params->last_t < half_cycle;
    static bool a_first = true; // A 组为右前、左后；每次起步确定一次，行走中不换序。
    // 起步和每个半周期更新一次步长，承重直立间隔 600 ms，下蹲 550 ms。
    const bool starting = params->Walk_State == First;
    if (starting || first_half != was_first_half)
    {
        if (starting)
        {
            // [Codex 修改] 比较两组保持目标的 X 均值（省略除以 2）。
            // 前进时后方组先摆，倒退时前方组先摆；齐脚时仍由 A 组先摆。
            const float ax = leg[Leg_Front_Right].Foot_Target.p.x + leg[Leg_Rear_Left].Foot_Target.p.x;
            const float bx = leg[Leg_Rear_Right].Foot_Target.p.x + leg[Leg_Front_Left].Foot_Target.p.x;
            a_first = !LOAD_POSTURE_ACTIVE || (params->Dire == Back ? ax >= bx : ax <= bx);
            params->Walk_State = Later;
        }

        const float length = low_walk ? low_step_length_m : params->std_step_length;
        // 前进步长为正，倒退为负。只有正常行走（Later）才纠偏，收步时不再加修正量。
        const float step = params->Dire == Back ? -length : length;
        // 下蹲只保持航向，按步长比例缩放纠偏。
        const float yaw_scale = low_walk ? low_step_length_m / step_length_m : 1.0f;
        const float correction = length != 0.0f && params->Walk_State == Later
            ? Walk_Yaw_Correction(params, euler, profile->yaw_limit_m) * yaw_scale : 0.0f;
        params->yaw_correction_m = correction; // [Codex 修改] 下蹲记录缩放后的修正
        for (uint8_t i = 0; i < 4; ++i)
        {
            // 承重时沿用上一拍目标，另存实测高度，避免换相瞬间清掉支撑力。
            action->Init_Pos[i] = LOAD_POSTURE_ACTIVE ? leg[i].Foot_Target.p : leg[i].Foot.p;
            if (LOAD_POSTURE_ACTIVE)
                swing_ground_z[i] = leg[i].Foot.p.z;
            // 右腿（0、1）加修正量，左腿（2、3）减修正量。
            // 例：前进 120 mm，修正 +6 mm，右腿 126 mm、左腿 114 mm。
            // 倒退时同样加减：右腿 -114 mm、左腿 -126 mm，右腿少退。
            const bool right = i == Leg_Front_Right || i == Leg_Rear_Right;
            params->step_length[i] = step + (right ? correction : -correction);
            if (starting)
            {
                // [Codex 修改] 承重首摆组卸载期间保持 X，齐脚时只摆半步。
                // 另一组从当前目标连续支撑到自己的起摆点，不强行回中。
                const bool first_pair = (i == Leg_Front_Right || i == Leg_Rear_Left) == a_first;
                const float start_x = action->Init_Pos[i].x;
                const float end_x = LOAD_POSTURE_ACTIVE && first_pair ? start_x
                                    : center_x - 0.5f * params->step_length[i];
                stance_x[i] = (WalkX){start_x, end_x, 0.0f,
                                       profile->unload_s + (first_pair ? 0.0f : half_cycle)};
            }
        }
    }

    const float phase_time = first_half ? params->t : params->t - half_cycle;
    const StepPhase phase = step_phase(profile, half_cycle, phase_time);
    const bool a_swings = first_half ? a_first : !a_first;
    for (uint8_t i = 0; i < 4; ++i)
    {
        const bool pair_a = i == Leg_Front_Right || i == Leg_Rear_Left;
        trot_target(params, i, action->Init_Pos[i], pair_a == a_swings, phase_time, center_x, &phase);
    }
}

void Walk_Away(GaitParam *params, action_param *action, Euler *euler, float t)
{
    // 每拍先更新四腿反馈，规划和出力复用同一次正解。
    for (uint8_t i = 0; i < 4; ++i)
        Get_Now_Pos_Spd(i);
    if (crawl_active)
        crawl_run(params);
    else
        trot_run(params, action, euler, t);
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
    crawl_active = false;
    gait_param.support = (CrawlSupport){0};
    gait_param.yaw_correction_m = 0.0f;
    gait_param.yaw_reference_ready = false;
    gait_param.t = 0.0f;
    gait_param.last_t = 0.0f;
    SetDogChangeAble(DISABLE);     // 动作完成前禁止切换状态
    gait_param.Walk_State = First; // 设置walk状态为第一次迈步
    Action_Param.Launch_Flag = Launch;
    GetTick();
    tick_start = Time_Points_Param.Now_Tick; // 获取当前时间
    // 力控行走从当前站高起步，每次进入 Walk 重新记录航向。
    if (Get_Now_Ctrl_State() == Force_Ctrl)
    {
        // [Codex 修改] 只在起步时切换周期，避免行走中改变相位。
        if (LOAD_POSTURE_ACTIVE)
            gait_param.term = Is_Low_Posture() ? low_period_s : (2.0f * step_slot_s);
        crawl_active = LOAD_POSTURE_ACTIVE && !Is_Low_Posture() && forward_gait == Crawl;
        if (crawl_active)
            crawl_enter(&gait_param);
        else
            crawl.paused = false;
        const Pos_motor pure_torque = {0};
        Change_Dog_Pitch_State(Follow_Dog);
        Set_All_Motor_Param(&pure_torque);
        return;
    }

    gait_param.term = 1.10f; // 从承重力控切回位控时恢复原周期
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
