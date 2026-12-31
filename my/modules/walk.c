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

// [Codex 修改] 直行总步长 12 cm，前后端点各偏离中心 6 cm。
#define step_length_m 0.12f
// [Codex 修改] 下蹲承重直行总步长 80 mm，前后各 40 mm。
static const float low_step_length_m = 0.080f;
#define step_height_m 0.050f // 直立前腿步高（m）
// [Codex 修改] 承重下蹲抬脚 20 mm，基准为半周期开始时实测足高。
static const float low_step_height_m = 0.020f;
static const float rear_step_height_m = 0.050f; // 直立后腿步高（m）
// [Codex 修改] 承重直立半周期 600 ms：卸载 90、摆动 360、恢复 150 ms。
static const float normal_period_s = 1.20f;
static const float normal_unload_s = 0.090f;
static const float normal_recover_s = 0.150f;
// [Codex 修改] 直立摆动首 40 ms 只抬脚，末 50 ms 只落脚。
static const float lift_only_s = 0.040f;
static const float land_only_s = 0.050f;
// [Codex 修改] 承重下蹲半周期 550 ms：卸载 120、摆动 270、恢复 160 ms。
static const float low_period_s = 1.10f;
static const float low_unload_s = 0.120f;
static const float low_recover_s = 0.160f;
static const float stop_hold_s = 0.20f; // 停步保持沿用原时长，不随卸载缩短
// 已有 PD 静差承担四脚站立载荷，只补对角支撑时增加的部分（N）。
static const float front_support_z = -21.0f;
static const float rear_support_z = -30.0f;
static float swing_ground_z[4]; // 半周期开始时实测的 Z，供卸载、摆动和落脚使用（m）

// [Codex 修改] 直立承重前进默认 Crawl。可在 Keep 时通过 Watch 将 forward_gait 切回 Trot。
volatile Gait forward_gait = Crawl;
static bool crawl_active;
static const float crawl_slot_s = 0.600f; // 每条腿占一个时段，一轮 2.4 s
static const float crawl_transfer_s = 0.120f; // 卸载和恢复各 120 ms
// [Codex 修改] Crawl 相对卸载前实测脚高起摆，右前单独抬高到 40 mm，其余三腿保持 35 mm。
static const float crawl_step_height_m = 0.035f;
static const float crawl_rf_step_height_m = 0.040f;
// [Codex 修改] Crawl 前脚先抬 40 ms、前摆 240 ms、最后 80 ms 只落脚。
static const float crawl_front_land_s = 0.080f;
// [Codex 修改] 右前首摆实测少走 67.5 - 55.9 = 11.6 mm。设为 0 可撤销补偿。
static const float crawl_rf_extra_m = 0.0116f;
static const float crawl_weight_n = 10.0f * 9.81f;
static const float crawl_hip_span_m = 0.43874f;
static const float crawl_track_m = 0.326f;
// 四髋中心为原点，前、左为正。前后位置暂按站姿脚印中心估算。
static const float crawl_com_x_m = -0.065f;
// 右偏 18.6 mm，尚未称重标定。设为 0 恢复左右等分。
static const float crawl_com_y_m = -0.0186f;
static const float crawl_roll_n_per_deg = 0.9f; // 横滚超出死区后，每度向低侧转移的力（N）
static const float crawl_roll_limit_n = 3.0f;   // 单侧总调节量，不是每条腿各加一份
static const float crawl_load_gain = 0.25f;     // 只修正部分承重偏差，保留 PD 刚度
static const float crawl_trim_limit_n = 3.0f;   // 每条支撑腿的承重修正上限（N）

// 力控转向：摇杆指定机头朝向，IMU 测出还差多少度，再调整左右腿的步长。
// [Codex 修改] 120 mm 步长的航向纠偏试验值，换腿时更新。
#define yaw_kp_m_per_deg  0.004f // 每度单侧修正 4 mm
static const float crawl_yaw_limit_m = 0.030f; // Crawl 单侧步长最多修正 30 mm
static const float trot_yaw_limit_m = 0.020f;
static const float stick_deadband_deg = 3.0f; // 摇杆偏角在 ±3° 内，目标为起步朝向

// [Codex 修改] 行走两相独立调参：刚度 N/m，阻尼 N·s/m；静态起立、保持和下蹲使用 foot_pd。
#if LOAD_POSTURE_ACTIVE
// 摆动相参数：提高抬脚时 Z 方向的跟踪刚度。
static const PD walk_swing_pd = {
    .Kp_x = 750.0f, .Kd_x = 7.0f,
    .Kp_z = 1300.0f, .Kd_z = 16.0f, // 摆动腿提高 Z 跟踪刚度
};
// 支撑相参数：X 方向刚度可根据蹬地效果单独调整。
static const PD walk_stance_pd = {
    .Kp_x = 750.0f, .Kd_x = 7.0f,
    .Kp_z = 1100.0f, .Kd_z = 16.0f,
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
    .step_height = step_height_m,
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
// [Codex 修改] 支撑和直立摆动的 X 首尾各用 60 ms 平滑变速，中间匀速。
static const float x_ramp_s = 0.060f;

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

// [Codex 修改] 两种直立步态共用。Z 走完整摆动，X 留出垂直起落时间。
static void upright_swing(uint8_t id, float x0, float x1, float z, float lift, float duration, float t,
                          float land_s)
{
    const WalkX swing_x = {x0, x1, lift_only_s, duration - lift_only_s - land_s};
    foot *target = &leg[id].Foot_Target;
    target->p = bezier_trajectory(id, x0, z, x1, z, -lift, 0, z, duration, t, &target->v);
    walk_x_target(&swing_x, t, &target->p, &target->v);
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

// [Codex 修改] 跟踪支撑或换载中的足端目标，使用完整 X/Z 目标速度；静止保持时传零速度。
static void hold_walk_foot(GaitParam *params, uint8_t id, Point target, Point velocity, const PD *gains)
{
    params->Leg_State[id] = Stance;
    Get_Now_Pos_Spd(id);
    leg[id].Foot_Target.p = target;
    leg[id].Foot_Target.v = velocity;
    Apply_Foot_Target_Force(&leg[id], gains);
}

// [Codex 修改] 单腿步态：半周期内先换载、再摆动、最后恢复承重。
// swing_pair 表示本半周期计划摆动的一组腿，卸载结束后才进入摆动。
static void gait(uint8_t legid, GaitParam *gait_param, const Point start, bool swing_pair,
                 float phase_time, float half_cycle, float unload_s, float center_x)
{
    // 两个端点相对行走中心各偏半个步长，倒退时步长为负。
    const bool low = Is_Low_Posture();
    const float recover_s = LOAD_POSTURE_ACTIVE && low ? low_recover_s : normal_recover_s;
    const float half_step = gait_param->step_length[legid] * 0.5f;
    const float ground_z = low ? Action_Param.squat_z[legid] : Upright_Support_Z(legid);
    const float end_time = half_cycle - recover_s; // 半周期内计划落脚时刻（s）
    const float duration = end_time - unload_s; // 摆动时长（s）
    const float motion_time = phase_time - unload_s; // 摆动开始后的局部时间（s）
    const float end_x = center_x + (swing_pair ? half_step : -half_step);
    const bool centering = gait_param->Walk_State == WalkCentering;
    const bool before = phase_time < unload_s;
    const bool transferring = before || phase_time >= end_time; // 半周期首尾换载阶段
    const bool front = legid == Leg_Front_Right || legid == Leg_Front_Left;
    const bool unloading = LOAD_POSTURE_ACTIVE && swing_pair;
    const float path_z = unloading ? swing_ground_z[legid] : ground_z;
    PD gains = swing_pair ? gait_param->VMC_Swing_Walk[legid] : gait_param->VMC_Stance_Walk[legid];

    // 首段从 0 增至 1，末段从 1 退至 0。使用本拍副本，前馈不带入下一相。
    const float u = transferring ? (before ? phase_time / unload_s : (half_cycle - phase_time) / recover_s) : 1.0f;
    const float share = u * u * (3.0f - 2.0f * u);
    if (swing_pair && transferring)
        gains = transfer_gains(gait_param, legid, share);
    if (LOAD_POSTURE_ACTIVE && !swing_pair)
    {
        gains.Feedforward_z = (front ? front_support_z : rear_support_z) * share;
    }

    gait_param->feedforward_z[legid] = gains.Feedforward_z;
    if (!transferring && (swing_pair || centering))
    {
        // [Codex 修改] 首摆从保持目标出发，后续从上一段支撑的终点出发。
        // 贝塞尔曲线的局部 Z 向下，因此抬脚高度传负值。
        const float start_x = centering ? start.x : stance_x[legid].end_x;
        gait_param->Leg_State[legid] = swing_pair ? Swing : Stance;
        float lift = front ? gait_param->step_height : rear_step_height_m;
        if (low)
            lift = LOAD_POSTURE_ACTIVE ? low_step_height_m : 0.005f; // 悬空仍抬 5 mm
        if (unloading && !low && !centering)
        {
            Get_Now_Pos_Spd(legid);
            upright_swing(legid, start_x, end_x, path_z, lift, duration, motion_time, land_only_s);
            Apply_Foot_Target_Force(&leg[legid], &gains);
            return;
        }
        Bezier(legid, start_x, unloading ? path_z : start.z, end_x, path_z,
               swing_pair ? -lift : gait_param->step_height_down, 0, path_z, duration, motion_time, &gains);
        return;
    }

    Point target;
    Point velocity = {0};
    if (transferring)
    {
        target = before ? start : (Point){end_x, 0.0f, ground_z};
        if (unloading)
        {
            // 先释放站立静差，计划落脚后反向恢复；目标速度取同一插值的导数。
            const float dz = path_z - target.z;
            target.z += dz * share;
            // [Codex 修改] 恢复段 u 递减，速度按对应时长求导，供阻尼项使用。
            velocity.z = dz * 6.0f * u * (1.0f - u) / (before ? unload_s : -recover_s);
        }
    }
    else
    {
        // 支撑腿 Z 仍跟踪原曲线，X 由整段支撑轨迹接管。
        target = bezier_trajectory(legid, start.x, start.z, end_x, path_z,
                                   gait_param->step_height_down, 0, path_z,
                                   duration, motion_time, &velocity);
    }
    if (!centering)
    {
        // 只在摆动结束后的首拍重建支撑曲线，起摆前保留上一段轨迹。
        if (swing_pair && !before && gait_param->Leg_State[legid] == Swing)
        {
            // 计划落脚时确定下一次支撑的前后端点，途中不随换相或航向修正跳变。
            stance_x[legid] = (WalkX){end_x, center_x - half_step,
                                       gait_param->t - phase_time + end_time,
                                       gait_param->term - duration};
        }
        // 支撑跨越周期边界时补上一个周期。
        float t = gait_param->t;
        if (t < stance_x[legid].start_t)
            t += gait_param->term;
        walk_x_target(&stance_x[legid], t, &target, &velocity);
    }
    hold_walk_foot(gait_param, legid, target, velocity, &gains);
}

static float tick_start = 0; // 行走计时起点（s），跨周期等待回中时暂停推进步态。

// [Codex 修改] Crawl：同侧后腿先迈、前腿再迈，左右交替。每次只释放一脚。
static const LegId crawl_order[] = {Leg_Rear_Right, Leg_Front_Right, Leg_Rear_Left, Leg_Front_Left};
static float walk_yaw_correction(Euler *euler);
static struct
{
    uint8_t slot;       // crawl_order 下标
    uint8_t lead_in;    // 剩余排脚次数，齐脚起步 2 次，Trot 错脚时 4 次
    uint32_t slot_start_tick; // 本段起始 DWT 计数
    float start_x[4];   // 本时段四脚保持目标，髋系 m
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
    float shift_x;      // 换载期四脚共同的髋系 X 偏移，摆动时保持，落脚后收回（m）
    float align;        // 从 Trot 错脚起步时，第二侧两脚之间每段的移重量（m）
    bool staggered;
    bool paused;        // 已到四脚换载边界，等待回中确认或继续
} crawl;

// [Codex 修改] 同侧共用航向修正比例，右前的额外行程在 crawl_targets 单独处理。
static float crawl_travel(uint8_t id, float distance)
{
    const bool right = id == Leg_Front_Right || id == Leg_Rear_Right;
    return distance * (right ? 1.0f + crawl.right_ratio : 1.0f - crawl.right_ratio);
}

// 右偏质心靠近两条对角边。右后起摆前机身前移，右前起摆前机身后移。
// 对角边在质心 Y 处的交点争取留 11 mm 纵向余量，实际调平量由三足分载限制。
static float crawl_support_shift(uint8_t id)
{
    if (id != Leg_Rear_Right && id != Leg_Front_Right)
        return 0.0f;
    const bool rear = id == Leg_Rear_Right;
    const int right = rear ? Leg_Front_Right : Leg_Rear_Right;
    const int left = rear ? Leg_Rear_Left : Leg_Front_Left;
    const float sign = rear ? -1.0f : 1.0f;
    const float w = 0.5f - crawl_com_y_m / crawl_track_m;
    // 抬后腿时起摆最不利，抬前腿时落脚前最不利。
    const float travel = crawl.before + (rear ? 0.0f : crawl.during);
    const float xr = crawl.start_x[right] - crawl_travel(right, travel) - sign * 0.5f * crawl_hip_span_m;
    const float xl = crawl.start_x[left] - crawl_travel(left, travel) + sign * 0.5f * crawl_hip_span_m;
    const float edge = w * xr + (1.0f - w) * xl;
    const float lag = w * (leg[right].Foot.p.x - crawl.start_x[right]) +
                      (1.0f - w) * (leg[left].Foot.p.x - crawl.start_x[left]);
    const float gap = sign * (edge - crawl_com_x_m) + fminf(0.0f, sign * lag);
    return sign * fminf(0.021f, fmaxf(0.0f, 0.011f - gap));
}

// d=15 mm。稳态一脚从落地到下次离地，另外三次摆动走 3d，
// 两次同侧换腿各走 d/2，两次换侧各走 2d，合计 8d=120 mm。
static void crawl_plan_slot(GaitParam *params)
{
    const uint8_t id = crawl_order[crawl.slot];
    const bool rear = id == Leg_Rear_Right || id == Leg_Rear_Left;
    const float d = params->std_step_length / 8.0f;
    // Trot 错脚时支撑斜边更长，首次换侧两段各多移 3 mm，补足横向余量。
    const float extra = crawl.staggered ? 0.2f * d : 0.0f;
    crawl.ground_z = leg[id].Foot.p.z;
    // 换腿时前馈已退到零，不沿用上一支撑组合的出力偏差。
    for (int i = 0; i < 4; ++i)
        crawl.trim_n[i] = 0.0f;
    crawl.contact_since_s = -1.0f;
    crawl.blocked_height = 0.0f;
    // 起步先锁航向，排脚期保留原三角形。进入正常循环后再差动。
    const float correction = walk_yaw_correction(&Euler_Angle);
    // ±30 mm 直接反向会让右腿摆动时质心越过支撑边。每次换腿最多向新方向推进
    // 20 mm，换向时可立即归零，避免继续朝旧方向纠偏。
    const float yaw_step = 0.020f;
    if (crawl.lead_in)
        crawl.yaw_delta = 0.0f;
    else if (correction > 0.0f)
        crawl.yaw_delta = fminf(correction, fmaxf(0.0f, crawl.yaw_delta + yaw_step));
    else
        crawl.yaw_delta = fmaxf(correction, fminf(0.0f, crawl.yaw_delta - yaw_step));
    params->yaw_correction_m = crawl.yaw_delta; // [Codex 修改] 排脚时记录实际采用的 0
    crawl.right_ratio = params->std_step_length > 0.0f ? crawl.yaw_delta / params->std_step_length : 0.0f;
    crawl.before = rear ? d : 0.25f * d;
    crawl.during = d;
    crawl.after = rear ? 0.25f * d : d;
    // 落点和支撑后移用同一比例，稳态围绕站姿中心对称伸缩。
    crawl.landing_x = stand_x_m + crawl_travel(id, 4.0f * d);
    if (crawl.lead_in && crawl.staggered && crawl.lead_in <= 2)
    {
        // Trot 停步后两对角脚一前一后。第二侧排脚时，四脚着地再找正，
        // 使接下来要迈的后脚正好在中心后 4d，避免额外迈出一个超长步。
        crawl.during = 0.0f;
        if (rear)
        {
            crawl.before += extra;
            crawl.after = crawl.align;
            crawl.landing_x = stand_x_m + 2.5f * d + 2.0f * crawl.align;
        }
        else
            crawl.before = crawl.align;
    }
    else if (crawl.lead_in && rear)
    {
        // 齐脚直接起摆时质心落在斜边上。先前移 d，再摆后脚，为同侧前脚留出支撑余量。
        const float edge = 0.5f * (crawl.start_x[id - 1] + crawl.start_x[id + 1]);
        crawl.before = fmaxf(0.0f, edge - stand_x_m + d);
        crawl.during = 0.0f;
        crawl.after = crawl.staggered ? 0.0f : -0.5f * d;
        const uint8_t far_front = id == Leg_Rear_Right ? Leg_Front_Left : Leg_Front_Right;
        const float far_x = crawl.start_x[far_front] - crawl.before - stand_x_m;
        // 下次抬前腿时，支撑斜边的 X 中点要在质心前 d + extra。
        crawl.landing_x = stand_x_m + 2.0f * (d + extra + crawl.after) - far_x;
        crawl.align = 0.5f * (2.0f * d - far_x);
    }
    else if (crawl.lead_in)
    {
        // 首个前脚落下前不再前移，避免未迈的另一侧两脚过度后伸。
        crawl.before = crawl.during = 0.0f;
        if (crawl.staggered)
        {
            crawl.after += extra;
            crawl.landing_x = stand_x_m + 1.5f * d + 2.0f * (crawl.align + extra);
        }
    }
    const float lift_x = crawl.start_x[id] - crawl_travel(id, crawl.before);
    crawl.shift_x = crawl_support_shift(id);
    // 差动极值反向时，上一步的脚位也会影响本步行程。
    crawl.landing_x = fminf(crawl.landing_x, lift_x + 0.150f);
    if (id == Leg_Front_Right)
    {
        // [Codex 修改] 直接前移落点。偏航反向切换时只使用原离线验收 150 mm 内的余量。
        crawl.rf_extra = fminf(crawl_rf_extra_m, fmaxf(0.0f, .150f - (crawl.landing_x - lift_x)));
        crawl.landing_x += crawl.rf_extra;
    }
    params->step_length[id] = crawl.landing_x - lift_x;
}

static void crawl_enter(GaitParam *params)
{
    crawl.roll_n = 0.0f;
    // 回中后 Keep 沿用末拍目标时继续下一腿。经起立或其他步态后重新排脚。
    bool resume = crawl.paused;
    for (uint8_t i = 0; i < 4; ++i)
    {
        const float x = leg[i].Foot_Target.p.x;
        resume = resume && x == crawl.start_x[i];
        crawl.start_x[i] = x;
        params->feedforward_z[i] = 0.0f;
        params->step_length[i] = params->std_step_length;
    }
    if (!resume)
    {
        crawl.rf_extra = 0.0f;
        // 从 Trot 的错脚姿态出发时，选择支撑斜边更靠后的那一侧先抬后腿。
        const float right_edge = crawl.start_x[Leg_Front_Right] + crawl.start_x[Leg_Rear_Left];
        const float left_edge = crawl.start_x[Leg_Front_Left] + crawl.start_x[Leg_Rear_Right];
        crawl.slot = right_edge <= left_edge ? 0 : 2;
        const uint8_t far_front = crawl.slot == 0 ? Leg_Front_Left : Leg_Front_Right;
        crawl.staggered = crawl.start_x[far_front] > stand_x_m;
        crawl.lead_in = crawl.staggered ? 4 : 2;
    }
    crawl.paused = false;
    crawl.slot_start_tick = Time_Points_Param.DWT_tick;
    params->term = 4.0f * crawl_slot_s;
    params->Walk_State = Later;
    crawl_plan_slot(params);
}

// 三支点竖直反力（N，向上为正）。左右足迹各在一条直线上，先平衡横滚，
// 再按实测前后力臂平衡俯仰。质心越过支撑边时只能退到边界，不能用负反力纠正。
static void crawl_loads(uint8_t swing, float roll_n, CrawlSupport *support)
{
    float *load = support->load_n;
    const bool right = swing == Leg_Front_Right || swing == Leg_Rear_Right;
    const uint8_t single = swing ^ 1U; // 同侧剩下的一只脚
    const uint8_t front = right ? Leg_Front_Left : Leg_Front_Right;
    const uint8_t rear = right ? Leg_Rear_Left : Leg_Rear_Right;
    const float half = 0.5f * crawl_hip_span_m;
    const float xs = leg[single].Foot.p.x + (single == Leg_Front_Right || single == Leg_Front_Left ? half : -half);
    const float xf = leg[front].Foot.p.x + half;
    const float xr = leg[rear].Foot.p.x - half;
    load[swing] = 0.0f;
    const float fraction = 0.5f + (right ? -crawl_com_y_m : crawl_com_y_m) / crawl_track_m;
    load[single] = crawl_weight_n * fraction;
    // 在质心 Y 处求对角边的 X，再把纵向距离投影到边的法线。
    const bool rear_swing = single == Leg_Front_Right || single == Leg_Front_Left;
    const float xd = rear_swing ? xr : xf;
    const float edge = fraction * xs + (1.0f - fraction) * xd;
    support->diagonal_margin_m = (rear_swing ? crawl_com_x_m - edge : edge - crawl_com_x_m)
                                * crawl_track_m / hypotf(crawl_track_m, xs - xd);
    const float other = crawl_weight_n - load[single];
    const float moment = crawl_weight_n * crawl_com_x_m - load[single] * xs - other * xr;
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
}

// 每条腿每 4 ms 先收髋、再收膝。三脚都有新配对才更新，跳过新髋配旧膝的半拍。
static bool crawl_load_errors(uint8_t swing, const float load[4], uint32_t now, float error[4])
{
    uint32_t knee_ms[4];
    for (uint8_t i = 0; i < 4; ++i)
    {
        if (i == swing) continue;
        const uint32_t hip_ms = motor_feedback_tick[2*i];
        knee_ms[i] = motor_feedback_tick[2*i + 1];
        if (now - hip_ms > 8U || knee_ms[i] - hip_ms > 2U || knee_ms[i] == crawl.last_pair_ms[i])
            return false;
        const Order torque = {motor[2*i].measure.T, motor[2*i + 1].measure.T};
        Point reaction;
        if (!Estimate_Foot_Reaction(&leg[i], &torque, &reaction))
            return false;
        // 反力向上为正，偏小则增加下压。直接比较总反力，避免扣错异步发送的前馈。
        error[i] = reaction.z - load[i];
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

static float crawl_support_ff(uint8_t i, float load, float share, float last_ff, const PD *gains)
{
    float ff = 0.25f * crawl_weight_n + crawl.trim_n[i] - load;
    if (ff > 0.0f)
    {
        // 右前摆动时左后曾被减载到接近零。仅用位置弹力中超过 5 N 的部分减载，保留速度阻尼。
        const float spring_n = gains->Kp_z * (leg[i].Foot.p.z - leg[i].Foot_Target.p.z);
        ff = fminf(ff, fmaxf(0.0f, spring_n - 5.0f));
    }
    // 换载和姿态修正合计每拍最多变化 1.08 N。
    return last_ff + fmaxf(-1.08f, fminf(1.08f, share * ff - last_ff));
}

// 换腿跨过时段边界时也从精确落点接续，不重复发送上一段末拍。
static float crawl_landed_x(uint8_t i)
{
    return i == crawl_order[crawl.slot] ? crawl.landing_x :
           crawl.start_x[i] - crawl_travel(i, crawl.before) - crawl_travel(i, crawl.during);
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

static void crawl_targets(GaitParam *params, float t)
{
    const uint8_t id = crawl_order[crawl.slot];
    const float duration = crawl_slot_s - 2.0f * crawl_transfer_s;
    const float land = crawl_slot_s - crawl_transfer_s;
    const bool before = t < crawl_transfer_s;
    const bool swing = !before && t < land;
    const float local = swing ? t - crawl_transfer_s : (before ? t : t - land);
    const float interval = swing ? duration : crawl_transfer_s;
    const float u = local / interval;
    const float s = u * u * (3.0f - 2.0f * u);
    const float ds = 6.0f * u * (1.0f - u) / interval;
    const float share = swing ? 1.0f : (before ? s : 1.0f - s);
    // 额外移重用五次插值，避免换载首尾与原轨迹的加速度峰值叠加。
    const float p = swing ? 1.0f : (before ? u : 1.0f - u);
    const float shift = crawl.shift_x * p*p*p * (10.0f + p * (6.0f*p - 15.0f));
    const float shift_v = crawl.shift_x * 30.0f * p*p * (1.0f-p)*(1.0f-p) *
                          (before ? 1.0f : -1.0f) / crawl_transfer_s;
    const float travel = swing ? crawl.during : (before ? crawl.before : crawl.after);
    const float roll = crawl_roll_n_per_deg * Roll_Level_Error_Deg();
    const float request = fmaxf(-crawl_roll_limit_n, fminf(crawl_roll_limit_n, roll));
    crawl.roll_n += 0.05f * (request - crawl.roll_n);
    params->support.shift_x_m = shift;
    crawl_loads(id, crawl.roll_n, &params->support);
    if (swing)
        crawl_update_trim(id, params->support.load_n);

    for (uint8_t i = 0; i < 4; ++i)
    {
        foot *target = &leg[i].Foot_Target;
        PD gains = params->VMC_Stance_Walk[i];
        params->Leg_State[i] = Stance;
        const float x0 = before ? crawl.start_x[i] :
                         (swing ? crawl.start_x[i] - crawl_travel(i, crawl.before) : crawl_landed_x(i));
        const float dx = crawl_travel(i, travel);
        target->p = (Point){x0 - dx * s, 0.0f, Upright_Support_Z(i)};
        target->v = (Point){-dx * ds, 0.0f, 0.0f};
        // [Codex 修改] 右前落地后，趁左后换腿在 600 ms 内消化补偿。
        // 若只改落点，下一轮起点也会前移，实际摆幅就会恢复到 120 mm。
        if (i == Leg_Front_Right && id == Leg_Rear_Left)
        {
            const float phase = t / crawl_slot_s;
            target->p.x -= crawl.rf_extra * phase * phase * (3.0f - 2.0f * phase);
            target->v.x -= crawl.rf_extra * 6.0f * phase * (1.0f - phase) / crawl_slot_s;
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
                params->Leg_State[i] = Swing;
                const bool front = i == Leg_Front_Right || i == Leg_Front_Left;
                const float lift = i == Leg_Front_Right ? crawl_rf_step_height_m : crawl_step_height_m;
                upright_swing(i, x0, crawl.landing_x, crawl.ground_z, lift,
                              duration, local, front ? crawl_front_land_s : land_only_s);
                if (front && u >= 0.70f)
                    crawl_front_descent(i, local);
            }
            else
            {
                // 首尾释放、恢复静差，目标速度使用同一插值的导数。
                // 受阻后从减速轨迹的实际终点接入原 120 ms 恢复段。
                const float dz = crawl.ground_z + 0.5f * crawl.blocked_height - target->p.z;
                target->p.z += dz * share;
                target->v.z = dz * (before ? ds : -ds);
            }
        }
        target->p.x += shift;
        target->v.x += shift_v;
        params->feedforward_z[i] = gains.Feedforward_z;
        Apply_Foot_Target_Force(&leg[i], &gains);
    }
}

// [Codex 修改] 普通回中、反向和切姿态只等当前脚恢复承重，不再等完整的四步。
static void crawl_run(GaitParam *params)
{
    for (uint8_t i = 0; i < 4; ++i)
        Get_Now_Pos_Spd(i);
    // 先取本段的周期差再转秒，避免长时间运行后浮点累计秒数丢失单拍精度。
    const uint32_t now = Time_Points_Param.DWT_tick;
    const uint32_t slot_ticks = (uint32_t)(SystemCoreClock * crawl_slot_s);
    if (crawl.paused && params->Walk_State == Later)
    {
        crawl.paused = false;
        crawl.slot_start_tick = now;
        crawl_plan_slot(params);
    }
    if (!crawl.paused && now - crawl.slot_start_tick >= slot_ticks)
    {
        for (uint8_t i = 0; i < 4; ++i)
            crawl.start_x[i] = crawl_landed_x(i) - crawl_travel(i, crawl.after);
        if (crawl_order[crawl.slot] == Leg_Rear_Left)
        {
            crawl.start_x[Leg_Front_Right] -= crawl.rf_extra;
            crawl.rf_extra = 0.0f;
        }
        crawl.slot = (crawl.slot + 1U) % 4U;
        if (crawl.lead_in)
            --crawl.lead_in;
        crawl.slot_start_tick += slot_ticks;
        crawl.paused = params->Walk_State != Later;
        if (crawl.paused)
            params->yaw_correction_m = 0.0f;
        if (!crawl.paused)
            crawl_plan_slot(params);
    }
    params->last_t = params->t;
    const float elapsed = crawl.paused ? 0.0f : (float)(now - crawl.slot_start_tick) / SystemCoreClock;
    params->t = crawl.slot * crawl_slot_s + elapsed;
    if (!crawl.paused)
    {
        crawl_targets(params, elapsed);
        return;
    }
    params->support = (CrawlSupport){0};
    for (uint8_t i = 0; i < 4; ++i)
    {
        const Point end = {crawl.start_x[i], 0.0f, Upright_Support_Z(i)};
        params->feedforward_z[i] = 0.0f;
        hold_walk_foot(params, i, end, (Point){0}, &params->VMC_Stance_Walk[i]);
    }
    if (params->Walk_State != WalkCenterPending)
    {
        ChangeDogState(Keep);
        SetDogChangeAble(ENABLE);
    }
}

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
    if (!gait_param.yaw_reference_ready)
    {
        walk_start_yaw_deg = euler->Yaw;
        gait_param.yaw_reference_ready = true;
    }

    // 例：起步朝向 20°，左斜推 30°，目标就是 50°。一直这样推，目标仍是 50°。
    // 保持前推并把左右打正，摇杆偏角变成 0°，目标就回到起步时的 20°。
    // [Codex 修改] Crawl 只保持起步航向，不读摇杆偏角。Trot 保留原转向。
    euler->Target_Yaw = walk_start_yaw_deg + (crawl_active ? 0.0f : walk_stick_angle_deg());

    // Target_Yaw 是目标，Yaw 是 IMU 实测。remainderf 取最短角差，例如 359° 到 1° 只差 +2°。
    const float error_deg = remainderf(euler->Target_Yaw - euler->Yaw, 360.0f);
    // 目标 50°、实测 47°，还需左转 3°，单侧修正量为 +0.012 m。
    const float delta = yaw_kp_m_per_deg * error_deg;
    const float limit = crawl_active ? crawl_yaw_limit_m : trot_yaw_limit_m;
    return fminf(limit, fmaxf(-limit, delta));
}

//控制四条腿行走的函数
void Walk_Away(GaitParam *gait_param, action_param *Action_Param, Euler *Euler_Angle, float t)
{
    if (crawl_active)
    {
        crawl_run(gait_param);
        return;
    }
    // [Codex 修改] 首拍和跨过半周期边界时，重新记录四脚起点。
    gait_param->last_t = gait_param->t;
    gait_param->t = fmodf(t, gait_param->term);

    SetDogChangeAble(DISABLE);
    // 完整步态周期结束时，取余后的时间从周期末回到接近 0，因此 t 小于 last_t。
    const bool cycle_ended = gait_param->t < gait_param->last_t;
    // 若此时摇杆回中还不足 150 ms，保持四脚落地，等待确认后再决定是否起步。
    const bool waiting = cycle_ended && gait_param->Walk_State == WalkCenterPending;
    if (cycle_ended && gait_param->Walk_State == Stop)
        Action_Param->Launch_Flag = Finish;
    if (waiting || Action_Param->Launch_Flag == Finish)
    {
        gait_param->yaw_correction_m = 0.0f;
        // 等待回中确认和停止时保持四脚的周期末目标。
        for (uint8_t i = 0; i < 4; ++i)
            hold_walk_foot(gait_param, i, leg[i].Foot_Target.p, (Point){0}, &gait_param->VMC_Stance_Walk[i]);
        if (waiting)
        {
            // 承重时冻结计时，重新推杆后保留完整的起步保持时间。
            tick_start += LOAD_POSTURE_ACTIVE ? gait_param->t : fmaxf(0.0f, gait_param->t - normal_unload_s);
            gait_param->t = gait_param->last_t;
        }
        else if (Is_Low_Posture() || gait_param->t >= stop_hold_s)
        {
            ChangeDogState(Keep);
            SetDogChangeAble(ENABLE);
        }
        return;
    }
    const float half_cycle = 0.5f * gait_param->term;
    const bool low_walk = LOAD_POSTURE_ACTIVE && Is_Low_Posture();
    const float unload_s = low_walk ? low_unload_s : normal_unload_s;
    const float center_x = low_walk ? squat_x_m : stand_x_m;
    if (cycle_ended && gait_param->Walk_State == WalkCenterRequested)
    {
        gait_param->yaw_correction_m = 0.0f;
        // [Codex 修改] 回中确认后走完整周期，直接保持末拍目标，取消额外半步回中。
        // gait_param->Walk_State = WalkCentering;
        // tick_start += t;
        // gait_param->t = 0.0f;
        ChangeDogState(Keep);
        SetDogChangeAble(ENABLE);
        return;
    }
    const bool centering = gait_param->Walk_State == WalkCentering;
    const bool first_half = gait_param->t < half_cycle;
    const bool was_first_half = gait_param->last_t < half_cycle;
    static bool a_first = true; // A 组为右前、左后；每次起步确定一次，行走中不换序。
    // ③ 起步和每个半周期更新一次步长，承重直立间隔 600 ms，下蹲 550 ms。
    const bool starting = gait_param->Walk_State == First;
    if (starting || first_half != was_first_half)
    {
        if (starting)
        {
            // [Codex 修改] 比较两组保持目标的 X 均值（省略除以 2）。
            // 前进时后方组先摆，倒退时前方组先摆；齐脚时仍由 A 组先摆。
            const float ax = leg[Leg_Front_Right].Foot_Target.p.x + leg[Leg_Rear_Left].Foot_Target.p.x;
            const float bx = leg[Leg_Rear_Right].Foot_Target.p.x + leg[Leg_Front_Left].Foot_Target.p.x;
            a_first = !LOAD_POSTURE_ACTIVE || (gait_param->Dire == Back ? ax >= bx : ax <= bx);
            gait_param->Walk_State = Later;
        }

        const float length = low_walk ? low_step_length_m : gait_param->std_step_length;
        // 前进步长为正，倒退为负。只有正常行走（Later）才转向，收步时不再加修正量。
        const float step = gait_param->Dire == Back ? -length : length;
        // [Codex 修改] 低姿态按标称步长比例缩放航向修正，80 mm 步长时单侧最多 10 mm。
        const float yaw_scale = low_walk ? low_step_length_m / step_length_m : 1.0f;
        const float correction = length != 0.0f && gait_param->Walk_State == Later ? walk_yaw_correction(Euler_Angle) * yaw_scale : 0.0f;
        gait_param->yaw_correction_m = correction; // [Codex 修改] 下蹲记录缩放后的修正
        for (uint8_t i = 0; i < 4; ++i)
        {
            // 承重时沿用上一拍目标，另存实测高度，避免换相瞬间清掉支撑力。
            Get_Now_Pos_Spd(i);
            Action_Param->Init_Pos[i] = (LOAD_POSTURE_ACTIVE || centering) ? leg[i].Foot_Target.p : leg[i].Foot.p;
            if (LOAD_POSTURE_ACTIVE)
                swing_ground_z[i] = leg[i].Foot.p.z;
            if (centering)
            {
                // 沿用周期末目标，先摆组抬回，另一组支撑回中。
                // 步长归零后，两组都回到当前姿态的行走中心。
                gait_param->step_length[i] = 0.0f;
                continue;
            }
            // 右腿（0、1）加修正量，左腿（2、3）减修正量。
            // 例：前进 120 mm，修正 +6 mm，右腿 126 mm、左腿 114 mm。
            // 倒退时同样加减：右腿 -114 mm、左腿 -126 mm，右腿少退。
            const bool right = i == Leg_Front_Right || i == Leg_Rear_Right;
            gait_param->step_length[i] = step + (right ? correction : -correction);
            if (starting)
            {
                // [Codex 修改] 承重首摆组卸载期间保持 X，齐脚时只摆半步。
                // 另一组从当前目标连续支撑到自己的起摆点，不强行回中。
                const bool first_pair = (i == Leg_Front_Right || i == Leg_Rear_Left) == a_first;
                const float start_x = Action_Param->Init_Pos[i].x;
                const float end_x = LOAD_POSTURE_ACTIVE && first_pair ? start_x
                                    : center_x - 0.5f * gait_param->step_length[i];
                stance_x[i] = (WalkX){start_x, end_x, 0.0f,
                                       unload_s + (first_pair ? 0.0f : half_cycle)};
            }
        }
    }

    const float phase_time = first_half ? gait_param->t : gait_param->t - half_cycle;
    const bool a_swings = first_half ? a_first : !a_first;
    for (uint8_t i = 0; i < 4; ++i)
    {
        const bool pair_a = i == Leg_Front_Right || i == Leg_Rear_Left;
        gait(i, gait_param, Action_Param->Init_Pos[i], pair_a == a_swings,
             phase_time, half_cycle, unload_s, center_x);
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
            gait_param.term = Is_Low_Posture() ? low_period_s : normal_period_s;
        crawl_active = LOAD_POSTURE_ACTIVE && !Is_Low_Posture() &&
                       gait_param.Dire == Front && forward_gait == Crawl;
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
