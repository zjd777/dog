/*
 * 工程文件说明（注释整理，不修改程序逻辑）
 * 文件：Corgi_for_ROBOCON/corgi/My/action.c
 * 作用：基础动作与状态机回调。
 * 用途：组织起立、下蹲、保持等动作；依赖原腿模型、动作参数和电机接口。
 * 主要符号（节选）：Stand_Up、Squat_Down、Cross_leg、Keep_All_Leg、Keep_One_Leg、Abs_Diff_Judge、Judge_Keep_State。
 * 依赖：action.h、timer.h、imu.h、delay_DWT.h、pos_ctrl.h、A1_motor.h。
 * 注意：仅统一编码并补注释，不修复原算法、通信、超时或安全联锁问题；移植前按当前硬件检查依赖。
 * 编码：UTF-8；原作者、版权声明和自动生成标记保留。
 */
/*
 * 文件：action.c
 * 用途：基础动作与状态回调。
 * 说明：实现启动、保持、蹲下、站立和跨腿动作，并提供对应状态的进入、运行和退出回调。
 */
#include "action.h"
#include "walk.h"
// #include "timer.h"
#include "imu.h"
#include "delay_DWT.h"
#include "pos_ctrl.h"
// #include "A1_motor.h"
#include "pos_ctrl.h"

action_param Action_Param = {

    // 全状态通用参数
    .Launch_Flag = Launch,
    .Init_Pos = {{0, 0, 0},
                 {0, 0, 0},
                 {0, 0, 0},
                 {0, 0, 0}},
    // Keep状态参数
    .Max_Diff = 0.030f, // X 轴及悬空 Z 轴的到位误差上限（m）
    .VMC_Stance_Keep = {foot_pd, foot_pd, foot_pd, foot_pd},
    .Posctrl_keep = {0},
    .keep_type = 0,

    // Stand状态参数
    // [Codex 修改] 直立目标 287 mm，10 kg 四脚均载时估算承重高度约 262 mm。
    .stand_height = {0.287f, 0.287f, 0.287f, 0.287f},
    .stand_tm = 4.0f, // 起立时间（s）
    .VMC_Swing_Stand = {foot_pd, foot_pd, foot_pd, foot_pd},
    .Posctrl_stand = {0},

    // Squat状态参数;
    .squat_x = {squat_x_m, squat_x_m, squat_x_m, squat_x_m},
    .squat_z = {-0.195f, -0.222f, -0.222f, -0.195f},
    .squat_tm = 2.5f, // 下蹲时间（s）
    .VMC_Swing_Squat = {foot_pd, foot_pd, foot_pd, foot_pd},
    .Posctrl_Squat = {.kp = 0.1f, .kw = 2.0f},
};

static float tick_start = 0; // 动作的开始时间(s)
static bool low_posture;
bool posture_timed_out = false; // 超时进入 Keep 后仍保持原目标，不能把超时当成到位。
static Point keep_after_walk[4];
static int stand_trim_ticks; // 静站补偿的渐入拍数，起步或下蹲前退回 0
static const int rise_ticks = 200; // 3 ms 一拍，共 600 ms
static int support_ticks; // 起立后单独渐入右侧支撑高度，起步时保留
static float stand_roll_m;  // 右倾为正，右腿伸长、左腿缩短
static bool release_stand;

bool Is_Low_Posture(void)
{
    return low_posture;
}

static void Track_Posture_Line(float t, float tm, const float x[4], const float z[4], const PD gains[4])
{
    // 三次插值让起立和下蹲的起点、终点速度均为零。
    const float u = tm > 0.0f ? fminf(fmaxf(t / tm, 0.0f), 1.0f) : 1.0f;
    const float progress = u * u * (3.0f - 2.0f * u);
    const float rate = tm > 0.0f ? 6.0f * u * (1.0f - u) / tm : 0.0f;
    for (uint8_t i = 0; i < 4; ++i)
    {
        const Point start = Action_Param.Init_Pos[i];
        Point position = line_Generator(i, start.x, start.z, x[i], z[i], 1.0f, progress);
        Point velocity = {(x[i] - start.x) * rate, 0.0f, (z[i] - start.z) * rate};
        Get_Now_Pos_Spd(i);
        Coordinate_Transform(&position, &leg[i].Foot_Target.p, Euler_Angle.Pitch, &leg[i], i);
        Coordinate_Transform(&velocity, &leg[i].Foot_Target.v, Euler_Angle.Pitch, &leg[i], i);
        Apply_Foot_Target_Force(&leg[i], &gains[i]);
    }
}

static void capture_posture_start(void)
{
    // 承重时沿用 Keep 目标，避免把仍在支撑的 PD 位置误差突然清零。
    const bool from_hold = STAND_LOAD_TEST && GetLastDogState() == Keep;
    for (uint8_t i = 0; i < 4; ++i)
    {
        Get_Now_Pos_Spd(i);
        Euler_Update(&Euler_Angle);
        Point *start = from_hold ? &leg[i].Foot_Target.p : &leg[i].Foot.p;
        Coordinate_Transform(start, &Action_Param.Init_Pos[i], -Euler_Angle.Pitch, &leg[i], i);
    }
    Action_Param.Launch_Flag = Run;
}

/**
 * @brief 从上电时的开始位置到站立位置
 * @param t：当前时间(s)
 * @param tm：动作持续时间(s)
 * @param h：站立高度(足端到限位的距离)
 */
void Stand_Up(float t, float tm, float *h)
{
    // [Codex 修改] 力控和位控的起立终点都取 -h[i]，位控贝塞尔的竖直偏移也按每条腿的站高换向。
    if (Action_Param.Launch_Flag == Launch)
    {
        capture_posture_start();
    }
    else if (Get_Now_Ctrl_State() == Force_Ctrl)
    {
        // 原力控调用留作对照，原先只在 t <= tm 时执行。
        // line(0, Action_Param.Init_Pos[0].x, Action_Param.Init_Pos[0].z, 0, -h[0], tm, t, &Action_Param.VMC_Swing_Stand[0]);
        // line(1, Action_Param.Init_Pos[1].x, Action_Param.Init_Pos[1].z, 0, -h[1], tm, t, &Action_Param.VMC_Swing_Stand[1]);
        // line(2, Action_Param.Init_Pos[2].x, Action_Param.Init_Pos[2].z, 0, -h[2], tm, t, &Action_Param.VMC_Swing_Stand[2]);
        // line(3, Action_Param.Init_Pos[3].x, Action_Param.Init_Pos[3].z, 0, -h[3], tm, t, &Action_Param.VMC_Swing_Stand[3]);

        const float x[4] = {stand_x_m, stand_x_m, stand_x_m, stand_x_m};
        const float z[4] = {-h[0], -h[1], -h[2], -h[3]};
        Track_Posture_Line(t, tm, x, z, Action_Param.VMC_Swing_Stand);
    }
    else
    {
        if (t <= tm)
        {
            // 旧动作参数以腿0、1为基准，腿2、3对应本机左侧。
            if (Get_Now_Ctrl_State() == Pos_Ctrl) // 位控
            {
                Bezier_Pos(0, Action_Param.Init_Pos[0].x, Action_Param.Init_Pos[0].z, 0, -h[0], 0.05f, 0.068f, -(0.05f + h[0]) / 2.0f, tm, t);
                Bezier_Pos(1, Action_Param.Init_Pos[1].x, Action_Param.Init_Pos[1].z, 0, -h[1], 0.05f, 0.068f, -(0.05f + h[1]) / 2.0f, tm, t);
                Bezier_Pos(2, Action_Param.Init_Pos[2].x, Action_Param.Init_Pos[2].z, 0, -h[2], 0.05f, -0.068f, -(0.05f + h[2]) / 2.0f, tm, t);
                Bezier_Pos(3, Action_Param.Init_Pos[3].x, Action_Param.Init_Pos[3].z, 0, -h[3], 0.05f, -0.068f, -(0.05f + h[3]) / 2.0f, tm, t);
            }
        }
        else
        {
            SetDogChangeAble(ENABLE);
            Action_Param.Launch_Flag = Finish;
        }
    }
}

/**
 * @brief 从当前姿态平滑移动到下蹲目标
 * @param t：当前时间(s)
 * @param tm：动作持续时间(s)
 * @param x,z：各腿相对髋轴的目标坐标（m）
 */
void Squat_Down(float t, float tm, float *x, float *z)
{
    if (Action_Param.Launch_Flag == Launch)
    {
        capture_posture_start();
    }
    else if (Get_Now_Ctrl_State() == Force_Ctrl)
    {
        Track_Posture_Line(t, tm, x, z, Action_Param.VMC_Swing_Squat);
    }
    else
    {
        if (t <= tm)
        {
            // 旧动作参数以腿0、1为基准，腿2、3对应本机左侧。
            if (Get_Now_Ctrl_State() == Pos_Ctrl) // 位控
            {
                line_Pos(0, Action_Param.Init_Pos[0].x, Action_Param.Init_Pos[0].z, x[0], z[0], tm, t);
                line_Pos(1, Action_Param.Init_Pos[1].x, Action_Param.Init_Pos[1].z, x[1], z[1], tm, t);
                line_Pos(2, Action_Param.Init_Pos[2].x, Action_Param.Init_Pos[2].z, x[2], z[2], tm, t);
                line_Pos(3, Action_Param.Init_Pos[3].x, Action_Param.Init_Pos[3].z, x[3], z[3], tm, t);
            }
        }
        else
        {
            SetDogChangeAble(ENABLE);
            Action_Param.Launch_Flag = Finish;
        }
    }
}

struct crslg_time
{
		float dvd_time;
		float sit_time;
		float clc_time;
		float wtdw_time;
} Crslg_time = {1, 1, 1, 1}; // 时间初始化

void Cross_leg(float t)
{

//    /*
//    思路：四个时间段，五个时间节点
//    t0 = 0                                  开始
//    t1 = t0 + dvd_time (divide 分开)         |
//    t2 = t1 + sit_time (后腿缩短，前腿伸长)  |
//    t3 = t2 + clc_time (click 点一下台阶)   \|/
//    t4 = t3 + wtdw_time (withdraw 腿收回)   结束
//    */
//    float t1 = Crslg_time.dvd_time;
//    float t2 = t1 + Crslg_time.sit_time;
//    float t3 = t2 + Crslg_time.clc_time;
//    float t4 = t3 + Crslg_time.wtdw_time;

//    if (Action_Param.Launch_Flag == Launch)
//    {
//        for (int i = 0; i <= 3; i++)
//        {
//            Get_Now_Pos_Spd(i);
//            Euler_Update(&Euler_Angle);
//            Coordinate_Transform(&leg[i].Foot.p, &Action_Param.Init_Pos[i], -Euler_Angle.Pitch, &leg[i], i);
//        }
//        Action_Param.Launch_Flag = Run;
//    }
//    else
//    {
//        if (t <= t1)
//        { // 腿前后分开站立
//            line(0, Action_Param.Init_Pos[0].x, Action_Param.Init_Pos[0].z, 0.1f,  Action_Param.Init_Pos[0].z, Crslg_time.dvd_time, t, &Action_Param.VMC_Swing_Stand[0]);
//            line(1, Action_Param.Init_Pos[1].x, Action_Param.Init_Pos[1].z, -0.1f, Action_Param.Init_Pos[1].z, Crslg_time.dvd_time, t, &Action_Param.VMC_Swing_Stand[1]);
//            line(2, Action_Param.Init_Pos[2].x, Action_Param.Init_Pos[2].z, -0.1f, Action_Param.Init_Pos[2].z, Crslg_time.dvd_time, t, &Action_Param.VMC_Swing_Stand[2]);
//            line(3, Action_Param.Init_Pos[3].x, Action_Param.Init_Pos[3].z, 0.1f,  Action_Param.Init_Pos[3].z, Crslg_time.dvd_time, t, &Action_Param.VMC_Swing_Stand[3]);
//        }
//        else if ((t > t1) && (t <= t2))
//        { // 后腿缩短，前腿伸长
//            line(0, 0.1f,  Action_Param.Init_Pos[0].z, 0.1f,  0.2f,  Crslg_time.sit_time, t - t1, &Action_Param.VMC_Swing_Stand[0]);
//            line(1, -0.1f, Action_Param.Init_Pos[1].z, -0.1f, 0.15f, Crslg_time.sit_time, t - t1, &Action_Param.VMC_Swing_Stand[1]);
//            line(2, -0.1f, Action_Param.Init_Pos[2].z, -0.1f, 0.15f, Crslg_time.sit_time, t - t1, &Action_Param.VMC_Swing_Stand[2]);
//            line(3, 0.1f,  Action_Param.Init_Pos[3].z, 0.1f,  0.2f,  Crslg_time.sit_time, t - t1, &Action_Param.VMC_Swing_Stand[3]);
//        }
//        else if ((t > t2) && (t <= t3))
//        {
//            Bezier(0, 0.1f, 0.2f, 0.3f, 0.13f, 0.2f, 0, 0, Crslg_time.clc_time, t - t2, &Action_Param.VMC_Swing_Stand[0]);
//            // line(0, 0.1f, 0.2f, 0.1f, 0.2f, Crslg_time.clc_time, t - t2, &Action_Param.VMC_Swing_Stand[0]);
//            line(1, -0.1f, -0.1f, -0.1f, -0.1f, Crslg_time.clc_time, t - t2, &Action_Param.VMC_Swing_Stand[1]);
//            line(2, 0.1f, -0.1f, 0.1f, -0.1f, Crslg_time.clc_time, t - t2, &Action_Param.VMC_Swing_Stand[2]);
//            line(3, -0.1f, 0.2f, -0.1f, 0.2f, Crslg_time.clc_time, t - t2, &Action_Param.VMC_Swing_Stand[3]);
//        }
//        else if ((t > t3) && (t <= t4))
//        {
//            Bezier(0, 0.3f, 0.13f, Action_Param.Init_Pos[0].x, Action_Param.Init_Pos[0].z, 0.2f, 0, 0, Crslg_time.wtdw_time, t - t3, &Action_Param.VMC_Swing_Stand[0]);
//            // line(0, 0.1f, 0.2f, 0.1f, 0.2f, Crslg_time.wtdw_time, t - t3, &Action_Param.VMC_Swing_Stand[0]);
//            line(1, -0.1f, -0.1f, Action_Param.Init_Pos[1].x, Action_Param.Init_Pos[1].z, Crslg_time.wtdw_time, t - t3, &Action_Param.VMC_Swing_Stand[1]);
//            line(2, 0.1f, -0.1f, Action_Param.Init_Pos[2].x, Action_Param.Init_Pos[2].z, Crslg_time.wtdw_time, t - t3, &Action_Param.VMC_Swing_Stand[2]);
//            line(3, -0.1f, 0.2f, Action_Param.Init_Pos[3].x, Action_Param.Init_Pos[3].z, Crslg_time.wtdw_time, t - t3, &Action_Param.VMC_Swing_Stand[3]);
//        }
//        else
//        {
//            SetDogChangeAble(ENABLE);
//            Action_Param.Launch_Flag = Finish;
//        }
//    }
}


void Keep_All_Leg(float X0, float X1, float X2, float X3, float Z0, float Z1, float Z2, float Z3, const PD *Stance)
{
    Point p[4] = {{X0, 0, Z0},
                  {X1, 0, Z1},
                  {X2, 0, Z2},
                  {X3, 0, Z3}};

    Coordinate_Transform(&p[0], &leg[0].Foot_Target.p, Euler_Angle.Pitch, &leg[0], 0);
    Coordinate_Transform(&p[1], &leg[1].Foot_Target.p, Euler_Angle.Pitch, &leg[1], 1);
    Coordinate_Transform(&p[2], &leg[2].Foot_Target.p, Euler_Angle.Pitch, &leg[2], 2);
    Coordinate_Transform(&p[3], &leg[3].Foot_Target.p, Euler_Angle.Pitch, &leg[3], 3);

    if (Get_Now_Ctrl_State() == Force_Ctrl)
    {
        for (int i = 0; i < 4; i++)
        {
            Get_Now_Pos_Spd(i);
            // [Codex 修改] 保持使用固定足端，清掉上一动作的目标速度。
            leg[i].Foot_Target.v = (Point){0};
            Apply_Foot_Target_Force(&leg[i], &Stance[i]);
        }
    }
    else
    {
        for (int i = 0; i < 4; i++)
        {
            Get_Now_Pos_Spd(i);
            Foot_Convert_To_Motor(&leg[i].const_param, &leg[i].Foot_Target, &leg[i].Pctrl.Joint_Target, &leg[i].Pctrl.Motor_Target);
            Set_Motor_Target_Pos(&leg[i]);
        }
    }
}

void Keep_One_Leg(uint8_t legid, float X, float Z, PD *Stance)
{
    Point p = {X, 0, Z};

    Coordinate_Transform(&p, &leg[legid].Foot_Target.p, Euler_Angle.Pitch, &leg[legid], legid);

//    if (Get_Now_Ctrl_State() == Force_Ctrl)
//    {
        Get_Now_Pos_Spd(legid);
        PD_Control(&Stance[legid], &leg[legid].Foot_Target.p, &leg[legid].Foot.p, &leg[legid].VMC_Output_Force);
        VMC_Jacobi_Matrix(&leg[legid], &leg[legid].const_param, &leg[legid].VMC_Output_Force, &leg[legid].Motor_Torque);
        Set_Motor_Target_Torque(&leg[legid]);
//    }
//    else
//    {
//        Get_Now_Pos_Spd(legid);
//        Foot_Convert_To_Motor(&leg[legid].const_param, &leg[legid].Foot_Target, &leg[legid].Pctrl.Joint_Target, &leg[legid].Pctrl.Motor_Target);
//        Set_Motor_Target_Pos(&leg[legid]);
//    }
}

bool Abs_Diff_Judge(float a, float b, float Max_Diff)
{
    bool state = false;
    float Diff = fabs(a - b);
    if (Diff >= Max_Diff)
        state = false;
    else if (Diff < Max_Diff)
        state = true;
    return state;
}

// [Codex 修改] Watch 查看最近一次到位检查，位 0~3 为各腿 X 超差，位 4~7 为 Z 超差。
volatile uint8_t keep_error_mask;

bool Judge_Keep_State(void)
{
    // [Codex 修改] 仅承重行走回到 Keep 后再起步时放宽误差，首次起步和姿态验收不变。
    const bool restart = LOAD_POSTURE_ACTIVE && GetNowDogState() == Keep && GetLastDogState() == Walk;
    // 再起步先把坐标转成 mm 再求差，避免 -30 mm 和 -65 mm 用米相减时略小于 35 mm。
    const float scale = restart ? 1000.0f : 1.0f;
    const float x_limit = restart ? 35.0f : Action_Param.Max_Diff;
    const float z_limit = restart ? 20.0f : (LOAD_POSTURE_ACTIVE ? 0.015f : Action_Param.Max_Diff);
    uint8_t errors = 0U;
    for (uint8_t i = 0; i < 4; ++i)
    {
        const Point target = leg[i].Foot_Target.p;
        float expected_z = target.z;
        if (LOAD_POSTURE_ACTIVE)
        {
            // 承重时按期望实际高度验收，PD 目标中的静差补偿不计入误差（m）。
            const bool front = i == Leg_Front_Right || i == Leg_Front_Left;
            // [Codex 修改] 直立验收跟随设定站高，沿用原 27 mm 承重静差。
            expected_z = low_posture ? (front ? -0.170f : -0.200f)
                                     : -Action_Param.stand_height[i] + 0.027f;
        }
        if (!Abs_Diff_Judge(leg[i].Foot.p.x * scale, target.x * scale, x_limit))
            errors |= 1U << i;
        if (!Abs_Diff_Judge(leg[i].Foot.p.z * scale, expected_z * scale, z_limit))
            errors |= 1U << (i + 4U);
    }
    keep_error_mask = errors;
    return errors == 0U;
}

////void Cross_Leg(uint8_t legid, float up, float s, float down, float t) // 跨腿
////{

////    float up_t = 1;     // 竖直向上运动时间(s)
////    float s_t = 1;      // 水平运动时间(s)
////    float down_t = 0.7; // 竖直向下运动时间(s)
////    static Point target_p[4];
////    if (t == 0) // 通过Get_Target_Position()函数得到足端运动的目标位置
////    {
////        for (uint8_t i = 0; i < 4; i++)
////        {
////            target_p[i] = Get_Target_Position(i);
////        }
////    }
////    int8_t direction = 1;
////    if (legid == 2 || legid == 3)
////    {
////        direction = -1;
////    }

////    if (t <= up_t) // 竖直向上运动
////    {
////        line(legid, direction * target_p[legid].x, target_p[legid].y,
////             direction * target_p[legid].x, target_p[legid].y - up, up_t, t);
////    }
////    else if ((t > up_t) && (t <= (up_t + s_t))) // 水平运动
////    {
////        line(legid, direction * target_p[legid].x, target_p[legid].y - up,
////             (direction * target_p[legid].x + s), target_p[legid].y - up, s_t, t - up_t);
////    }
////    else if ((t > up_t + s_t) && (t <= (up_t + s_t + down_t))) // 竖直向下运动
////    {
////        line(legid, (direction * target_p[legid].x + s), target_p[legid].y - up,
////             (direction * target_p[legid].x + s), target_p[legid].y - up + down, down_t, t - up_t - s_t);
////    }
////    else if (t > (up_t + s_t + down_t))
////    {
////        SetDogChangeAble(ENABLE);
////    }
////}

/* ---------------------------------------状态机----------------------------------------- */

/* ---------------------------------------启动------------------------------------------ */
// [Codex 修改] 恢复参考工程的空 Start 回调，由外部提交 Stand 请求。
// 原工程strat为空，什么都没写  11.17
void start_enter(void)
{
}
void start_run(void)
{
}

void start_exit(void)
{
}

/* ---------------------------------------保持------------------------------------------ */
void keep_enter()
{
    stand_trim_ticks = 0;
    stand_roll_m = 0.0f;
    release_stand = false;
    support_ticks = GetLastDogState() == Walk && !low_posture ? rise_ticks : 0;
    // [Codex 修改] 保持沿用起立的机身坐标和纯力矩模式。
    Change_Dog_Pitch_State(Follow_Dog);
    Set_All_Motor_Param(&Action_Param.Posctrl_keep);
    if (GetLastDogState() == Walk)
    {
        // 承重或回中后延续末端目标，避免突然清掉位置纠偏力。
        for (uint8_t i = 0; i < 4; ++i)
        {
            if (LOAD_POSTURE_ACTIVE || gait_param.Walk_State == WalkCentering)
                keep_after_walk[i] = leg[i].Foot_Target.p;
            else
            {
                Get_Now_Pos_Spd(i);
                keep_after_walk[i] = leg[i].Foot.p;
            }
        }
    }
}
extern float data2send[10];

// 直立承重保持和行走共用，起立轨迹与实测到位判据仍用原站姿基准。
float Upright_Support_Z(uint8_t id)
{
    if (LOAD_POSTURE_ACTIVE && (id == Leg_Front_Right || id == Leg_Rear_Right))
        return -0.300f;
    return -Action_Param.stand_height[id];
}

// 起步只撤掉 IMU 调平，保留右腿加长量。
bool Release_Stand_Trim(void)
{
    release_stand = true;
    return stand_trim_ticks == 0 && (support_ticks == 0 || support_ticks == rise_ticks);
}

// 正值表示右倾，静站和 Crawl 共用 ±0.5° 死区。姿态过期时两者各自平滑退回零。
float Roll_Level_Error_Deg(void)
{
    if (!IMU_IsAttitudeFresh())
        return 0.0f;
    const float roll = Euler_Angle.Roll;
    return copysignf(fmaxf(fabsf(roll) - 0.5f, 0.0f), roll);
}

static float update_stand_trim(void)
{
    // TIM3 每拍 3 ms，200 拍渐入，退出时每拍退 5 格，最多 120 ms。
    if (support_ticks < rise_ticks)
        ++support_ticks;
    if (release_stand)
        stand_trim_ticks = stand_trim_ticks > 5 ? stand_trim_ticks - 5 : 0;
    else if (stand_trim_ticks < rise_ticks)
        ++stand_trim_ticks;
    release_stand = false;
    // 静站只改 PD 目标高度，死区外每度 1 mm，单侧限 8 mm。
    const float target = fmaxf(-0.008f, fminf(0.008f, Roll_Level_Error_Deg() * 0.001f));
    stand_roll_m += 0.05f * (target - stand_roll_m);
    return (float)stand_trim_ticks / rise_ticks;
}

// 直立 Keep 的右前、右后目标为 315 mm。左倾时允许缩短，右倾时不再额外伸长。
static float right_keep_z(uint8_t id, float base_z, float dz)
{
    const float progress = (float)support_ticks / rise_ticks;
    return base_z + progress * (Upright_Support_Z(id) - base_z) - fminf(dz, 0.0f);
}

void keep_run()
{
    // [Codex 修改] 正常保持沿用起立增益，避免切换时纠偏力突变。
    const PD *gains = low_posture ? Action_Param.VMC_Stance_Keep : Action_Param.VMC_Swing_Stand;
    const bool level = LOAD_POSTURE_ACTIVE && !low_posture && !posture_timed_out &&
                       (GetLastDogState() == Walk || (GetLastDogState() == Stand && Action_Param.keep_type == 0));
    const float share = level ? update_stand_trim() : 0.0f;
    const float dz = share * stand_roll_m;

    if (GetLastDogState() == Walk)
    {
        Keep_All_Leg(keep_after_walk[0].x, keep_after_walk[1].x, keep_after_walk[2].x, keep_after_walk[3].x,
                     right_keep_z(0, keep_after_walk[0].z, dz), right_keep_z(1, keep_after_walk[1].z, dz),
                     keep_after_walk[2].z + dz, keep_after_walk[3].z + dz,
                     gains);
        SetDogChangeAble(ENABLE);
        return;
    }
    if (low_posture)
    {
        Keep_All_Leg(Action_Param.squat_x[0], Action_Param.squat_x[1], Action_Param.squat_x[2], Action_Param.squat_x[3],
                     Action_Param.squat_z[0], Action_Param.squat_z[1], Action_Param.squat_z[2], Action_Param.squat_z[3],
                     gains);
        SetDogChangeAble(ENABLE);
        return;
    }
    // [Codex 修改] 两种保持方式都用负 Z 站高；按实测 X 保持时，左侧两腿直接沿用各自的 X。
    if (Action_Param.keep_type == 0)
    {
        Keep_All_Leg(stand_x_m, stand_x_m, stand_x_m, stand_x_m,
                     right_keep_z(0, -Action_Param.stand_height[0], dz), right_keep_z(1, -Action_Param.stand_height[1], dz),
                     -Action_Param.stand_height[2] + dz, -Action_Param.stand_height[3] + dz,
                     gains);
        SetDogChangeAble(ENABLE);
    }
		else if(Action_Param.keep_type == 1)
		{
			for (int i = 0; i <= 3; i++)
			{
					Get_Now_Pos_Spd(i);
					Coordinate_Transform(&leg[i].Foot.p, &Action_Param.Init_Pos[i], -Euler_Angle.Pitch, &leg[i], i);
			}
			Keep_All_Leg(Action_Param.Init_Pos[0].x,  Action_Param.Init_Pos[1].x, 
									Action_Param.Init_Pos[2].x, Action_Param.Init_Pos[3].x,
									 -Action_Param.stand_height[0], -Action_Param.stand_height[1],
										 -Action_Param.stand_height[2], -Action_Param.stand_height[3], gains);
			SetDogChangeAble(ENABLE);
		}
}

static void finish_posture_if_ready(float elapsed, float duration)
{
    static float reached_since;
    if (elapsed < duration)
    {
        reached_since = 0.0f;
        return;
    }

    // 轨迹结束后四腿须连续到位 200 ms，任一轴超差就重新计时，最多等 2 s。
    if (!Judge_Keep_State())
        reached_since = 0.0f;
    else if (reached_since == 0.0f)
        reached_since = elapsed;

    const bool reached = reached_since > 0.0f && elapsed >= reached_since + 0.2f;
    if (!reached && elapsed < duration + 2.0f)
        return;

    posture_timed_out = !reached;
    Action_Param.Launch_Flag = Finish;
    ChangeDogState(Keep);
    SetDogChangeAble(ENABLE);
}

/* ---------------------------------------下蹲----------------------------------------- */
void squat_enter()
{
    // [Codex 修改] 下蹲与起立共用机身坐标和纯力矩控制。
    low_posture = true;
    Change_Ctrl_State(Force_Ctrl);
    Action_Param.Launch_Flag = Launch;
    SetDogChangeAble(DISABLE); // 动作完成前禁止切换状态
    GetTick();
    Change_Dog_Pitch_State(Follow_Dog);
    tick_start = Time_Points_Param.Now_Tick; // 获取当前时间
    Set_All_Motor_Param(&Action_Param.Posctrl_keep);
}

void squat_run() // 执行动作
{
    GetTick();
    const float t = Time_Points_Param.Now_Tick - tick_start;
    Squat_Down(t, Action_Param.squat_tm, Action_Param.squat_x, Action_Param.squat_z);
    finish_posture_if_ready(t, Action_Param.squat_tm);
}

/* ---------------------------------------站立------------------------------------------ */

void stand_enter(void) // 切换到stand状态时执行一次
{
    // [Codex 修改] 首次四腿起立使用机身坐标，电机内置 K_p/K_w 置零。
    low_posture = false;
    Change_Ctrl_State(Force_Ctrl);

    Action_Param.Launch_Flag = Launch;
    SetDogChangeAble(DISABLE); // 动作完成前禁止切换状态
    GetTick();
    tick_start = Time_Points_Param.Now_Tick; // 获取当前时间
    Set_All_Motor_Param(&Action_Param.Posctrl_stand);
    Change_Dog_Pitch_State(Follow_Dog);
}
void stand_run(void) // 执行动作
{
    GetTick();
    float t = Time_Points_Param.Now_Tick - tick_start;
    Stand_Up(t, Action_Param.stand_tm, Action_Param.stand_height);
    finish_posture_if_ready(t, Action_Param.stand_tm);
}

void stand_exit(void)
{
}

/* ---------------------------------------跨腿------------------------------------------ */
void crossleg_enter()
{
    if (leg[0].ctrl_state == Pos_Ctrl)
    {
        Change_Ctrl_State(Force_Ctrl);
    }

    Action_Param.Launch_Flag = Launch;
    SetDogChangeAble(DISABLE); // 动作完成前禁止切换状态
    GetTick();
    tick_start = Time_Points_Param.Now_Tick; // 获取当前时间
    Change_Dog_Pitch_State(Follow_Ground);
}

void crossleg_run()
{
    GetTick();
    float t = Time_Points_Param.Now_Tick - tick_start;
    Cross_leg(t);
}


