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

// ===== 四脚起立参数，开关见 action.h 的 STAND_LOAD_TEST =====
static const float preload_time_s = 2.0f; // 仅从 Start 起立且开启前馈时预加载
static const float preload_ratio = 0.80f; // 预加载至每腿 -17.2 N

// 起立、下蹲、保持共用。刚度单位 N/m，阻尼单位 N·s/m。
#if LOAD_POSTURE_ACTIVE
static const PD posture_pd = {
    .Kp_x = 400.0f, .Kd_x = 12.0f,
    .Kp_z = 600.0f, .Kd_z = 16.0f,
    // 按整机 9.2 kg、每条活动腿 0.22 kg 估算，Z 向上为正，单位 N/腿，未实测。
    .Feedforward_z = STAND_FEEDFORWARD_ENABLE ? -21.5f : 0.0f,
};
#else
static const PD posture_pd = {
    .Kp_x = suspended_kp, .Kd_x = 8.0f,
    .Kp_z = suspended_kp, .Kd_z = suspended_kd_z,
    .Feedforward_z = 0.0f,
};
#endif

action_param Action_Param = {

    // 全状态通用参数
    .Launch_Flag = Launch,
    .Init_Pos = {{0, 0, 0},
                 {0, 0, 0},
                 {0, 0, 0},
                 {0, 0, 0}},
    // Keep状态参数
    .Max_Diff = 0.030f, // 起立、下蹲到位要求每条腿 X、Z 误差均小于 30 mm
    .VMC_Stance_Keep = {posture_pd, posture_pd, posture_pd, posture_pd},
    .Posctrl_keep = {0, 0, 0},
		.keep_type = 0,
		
    // Stand状态参数
//    .stand_height = {0.2, 0.2, 0.2, 0.2},
		.stand_height = {0.30f, 0.30f, 0.30f, 0.30f}, // [Codex 修改] 髋轴到足端球心的竖直距离，单位 m。

    .stand_tm = 3.0f, // 起立时间（s），不含预加载
    .VMC_Swing_Stand = {posture_pd, posture_pd, posture_pd, posture_pd},
    .Posctrl_stand = {0, 0, 0},

    // Squat状态参数;
    // 低姿态髋轴到足端球心 15 cm，Z 向上为正。
    .squat_x = {0},
    .squat_z = {-0.15f, -0.15f, -0.15f, -0.15f},
    .squat_tm = 4.0f,
    .VMC_Swing_Squat = {
        {400, 1000, 0.5, 4000, 4000, 0.5, 0, 0},
        {400, 1000, 0.5, 4000, 4000, 0.5, 0, 0},
        {400, 1000, 0.5, 4000, 4000, 0.5, 0, 0},
        {400, 1000, 0.5, 4000, 4000, 0.5, 0, 0},
    },
    .Posctrl_Squat = {0, 0.1, 2},
};

static float tick_start = 0; // 动作的开始时间(s)
static float stand_preload_s; // 本次起立的预加载时长，姿态切换和悬空时为 0
static bool low_posture;
bool posture_timed_out = false; // 超时进入 Keep 后仍保持原目标，不能把超时当成到位。
static Point keep_after_walk[4];

bool Is_Low_Posture(void)
{
    return low_posture;
}

// 三次插值在两端的变化率均为零，u 为 0～1 的时间进度。
static float posture_progress(float u)
{
    return u * u * (3.0f - 2.0f * u);
}

static void Track_Posture_Line(float t, float tm, float preload_s, const float x[4], const float z[4], const PD gains[4])
{
    // 预加载期间位置进度和目标速度保持为零，随后用完整的 tm 秒移动。
    const float motion_t = fmaxf(t - preload_s, 0.0f);
    const float u = tm > 0.0f ? fminf(motion_t / tm, 1.0f) : 1.0f;
    const float progress = posture_progress(u);
    const float rate = tm > 0.0f ? 6.0f * u * (1.0f - u) / tm : 0.0f;
    // 已承重的姿态切换全程保持四脚前馈。悬空配置的基础前馈为零。
    float feedforward_scale = 1.0f;
    if (preload_s > 0.0f)
        feedforward_scale = t < preload_s ? preload_ratio * posture_progress(t / preload_s)
                                         : preload_ratio + (1.0f - preload_ratio) * progress;
    for (uint8_t i = 0; i < 4; ++i)
    {
        const Point start = Action_Param.Init_Pos[i];
        Point position = line_Generator(i, start.x, start.z, x[i], z[i], 1.0f, progress);
        Point velocity = {(x[i] - start.x) * rate, 0.0f, (z[i] - start.z) * rate};
        Get_Now_Pos_Spd(i);
        Coordinate_Transform(&position, &leg[i].Foot_Target.p, Euler_Angle.Pitch, &leg[i], i);
        Coordinate_Transform(&velocity, &leg[i].Foot_Target.v, Euler_Angle.Pitch, &leg[i], i);
        Apply_Foot_Target_Force(&leg[i], &gains[i], feedforward_scale);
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

        const float x[4] = {0};
        const float z[4] = {-h[0], -h[1], -h[2], -h[3]};
        Track_Posture_Line(t, tm, stand_preload_s, x, z, Action_Param.VMC_Swing_Stand);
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
 * @brief 从当前位置到上电前的初始位置
 * @param t：当前时间(s)
 * @param tm：动作持续时间(s)
 * @param x,z：起始
 */
void Squat_Down(float t, float tm, float *x, float *z)
{
    if (Action_Param.Launch_Flag == Launch)
    {
        capture_posture_start();
        for (uint8_t i = 0; i < 4; ++i)
            x[i] = Action_Param.Init_Pos[i].x;
    }
    else if (Get_Now_Ctrl_State() == Force_Ctrl)
    {
        Track_Posture_Line(t, tm, 0.0f, x, z, Action_Param.VMC_Stance_Keep);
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


void Keep_All_Leg(float X0, float X1, float X2, float X3, float Z0, float Z1, float Z2, float Z3, const PD *Stance,
                  float feedforward_scale)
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
            Apply_Foot_Target_Force(&leg[i], &Stance[i], feedforward_scale);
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

bool Judge_Keep_State(void)
{
    // 下蹲沿用进入动作时各腿的实测 X，起立才要求 X 回零。
    for (uint8_t i = 0; i < 4; ++i)
    {
        Point target = low_posture
            ? (Point){Action_Param.squat_x[i], 0, Action_Param.squat_z[i]}
            : (Point){0, 0, -Action_Param.stand_height[i]};
        Point body_target = {0};
        Coordinate_Transform(&target, &body_target, Euler_Angle.Pitch, &leg[i], i);
        if (!Abs_Diff_Judge(leg[i].Foot.p.x, body_target.x, Action_Param.Max_Diff) ||
            !Abs_Diff_Judge(leg[i].Foot.p.z, body_target.z, Action_Param.Max_Diff))
            return false;
    }
    return true;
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
    // [Codex 修改] 保持沿用起立的机身坐标和纯力矩模式。
    Change_Dog_Pitch_State(Follow_Dog);
    Set_All_Motor_Param(&Action_Param.Posctrl_keep);
    if (GetLastDogState() == Walk)
    {
        // 回中后保持末端目标，避免跟踪误差变成新的站姿偏移。其他停止仍锁存实测位置。
        for (uint8_t i = 0; i < 4; ++i)
        {
            if (gait_param.Walk_State == WalkCentering)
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

void keep_run()
{
    // [Codex 修改] 正常保持沿用起立增益，避免切换时纠偏力突变。
    const PD *gains = low_posture ? Action_Param.VMC_Stance_Keep : Action_Param.VMC_Swing_Stand;

    if (GetLastDogState() == Walk)
    {
        Keep_All_Leg(keep_after_walk[0].x, keep_after_walk[1].x, keep_after_walk[2].x, keep_after_walk[3].x,
                     keep_after_walk[0].z, keep_after_walk[1].z, keep_after_walk[2].z, keep_after_walk[3].z,
                     gains, 0.0f);
        SetDogChangeAble(ENABLE);
        return;
    }
    if (low_posture)
    {
        Keep_All_Leg(Action_Param.squat_x[0], Action_Param.squat_x[1], Action_Param.squat_x[2], Action_Param.squat_x[3],
                     Action_Param.squat_z[0], Action_Param.squat_z[1], Action_Param.squat_z[2], Action_Param.squat_z[3],
                     gains, 1.0f);
        SetDogChangeAble(ENABLE);
        return;
    }
    // [Codex 修改] 两种保持方式都用负 Z 站高；按实测 X 保持时，左侧两腿直接沿用各自的 X。
    if (Action_Param.keep_type == 0)
    {
        Keep_All_Leg(0, 0, 0, 0,
                     -Action_Param.stand_height[0], -Action_Param.stand_height[1],
                     -Action_Param.stand_height[2], -Action_Param.stand_height[3],
                     gains, 1.0f);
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
										 -Action_Param.stand_height[2], -Action_Param.stand_height[3], gains, 1.0f);
			SetDogChangeAble(ENABLE);
		}
}

static void finish_posture_if_ready(float elapsed, float duration)
{
    if (elapsed < duration)
        return;

    // 轨迹结束后最多再等 2 秒。截止拍已到位时按正常完成处理。
    const bool reached = Judge_Keep_State();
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
    // 仅从 Start 解锁时建立支撑，从低姿态恢复站立不重复加载。
    stand_preload_s = (posture_pd.Feedforward_z != 0.0f && GetLastDogState() == Start)
                      ? preload_time_s : 0.0f;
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
    finish_posture_if_ready(t, stand_preload_s + Action_Param.stand_tm);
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


