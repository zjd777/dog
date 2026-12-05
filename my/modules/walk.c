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
// #include "A1_motor.h"
#include "pos_ctrl.h"

#define STAND_HEIGHT 0.2f
// [Codex 修改] 直行离线初值。起步时的支撑高度沿用 Keep 的站高。
#define STEP_LENGTH 0.08f
#define STEP_HEIGHT 0.015f
#define LOW_STEP_LENGTH 0.04f
#define LOW_STEP_HEIGHT 0.005f
//#define STEP_LENGTH 0.15f
//#define STEP_HEIGHT 0.05f

GaitParam gait_param = {
    .Leg_State = {Swing, Stance, Swing, Stance}, // 腿的状态
    .Walk_State = First,                         // walk状态
    .Dire = Front,
    .stance_height = STAND_HEIGHT,                                       // 站立高度(m)
    .step_length = {STEP_LENGTH, STEP_LENGTH, STEP_LENGTH, STEP_LENGTH}, // 步长(m)
    .step_height = STEP_HEIGHT,                                          // 步高(m)
                                                                         //    .step_height_down = 0.05,                                            // 支撑腿下沉步高
    .step_height_down = 0,                                               // 支撑腿下沉步高
    .std_step_length = STEP_LENGTH,                                      // 标准步长,方便赋值(m)

    .swing_percent = 0.99f, // 摆动相百分比
    .term = 2.0f,          // 步态周期(s)
    .t = 0,                // 当前时间
    .last_t = 0,           // 暂存上次的时间,用于支撑摆动腿切换

    // [Codex 修改] 摆动和支撑先沿用起立的足端刚度与速度阻尼，首版直行不叠加支撑前馈。
    .VMC_Swing_Walk = {
        {.Kp_x = 100.0f, .Kd_x = 4.0f, .Kp_z = 100.0f, .Kd_z = 4.0f},
        {.Kp_x = 100.0f, .Kd_x = 4.0f, .Kp_z = 100.0f, .Kd_z = 4.0f},
        {.Kp_x = 100.0f, .Kd_x = 4.0f, .Kp_z = 100.0f, .Kd_z = 4.0f},
        {.Kp_x = 100.0f, .Kd_x = 4.0f, .Kp_z = 100.0f, .Kd_z = 4.0f},
    },

    .VMC_Stance_Walk = {
        {.Kp_x = 100.0f, .Kd_x = 4.0f, .Kp_z = 100.0f, .Kd_z = 4.0f},
        {.Kp_x = 100.0f, .Kd_x = 4.0f, .Kp_z = 100.0f, .Kd_z = 4.0f},
        {.Kp_x = 100.0f, .Kd_x = 4.0f, .Kp_z = 100.0f, .Kd_z = 4.0f},
        {.Kp_x = 100.0f, .Kd_x = 4.0f, .Kp_z = 100.0f, .Kd_z = 4.0f},
    },

    .VMC_Euler_Walk = {0.0035, 0.000005, 0.5}, //
    .Yaw_max = 0.05,
    .Posctrl_Stance = {0, 0.04, 1.5},
    .Posctrl_Swing = {0, 0.04, 1.5},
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
//步态函数，原并联的支撑相，摆动相，贝塞尔曲线
void gait(uint8_t legid, GaitParam *gait_param, action_param *Action_Param, Euler *Euler_Angle, float t)
{
    // [Codex 修改] 原来的逐腿分支合并为摆动和支撑两段。四腿共用向前为正的 X，按对角组选择相位时间。
    // 站高是正距离，传给轨迹的支撑面 Z 取负值。
    if (legid > 3)
        return;

    const Point start = Action_Param->Init_Pos[legid];
    const float half_step = gait_param->step_length[legid] * 0.5f;
    const float ground_z = -gait_param->stance_height;
    const float half_cycle = 0.5f * gait_param->term;
    const float duration = half_cycle * gait_param->swing_percent;
    const bool first_pair = legid == Leg_Front_Right || legid == Leg_Rear_Left;

    // 贝塞尔局部 Z 向下，抬脚传负偏移，下压传正偏移。
    if (gait_param->Leg_State[legid] == Swing)
    {
        const float lift = Is_Low_Posture() ? LOW_STEP_HEIGHT : gait_param->step_height;
        Bezier(legid, start.x, start.z, half_step, ground_z,
               -lift, 0, ground_z, duration,
               first_pair ? t : t - half_cycle, &gait_param->VMC_Swing_Walk[legid]);
    }
    else if (gait_param->Leg_State[legid] == Stance)
    {
        Bezier_Stance(legid, start.x, start.z, -half_step, ground_z,
                      gait_param->step_height_down, 0, ground_z, duration,
                      first_pair ? t - half_cycle : t, &gait_param->VMC_Stance_Walk[legid]);
    }
}

/*// 目标位置采用当前位置累加一个步长还是初始位置加n个步长
// 如果有某一条腿偏离预定位置过多怎么办
// 写一个复位回原始keep状态的函数
// 支撑相的腿应该始终位于什么地方,启动时的单独位移差?
*/
//控制四条腿行走的函数
void Walk_Away(GaitParam *gait_param, action_param *Action_Param, Euler *Euler_Angle, float t)
{
    // [Codex 修改] 首拍和跨过半周期边界时，重新记录四脚起点。
    gait_param->last_t = gait_param->t;
    gait_param->t = fmodf(t, gait_param->term);

    SetDogChangeAble(DISABLE);
    // [Codex 修改] 收步走完整个周期，进入下一轮摆动前交给 Keep。
    if (gait_param->Walk_State == Stop && gait_param->t < gait_param->last_t)
    {
        Action_Param->Launch_Flag = Finish;
        ChangeDogState(Keep);
        SetDogChangeAble(ENABLE);
        return;
    }
    const float half_cycle = 0.5f * gait_param->term;
    const bool first_pair_swings = gait_param->t < half_cycle;
    const bool last_first_pair_swung = gait_param->last_t < half_cycle;
    if (gait_param->Walk_State == First || first_pair_swings != last_first_pair_swung)
    {
        gait_param->Leg_State[Leg_Front_Right] = first_pair_swings ? Swing : Stance;
        gait_param->Leg_State[Leg_Rear_Left] = gait_param->Leg_State[Leg_Front_Right];
        gait_param->Leg_State[Leg_Rear_Right] = first_pair_swings ? Stance : Swing;
        gait_param->Leg_State[Leg_Front_Left] = gait_param->Leg_State[Leg_Rear_Right];
        if (gait_param->Walk_State == First)
            gait_param->Walk_State = Later;

        const float length = Is_Low_Posture() ? LOW_STEP_LENGTH : gait_param->std_step_length;
        const float step = gait_param->Dire == Back ? -length : length;
        for (uint8_t i = 0; i < 4; ++i)
        {
            Get_Now_Pos_Spd(i);
            Action_Param->Init_Pos[i] = leg[i].Foot.p;
            gait_param->step_length[i] = step;
        }
    }

    gait(0, gait_param, Action_Param, Euler_Angle, gait_param->t);
    gait(1, gait_param, Action_Param, Euler_Angle, gait_param->t);
    gait(2, gait_param, Action_Param, Euler_Angle, gait_param->t);
    gait(3, gait_param, Action_Param, Euler_Angle, gait_param->t);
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

static float tick_start = 0; // 动作的开始时间(s)

void walk_enter()
{
    gait_param.t = 0.0f;
    gait_param.last_t = 0.0f;
    SetDogChangeAble(DISABLE);     // 动作完成前禁止切换状态
    gait_param.Walk_State = First; // 设置walk状态为第一次迈步
    Action_Param.Launch_Flag = Launch;
    GetTick();
    tick_start = Time_Points_Param.Now_Tick; // 获取当前时间
//    Yaw_Reset(&Euler_Angle);
    // Change_Dog_Pitch_State(Follow_Ground);
    // [Codex 修改] 力控直行从当前站高起步，避免进入 Walk 时切换支撑面高度。
    if (Get_Now_Ctrl_State() == Force_Ctrl)
    {
        const Pos_motor pure_torque = {0};
        gait_param.stance_height = Is_Low_Posture() ? -Action_Param.squat_z[Leg_Front_Right] :
                                                    Action_Param.stand_height[Leg_Front_Right];
        Change_Dog_Pitch_State(Follow_Dog);
        Set_All_Motor_Param(&pure_torque);
        return; // Walk_Away 的首拍会读取四腿的实际足端。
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
