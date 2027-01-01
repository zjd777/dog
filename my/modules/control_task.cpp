/*
 * 工程文件说明（注释整理，不修改程序逻辑）
 * 文件：DM02_control-main/dm02_motor/User_File/task/control_task.cpp
 * 作用：原工程任务入口。
 * 用途：注册遥控并提供定时器控制分发；电机初始化/使能当前存在注释关闭的代码。
 * 主要符号（节选）：Task1ms_Callback、Task500us_Callback、Task25ns_Callback、control_task_init、control_task、HAL_TIM_PeriodElapsedCallback。
 * 依赖：control_task.h、math_support.h、motor_task.h、remote_control.h、tim.h。
 * 注意：仅统一编码并补注释，不修复原算法、通信、超时或安全联锁问题；移植前按当前硬件检查依赖。
 * 编码：UTF-8；原作者、版权声明和自动生成标记保留。
 */
#include "control_task.h"
#include "math_support.h"
#include "motor_task.h"
#include "remote_control.h"
#include "bsp_sbus.h"
#include "tim.h"
#include "imu.h"
#include "fsm.h"                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                              
#include "walk.h"
#include <math.h>
/**
 * @brief 1ms的回调函数
 * @return void
 */
 
bool control_system_init_bl;
static bool imu_enabled;

// CH5/SWA 高挡下蹲、中挡直立、低挡预留。CH6 为 SWB，CH2 为前后摇杆。
enum RemoteInput : uint8_t
{
    RemoteHold = 1U << 0,
    RemoteAllowWalk = 1U << 1,
    RemoteNormalPosture = 1U << 2,
    RemoteLowPosture = 1U << 3,
    RemoteForward = 1U << 4,
    RemoteBackward = 1U << 5,
};

static volatile uint8_t remote_input;

// 单腿和四足模式均锁存首次越界，遥控重新解锁不会清除。
volatile bool joint_limit_fault = false;
volatile uint8_t joint_fault_id = 255U; // 首个越界电机的通信 ID，255 表示无故障。
volatile float joint_fault_angle = 0.0f; // 越界时的关节角（度），膝角以大腿为基准。

bool joint_limits_ok(uint8_t first_leg, uint8_t end_leg)
{
    if (joint_limit_fault)
        return false;

    // Start 状态不执行动作，也要用标定后的最新反馈检查解锁姿态。
    for (uint8_t i = first_leg; i < end_leg; ++i)
    {
        Get_Now_Pos_Spd(i);
        const Order &angle = leg[i].Joint.Pos;
        const bool hip_out = angle.Alpha < HIP_MIN_RAD || angle.Alpha > HIP_MAX_RAD;
        const bool knee_out = angle.Beta < KNEE_MIN_RAD || angle.Beta > KNEE_MAX_RAD;
        if (hip_out || knee_out)
        {
            joint_fault_id = 2U * i + (hip_out ? 0U : 1U);
            joint_fault_angle = (hip_out ? angle.Alpha : angle.Beta) / CHANGE_TO_RADIAN;
            joint_limit_fault = true;
            capture_fault(Fault_JointLimit, joint_fault_id, 0U);
            return false;
        }
    }
    return true;
}

static uint8_t read_remote_input()
{
    if (!SBUS_IsOnline())
        return 0U;

    const int16_t swa = g_sbus_channels[4];
    const int16_t swb = g_sbus_channels[5];
    const int16_t stick = g_sbus_channels[1] - SBUS_MID;
    uint8_t input = 0U;
    if (swb == SBUS_LOW)
        input |= RemoteHold;
    else if (swb == SBUS_HIGH)
        input |= RemoteAllowWalk;

    if (swa == SBUS_HIGH)
        input |= RemoteLowPosture;
    else if (swa == SBUS_MID)
        input |= RemoteNormalPosture;

    if (stick >= SBUS_STICK_THRESHOLD)
        input |= RemoteForward;
    else if (stick <= -SBUS_STICK_THRESHOLD)
        input |= RemoteBackward;
    return input;
}

// SBUS 持续接收。仅在 Crawl 换腿边界取一次最新指令，直立且保持原方向才继续下一腿。
bool Crawl_Direction_Requested(bool backward)
{
    const uint8_t required = RemoteAllowWalk | RemoteNormalPosture | (backward ? RemoteBackward : RemoteForward);
    return (remote_input & required) == required;
}

// [Codex 修改] 状态请求与 DogFSM 在同一个 TIM3 节拍内处理。
static void update_remote_state()
{
    static bool armed = false;
    static bool saw_hold = false;
    static uint8_t last_posture; // 超时后只响应新拨入的 SWA 姿态，避免自动重试。
    static uint32_t last_stick_tick;

    const uint8_t input = remote_input;
    const bool hold = (input & RemoteHold) != 0U;
    const bool allow_walk = (input & RemoteAllowWalk) != 0U;
    const bool feedback_ready = motor_active_feedback_ready();
    if (!feedback_ready || !joint_limits_ok(0, 4) || (!hold && !allow_walk) || !SBUS_IsOnline())
    {
        if (armed || joint_limit_fault)
        {
            if (feedback_ready && !joint_limit_fault)
                capture_fault(SBUS_IsOnline() ? Fault_InvalidSWB : Fault_RemoteOffline, UINT8_MAX, 0U);
            const Pos_motor zero_gains = {};
            Set_All_Motor_Param(&zero_gains);
            for (uint8_t id = 0; id < MOTOR_COUNT; ++id)
                motor[id].target.T = 0.0f;
            control_output_commit(false);
            ResetDogFSM();
        }
        armed = false;
        saw_hold = false;
        return;
    }

    // 保护每拍执行，Crawl 的普通指令由步态在 600 ms 边界处理。
    if (GetNowDogState() == Walk && Is_Crawl_Active())
        return;

    const bool low_requested = (input & RemoteLowPosture) != 0U;
    const uint8_t posture = input & (RemoteNormalPosture | RemoteLowPosture);
    const bool posture_selected = posture != 0U;
    const bool posture_changed = posture != last_posture;
    last_posture = posture;
    const bool stick_moved = (input & (RemoteForward | RemoteBackward)) != 0U;
    if (!armed)
    {
        if (saw_hold && allow_walk && !stick_moved && posture_selected)
        {
            armed = true;
            control_output_commit(true); // 首次起立开始计时，等待标定和 Start 不计时
            ChangeDogState(Stand);
        }
        saw_hold = hold;
        return;
    }

    const uint32_t now = HAL_GetTick();
    if (stick_moved)
        last_stick_tick = now;

    const bool change_posture = posture_selected && low_requested != Is_Low_Posture();
    const dire_state direction = (input & RemoteBackward) != 0U ? Back : Front;
    // [Codex 修改] 直立和下蹲都允许在姿态到位后起步，行走中切换姿态仍先停步。
    const bool walk_requested = stick_moved && (!STAND_LOAD_TEST || allow_loaded_walk);
    switch (GetNowDogState())
    {
    case Keep:
        // 支撑不足停步后，持续推杆不能反复卸载同一只脚。切姿态仍可正常收步。
        if (gait_param.Walk_State == WalkSupportBlocked && !stick_moved)
            gait_param.Walk_State = Stop;
        // 超时保持期间摇杆不能起步，重新选择姿态并到位后恢复。
        if (posture_timed_out ? (posture_selected && posture_changed) : change_posture)
        {
            if (!Release_Stand_Trim())
                break;
            // joint_limits_ok 已在本拍刷新四腿实测位置。正常起立和同姿态重试不收步。
            if (LOAD_POSTURE_ACTIVE && change_posture && Posture_Step_Mask())
                ChangeDogState(AlignFeet);
            else
                ChangeDogState(low_requested ? Squat : Stand);
        }
        // 起步前撤掉静站横滚调平，再按原承重高度复查四腿到位。
        else if (!posture_timed_out && gait_param.Walk_State != WalkSupportBlocked &&
                 allow_walk && posture_selected && walk_requested &&
                 Release_Stand_Trim() && Judge_Keep_State())
        {
            Set_Walk_Dire(direction);
            ChangeDogState(Walk);
        }
        break;
    case Walk:
        // 已请求停步时交给步态处理。急停和反馈异常仍由前面的保护处理。
        if (gait_param.Walk_State == Stop)
            break;
        if (hold || !posture_selected || change_posture ||
            (stick_moved && direction != gait_param.Dire))
            Request_Walk_Stop();
        // [Codex 修改] 尚未开始收脚时，同向推杆可撤销回中请求，沿用当前步态相位。
        else if (stick_moved)
            gait_param.Walk_State = Later;
        else
            gait_param.Walk_State = now - last_stick_tick >= 150U ? WalkCenterRequested : WalkCenterPending;
        break;
    default:
        break;
    }
}

// PB15 由 TIM12_CH2 输出 4 kHz，TIM8 每毫秒倒计时，不阻塞电机控制。
static volatile uint16_t beep_remaining_ms = 0;

static void beep_once()
{
    if (beep_remaining_ms > 0 || HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2) == HAL_OK)
        beep_remaining_ms = 500;
}

void Task1ms_Callback()
{
    if (control_system_init_bl)
        motor_task();

    if (beep_remaining_ms > 0 && --beep_remaining_ms == 0)
        HAL_TIM_PWM_Stop(&htim12, TIM_CHANNEL_2);
}

/**
 * @brief 500us的回调函数
 * @return void
 */
void Task500us_Callback (){
}


void Task25ns_Callback (){
}

/**
 * @brief 控制任务的初始化
 * @param enable_imu 启用时先完成 IMU 静止校准，再初始化电机。
 * @return 1：初始化完成并启动周期发送；0：初始化失败。
 */
uint8_t control_task_init(bool enable_imu)
{
    control_system_init_bl = 0;
    if (enable_imu && !IMU_Init())
        return 0U;

    if (!remote_control_init())
        return 0U;
    if (motor_task_init() == 0U)
        return 0U;
    imu_enabled = enable_imu;
    HAL_TIM_Base_Start_IT(&htim8);
    control_system_init_bl = 1;
    // IMU 校准成功后，等 TIM8 开始计时再响，避免初始化期间无法停音。
    if (imu_enabled)
        beep_once();
    return 1U;
}


/**
 * @brief 控制任务
 * @return void
 */
void control_task()
{
    motor_uart_service();
    //在主循环里去更新imu数据到全局变量
    if (imu_enabled)
        IMU_Update();

    SBUS_Handle();
    // [Codex 修改] 单腿复测沿用原入口，目标力矩由该测试函数写入。
    if (control_timeout_latched || feedback_fault_latched)
        return;
    if (SINGLE_LEG_REMOTE_TEST)
        single_leg_remote_test();
    else if (!FOUR_LEG_REMOTE_TEST)
        remote_input = read_remote_input();         //读取状态参数，并更新到全局变量，在tim3的定时器里去使用
}

// [Codex 修改] 仅观测：反馈力矩反算的足端等效外力，机身 X 向前、Z 向上，单位 N。
// 静止承重时接近地面反力；摆动时还包含重力、惯性和摩擦影响。
struct FootForceObservation
{
    float fx_n[4], fz_n[4]; // 按腿号排列，承重时 fz_n 为正
    float sum_fz_n; // 四腿机身 Z 方向估算反力之和（N）
    uint32_t valid_mask; // 第 i 位为 1 表示该腿可反算，15 表示四腿有效
    uint32_t tick_ms; // 最近一次更新的主控时间（ms），故障退出后保留末次记录
    uint32_t contact_mask; // 第 i 位为 1 表示候选触地；计划摆动时清零，仅观测
};
volatile FootForceObservation foot_force_observation;

// [Codex 修改] 借鉴参考工程的触地迟滞阈值（N），待实测观测结果后再调整。
static constexpr float contact_on_n = 5.0f;
static constexpr float contact_off_n = 2.0f;

// 已在正式控制入口检查电机反馈；这里使用本拍读取的关节角和输出轴力矩。
static void observe_foot_forces(uint32_t now, const float measured_nm[MOTOR_COUNT],
                                uint32_t swing_mask, bool reset_contacts)
{
    uint32_t valid_mask = 0;
    uint32_t contact_mask = reset_contacts ? 0U : foot_force_observation.contact_mask;
    float sum_fz = 0.0f;
    for (uint8_t i = 0; i < 4; ++i)
    {
        const uint32_t bit = 1U << i;
        const Order torque = {measured_nm[2 * i], measured_nm[2 * i + 1]};
        Point estimate = {NAN, 0.0f, NAN};
        const bool valid = Estimate_Foot_Reaction(&leg[i], &torque, &estimate);
        if (valid)
        {
            valid_mask |= bit;
            sum_fz += estimate.z;
        }
        // [Codex 修改] 摆动相及无效估算不标记触地；原始反力保留。
        // 支撑时 Fz > 5 N 置位，Fz < 2 N 清位，中间范围保持上次状态。
        if (!valid || (swing_mask & bit) || estimate.z < contact_off_n)
            contact_mask &= ~bit;
        else if (estimate.z > contact_on_n)
            contact_mask |= bit;
        foot_force_observation.fx_n[i] = estimate.x;
        foot_force_observation.fz_n[i] = estimate.z;
    }
    // 任一腿不可反算时，总承重也无效，避免把无效值当作离地。
    foot_force_observation.sum_fz_n = valid_mask == 0x0FU ? sum_fz : NAN;
    foot_force_observation.valid_mask = valid_mask;
    foot_force_observation.contact_mask = contact_mask;
    foot_force_observation.tick_ms = now;
}

// 只保留最近一次承重行走，调试器可直接导出 step_log。腿按腿号、电机按通信 ID 排列。
struct StepSample
{
    uint32_t time_ms;
    uint32_t swing_mask; // 第 i 位为 1 表示腿 i 正在摆动，换载时四位均为 0
    float pitch_deg, roll_deg;
    float target_z_m[4], actual_z_m[4];
    float force_z_n[4], feedforward_z_n[4]; // 指令力已包含前馈，向下为负
    float target_nm[MOTOR_COUNT], measured_nm[MOTOR_COUNT]; // 输出轴力矩
    float target_x_m[4], actual_x_m[4], force_x_n[4];
    float actual_vx[4], actual_vz[4]; // 足端相对髋轴的速度（m/s）
    // [Codex 修改] 追加足端力和触地观测，保留旧字段顺序；每条记录现为 268 字节。
    float estimated_fx_n[4], estimated_fz_n[4], estimated_sum_fz_n;
    uint32_t estimated_force_valid_mask;
    uint32_t contact_mask;
};

// [Codex 修改] 航向数组追加在旧记录之后，和 samples 使用同一下标。
struct HeadingSample
{
    float yaw_deg, target_yaw_deg; // 尚未锁定起步朝向时，目标为 NaN
    float correction_m; // 规划已采用的单侧步长修正（m），不含右前固定补偿
    uint32_t imu_fresh; // 本拍姿态是否有效，换腿前仍沿用上次规划
};

// 追加在航向数组后，旧字段偏移不变。分载是三足目标，实际前馈见 samples。
struct CrawlSample
{
    float load_n[4], roll_request_n, roll_allowed_n;
    float diagonal_margin_mm, shift_x_mm;
    uint8_t feedback_age_ms[MOTOR_COUNT]; // 采样时各电机最新回包距今的毫秒数
};

static constexpr uint32_t step_log_capacity = 300; // 10 ms 一条，记录前约 3 s
struct StepLog
{
    uint32_t count;
    StepSample samples[step_log_capacity];
    HeadingSample heading[step_log_capacity];
    CrawlSample crawl[step_log_capacity];
};
volatile StepLog step_log;

// [Codex 修改] 正常直立到位后记录约 5 s。提前起步保留已有帧，停步和下蹲不覆盖。
struct StandSample
{
    StepSample body;
    float joint_rad[MOTOR_COUNT]; // 腿号顺序，每腿依次为髋、膝关节角（rad）
};
static constexpr uint32_t stand_log_capacity = 50; // 静态每 100 ms 一帧，节省 DTCM
struct StandLog
{
    uint32_t count;
    StandSample samples[stand_log_capacity];
};
volatile StandLog stand_log;
static_assert(sizeof(StepSample) == 268 && sizeof(HeadingSample) == 16 && sizeof(StandSample) == 300 &&
              sizeof(CrawlSample) == 40 && sizeof(StepLog) == 97204,
              "Check binary log layout");

static void observe_and_record_step(DOG_State before, DOG_State after)
{
    static uint32_t start_ms; // 直立与行走互斥，各自从进入状态时计时
    const uint32_t now = HAL_GetTick();
    const bool walking = after == Walk;
    const bool standing = after == Keep && GetLastDogState() == Stand && !posture_timed_out;
    const bool reset_contacts = before != Walk && before != Keep; // 新进入观测状态时清除旧触地标记
    if (LOAD_POSTURE_ACTIVE && walking && before != Walk)
    {
        start_ms = now;
        step_log.count = 0;
    }
    if (LOAD_POSTURE_ACTIVE && before == Stand && after == Keep)
    {
        start_ms = now;
        stand_log.count = 0;
    }

    // 按起点安排采样，避免约 3 ms 的控制节拍把每次间隔都推迟到 12 ms。
    const uint32_t elapsed = now - start_ms;
    const uint32_t index = walking ? step_log.count : stand_log.count;
    const bool record = LOAD_POSTURE_ACTIVE &&
        ((walking && index < step_log_capacity && elapsed >= index * 10U) ||
         (standing && index < stand_log_capacity && elapsed >= index * 100U));
    // Keep 中及日志写满后仍更新 Watch；行走记录与反算力共用同一拍反馈力矩。
    if (!record && !reset_contacts && now - foot_force_observation.tick_ms < 10U)
        return;
    float measured_nm[MOTOR_COUNT];
    for (uint8_t id = 0; id < MOTOR_COUNT; ++id)
        measured_nm[id] = motor[id].measure.T;
    uint32_t swing_mask = 0;
    // Keep 没有摆动腿，避免沿用上次行走的腿相位。
    if (walking)
        for (uint8_t i = 0; i < 4; ++i)
            if (gait_param.Leg_State[i] == Swing)
                swing_mask |= 1U << i;
    observe_foot_forces(now, measured_nm, swing_mask, reset_contacts);
    if (!record)
        return;

    volatile StepSample &sample = walking ? step_log.samples[index] : stand_log.samples[index].body;
    sample.time_ms = elapsed;
    sample.pitch_deg = Euler_Angle.Pitch;
    sample.roll_deg = Euler_Angle.Roll;
    for (uint8_t i = 0; i < 4; ++i)
    {
        sample.target_z_m[i] = leg[i].Foot_Target.p.z;
        sample.actual_z_m[i] = leg[i].Foot.p.z;
        sample.force_z_n[i] = leg[i].VMC_Output_Force.z;
        // 静站用 Keep 的站立增益，不能沿用上一段行走的前馈。
        sample.feedforward_z_n[i] = walking ? gait_param.feedforward_z[i] :
                                             Action_Param.VMC_Swing_Stand[i].Feedforward_z;
        sample.target_x_m[i] = leg[i].Foot_Target.p.x;
        sample.actual_x_m[i] = leg[i].Foot.p.x;
        sample.force_x_n[i] = leg[i].VMC_Output_Force.x;
        sample.actual_vx[i] = leg[i].Foot.v.x;
        sample.actual_vz[i] = leg[i].Foot.v.z;
        sample.estimated_fx_n[i] = foot_force_observation.fx_n[i];
        sample.estimated_fz_n[i] = foot_force_observation.fz_n[i];
    }
    sample.swing_mask = swing_mask;
    sample.estimated_sum_fz_n = foot_force_observation.sum_fz_n;
    sample.estimated_force_valid_mask = foot_force_observation.valid_mask;
    sample.contact_mask = foot_force_observation.contact_mask;
    for (uint8_t id = 0; id < MOTOR_COUNT; ++id)
    {
        sample.target_nm[id] = motor[id].target.T;
        sample.measured_nm[id] = measured_nm[id];
    }
    // [Codex 修改] 附加字段写完才计入有效记录，不在日志中重新计算航向控制量。
    if (walking)
    {
        volatile HeadingSample &heading = step_log.heading[index];
        heading.yaw_deg = Euler_Angle.Yaw;
        heading.target_yaw_deg = gait_param.yaw_reference_ready ? Euler_Angle.Target_Yaw : NAN;
        heading.correction_m = gait_param.yaw_correction_m;
        heading.imu_fresh = IMU_IsAttitudeFresh();
        volatile CrawlSample &support = step_log.crawl[index];
        for (uint8_t i = 0; i < 4; ++i)
            support.load_n[i] = gait_param.support.load_n[i];
        support.roll_request_n = gait_param.support.roll_request_n;
        support.roll_allowed_n = gait_param.support.roll_allowed_n;
        support.diagonal_margin_mm = gait_param.support.diagonal_margin_m * 1000.0f;
        support.shift_x_mm = gait_param.support.shift_x_m * 1000.0f;
        for (uint8_t id = 0; id < MOTOR_COUNT; ++id)
            support.feedback_age_ms[id] = now - motor_feedback_tick[id];
        step_log.count = index + 1U;
    }
    else
    {
        for (uint8_t i = 0; i < 4; ++i)
        {
            stand_log.samples[index].joint_rad[2*i] = leg[i].Joint.Pos.Alpha;
            stand_log.samples[index].joint_rad[2*i+1] = leg[i].Joint.Pos.Beta;
        }
        stand_log.count = index + 1U;
    }
}

/**
 * @brief 定时器的中断回调函数
 * @param htim   定时器TIM_HandleTypeDef的指针
 * @return void
 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (!SINGLE_LEG_REMOTE_TEST && htim->Instance == TIM3)     //有关状态机的切换tim3
    {
        // SWC 优先于关节保护，TIM8 独立轮发失能帧。
        if (emergency_stop_latched)
        {
            ResetDogFSM();
            return;
        }
        // 锁存后停止动作更新，TIM8 继续轮发清零后的指令。
        if (joint_limit_fault || control_timeout_latched || feedback_fault_latched)
            return;
        // 四腿测试沿用八台电机参考采集和 TIM3 节拍，避免正式状态机同时写力矩。
        if (FOUR_LEG_REMOTE_TEST)
        {
            four_leg_remote_test();
            return;
        }
        Euler_Update(&Euler_Angle);
        //先判断是否更改状态
        update_remote_state();
        const DOG_State before = GetNowDogState();
        DogFSM();
        const DOG_State after = GetNowDogState();
        // 仅起立、下蹲正常到位时响，动作开始和超时转 Keep 均静音。
        if ((before == Stand || before == Squat) && after == Keep && !posture_timed_out)
            beep_once();
        // 正式模式每 3 ms 完成一轮，Start 没有动作输出。
        if (after != Start)
            control_output_commit(true);
        // [Codex 修改] 控制计算完成后观测和记录；急停及故障沿用上方退出路径，保留末次数据。
        if ((after == Keep || after == Walk) && !torque_fault_latched)
            observe_and_record_step(before, after);
    }
    else if (htim->Instance == TIM7)
    {
        Task500us_Callback();    //500ns的定时，暂时没有使用
    }
    else if (htim->Instance == TIM8)       //有关电机发送指令的tim8
    {
        Task1ms_Callback();   //1ms的定时
    }

}


