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
    switch (GetNowDogState())
    {
    case Keep:
        // 超时保持期间摇杆不能起步，重新选择姿态并到位后恢复。
        if (posture_timed_out ? (posture_selected && posture_changed) : change_posture)
            ChangeDogState(low_requested ? Squat : Stand);
        // 超时禁止起步。即使之前已到位，起步前也要复查四腿当前的 X、Z 误差。
        else if ((!STAND_LOAD_TEST || (allow_loaded_walk && STAND_FEEDFORWARD_ENABLE)) &&
                 !posture_timed_out && allow_walk && posture_selected && stick_moved && Judge_Keep_State())
        {
            Set_Walk_Dire(direction);
            ChangeDogState(Walk);
        }
        break;
    case Walk:
        // 已开始收脚时走完这半步。急停和反馈异常仍由前面的保护处理。
        if (gait_param.Walk_State == Stop || gait_param.Walk_State == WalkCentering)
            break;
        if (hold || !posture_selected || change_posture ||
            (stick_moved && direction != gait_param.Dire))
            Request_Walk_Stop();
        else if (gait_param.Walk_State != WalkCenterRequested)
        {
            if (stick_moved)
                gait_param.Walk_State = Later;
            else
                gait_param.Walk_State = now - last_stick_tick >= 150U ? WalkCenterRequested : WalkCenterPending;
        }
        break;
    default:
        break;
    }
}

// PB15 由 TIM12_CH2 输出 4 kHz，TIM8 每毫秒倒计时，不阻塞电机控制。
static volatile uint16_t beep_remaining_ms = 0;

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
    //三个初始化
    if (enable_imu && !IMU_Init())
        return 0U;

    if (!remote_control_init())
        return 0U;
    if (motor_task_init() == 0U)
        return 0U;
    imu_enabled = enable_imu;
    HAL_TIM_Base_Start_IT(&htim8);
    control_system_init_bl = 1;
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
        // 进入起立时响一次（含首次预加载），起立或下蹲到位后再响一次。
        const bool stand_started = before != Stand && after == Stand;
        const bool posture_done = (before == Stand || before == Squat) && after == Keep && !posture_timed_out;
        if (stand_started || posture_done)
        {
            // 下蹲完成后立即起立时，提示音从新动作开始重新计时。
            if (beep_remaining_ms > 0 || HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2) == HAL_OK)
                beep_remaining_ms = 500;
        }
        // 正式模式每 3 ms 完成一轮，Start 没有动作输出。
        if (after != Start)
            control_output_commit(true);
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


