/*
 * 文件：DM02_control-main/dm02_motor/User_File/task/motor_task.cpp
 * 作用：宇树电机任务，保留原有 RS485 接收、初始化及周期发送。
 * 用途：USART2 连接前腿（腿0、3），USART3 连接后腿（腿1、2）。
 * 依赖：motor_task.h、motor_YS.h、crc_ccitt.h、tim.h。
 * 接口：motor[] 统一保存上层目标和反馈，在本任务边界换算力矩与增益。
 * 编码：UTF-8。
 */
#include "motor_task.h"
#include "dog.h"
#include "motor_YS.h"
#include "crc_ccitt.h"
#include "tim.h"
#include "bsp_sbus.h"
#include <math.h>

extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;

//宇树电机类和控制所需数据
Class_Motor_YS motor_YS[8];
Motor_Control motor[MOTOR_COUNT] = {};
// motor_control_text使用的测试槽：0为髋电机，1为膝电机。
static constexpr float motor_ys_gear_ratio = 6.33f;
/////测试的参数  
//本工程可见，再编译时带入，运行时不可更改
static constexpr uint8_t single_leg_id = 3;     //测试的腿的id
static constexpr uint8_t single_leg_hip_id = 2U * single_leg_id;
static constexpr uint8_t single_leg_knee_id = single_leg_hip_id + 1U;
static constexpr uint8_t single_leg_motor_ids[] = {single_leg_hip_id, single_leg_knee_id};
static constexpr uint8_t first_active_motor_id = SINGLE_LEG_REMOTE_TEST ? single_leg_hip_id : 0U;
static constexpr uint8_t end_active_motor_id = SINGLE_LEG_REMOTE_TEST ? single_leg_knee_id + 1U : MOTOR_COUNT;
static volatile uint32_t motor_feedback_tick[MOTOR_COUNT];
//////////
void motor_YS_Data_send(Class_Motor_YS *__motor_YS, const Motor_Control *data);
void motor_YS_Data_recv(Class_Motor_YS *__motor_YS, Motor_Control *data);

void Set_All_Motor_Param(const Pos_motor *param)
{
    for (uint8_t i = 0; i < MOTOR_COUNT; ++i)
    {
        motor[i].K_p = param->kp;
        motor[i].K_w = param->kw;
    }
}

//AI修改的代码，实现了u2控制0 3 u3控制1 2
static UART_HandleTypeDef *motor_uart(uint8_t motor_id)
{
    const uint8_t leg_id = motor_id / 2U;
    return (leg_id == Leg_Front_Right || leg_id == Leg_Front_Left) ? &huart2 : &huart3;
}
//uart2 3的回调函数
static void motor_rx_handler(UART_HandleTypeDef *uart, uint8_t *frame)
{
    if (frame[0] != 0xFD || frame[1] != 0xEE)
        return;

    const uint16_t crc = crc_ccitt(frame, RS485_recv_Data_N - 2U);
    if (frame[14] != (crc & 0xFFU) || frame[15] != (crc >> 8))
        return;

    const uint8_t id = frame[2] & 0x0FU;
    if (id < first_active_motor_id || id >= end_active_motor_id || motor_uart(id) != uart)
        return;

    motor_YS[id].UART_recv(frame);
    motor_YS_Data_recv(&motor_YS[id], &motor[id]);
    motor_feedback_tick[id] = HAL_GetTick();
}

/**
 * @brief 宇数电机的初始化
 * @param huart uart的指针
 * @param __motor_YS 电机的类指针
 * @param id 电机id
 * @param *data 电机接收数据指针(外部定义方便计算)
 * @return void
 */
// void motor_YS_Init(UART_HandleTypeDef *huart,Class_Motor_YS *__motor_YS,uint8_t id,Motor_Control *data){
//      __motor_YS->Init(huart,id,Motor_YS_Pos_control);
//     //  motor_ys_feedback_received = false;
//      __motor_YS->enable();
//      HAL_Delay(10);
//      while(__motor_YS->Get_Angle() ==0){
//         __motor_YS->enable();
//         HAL_Delay(1);
//     }
//     motor_YS_Data_recv(__motor_YS,data);
//     __motor_YS->zero();
//     __motor_YS->enable();
//     HAL_Delay(1);
// }

bool motor_YS_Init(UART_HandleTypeDef *huart, Class_Motor_YS *__motor, uint8_t id, Motor_Control *data){
    __motor->Init(huart, id, Motor_YS_Pos_control);
    data->feedback_valid = 0U;

    const uint32_t start_tick = HAL_GetTick();
    const uint32_t timeout_ms = 500U;  // 示例超时时间

    while (!data->feedback_valid)
    {
        if (emergency_stop_latched)
            return false;
        if ((uint32_t)(HAL_GetTick() - start_tick) >= timeout_ms)
        {
            __motor->lose();  // 尝试发送失能帧
            return false;
        }

        __motor->enable();
        HAL_Delay(1);
    }

    motor_YS_Data_recv(__motor, data);

    // 收到反馈后，再检查电机是否报告故障
    if (data->error != 0U)
    {
        __motor->lose();
        return false;
    }

    data->command_mode = 1U; // 沿用现有初始化成功后使能的行为。
    return true;
}

/**
 * @brief 宇数电机的接收数据传递
 * @param __motor_YS 电机的类指针
 * @param *data 电机接收数据指针(外部定义方便计算)
 * @return void
 */
//电机反馈的实时信息，后面可用来做闭环控制
void motor_YS_Data_recv(Class_Motor_YS *__motor_YS, Motor_Control *data){
    data->error = __motor_YS->Get_MError();
    data->mode = __motor_YS->Get_mode();
    // 底层已将位置、速度换算到输出端，只有力矩仍为转子端。
    data->measure.Pos = __motor_YS->Get_Now_Pos();
    data->measure.W = __motor_YS->Get_Now_W();
    data->measure.T = __motor_YS->Get_Now_T() * motor_ys_gear_ratio;
    data->temperature = __motor_YS->Get_Now_Temperature();
    data->feedback_valid = 1U;
}

/**
 * @brief 宇树电机的发送数据传递
 * @param __motor_YS 电机的类指针
 * @param data 电机发送数据(外部定义方便传递数据)
 * @return void
 */
void motor_YS_Data_send(Class_Motor_YS *__motor_YS, const Motor_Control *data){
    __motor_YS->Set_Pos(data->target.Pos);
    __motor_YS->Set_W(data->target.W);
    // 宇树 SDK 使用转子端力矩、增益；位置和速度的减速比已由底层处理。
    __motor_YS->Set_T(data->target.T / motor_ys_gear_ratio);
    __motor_YS->Set_Kp(data->K_p / (motor_ys_gear_ratio * motor_ys_gear_ratio));
    __motor_YS->Set_Kd(data->K_w / (motor_ys_gear_ratio * motor_ys_gear_ratio));
    __motor_YS->Set_Status(data->command_mode == 1U ?
                         Motor_YS_Status_ENABLE : Motor_YS_Status_DISABLE);
}

/**
 * @brief 电机的初始化
 * @return void
 */
// void motor_task_init(){
uint8_t motor_task_init(void)
{
    if (SINGLE_LEG_REMOTE_TEST)
    {
        USART_RX485_init(motor_uart(single_leg_hip_id), motor_rx_handler);
    }
    else
    {
        USART_RX485_init(&huart2, motor_rx_handler);
        USART_RX485_init(&huart3, motor_rx_handler);
    }

    // [Codex 修改] 单腿复测只等待所选髋膝反馈，TIM8 使用同一 ID 范围。
    for (uint8_t id = first_active_motor_id; id < end_active_motor_id; ++id)
    {
        const bool ready = motor_YS_Init(motor_uart(id), &motor_YS[id], id, &motor[id]);
        // 初始化期间 TIM8 尚未启动，先逐台撤销已发出的使能。
        if (emergency_stop_latched)
        {
            for (uint8_t active = first_active_motor_id; active <= id; ++active)
            {
                motor_YS[active].lose();
                HAL_Delay(1);
            }
            return 0U;
        }
        if (!ready)
            return 0U;
    }

    return 1U;
}

/**
 * @brief 电机任务，控制函数
 * @return void
 */
 //在这里面把数据处理好之后发给电机,再中断里被调用
void motor_task()
{
#if SINGLE_LEG_REMOTE_TEST  //单腿测试
    static constexpr uint8_t send_ids[][1] = {{single_leg_hip_id}, {single_leg_knee_id}};
#else
    // 每行对应 TIM8 的 1 ms，左列走 USART2，右列走 USART3，四拍轮完八台。
    static constexpr uint8_t send_ids[][2] = {{0, 2}, {1, 3}, {6, 4}, {7, 5}};
#endif
    static uint8_t slot = 0;
    for (uint8_t id : send_ids[slot])
    {
        // 急停直接覆盖发送源，后续控制计算无法重新写入使能、力矩或增益。
        static const Motor_Control disabled = {};
        motor_YS_Data_send(&motor_YS[id], emergency_stop_latched ? &disabled : &motor[id]);
        motor_YS[id].UART_send();
    }
    if (++slot == sizeof(send_ids) / sizeof(send_ids[0]))
        slot = 0;
}


///////////////////////////////////////////////////////////////       下面的都是ai写的
///                                                             删了不影响
//电机转动测试 ai写的
void motor_test(void)
{
    extern bool control_system_init_bl;

    if (!control_system_init_bl ||
        __get_IPSR() != 0U ||
        __get_PRIMASK() != 0U)
    {
        return;
    }

    const float torque_limit[2] = {0.3f, 0.5f}; // ID0、ID1输出轴力矩限幅，N·m
    const float hold_kp = 5.0f; // 输出轴 N·m/rad
    const float hold_kd = 0.2f; // 输出轴 N·m/(rad/s)
    const uint32_t hold_ms = 10000U;
    const uint32_t pause_ms = 1000U;

    // 一次性设置参数，避免定时中断读取到中间状态
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    for (uint8_t id = 0U; id < 2U; ++id)
    {
        motor[id].target.Pos = 0.0f;
        motor[id].target.T = 0.0f;
        motor[id].target.W = 0.0f;
        motor[id].K_p = 0.0f;
        motor[id].K_w = 0.0f;
        motor[id].command_mode = 1U;
    }

    __set_PRIMASK(primask);

    HAL_Delay(pause_ms);

    for (uint8_t id = 0U; id < 2U; ++id)
    {
        motor[id].target.Pos = motor[id].measure.Pos;
        const uint32_t start_tick = HAL_GetTick();

        while ((uint32_t)(HAL_GetTick() - start_tick) < hold_ms)
        {
            const float error = motor[id].target.Pos - motor[id].measure.Pos;
            float torque = hold_kp * error - hold_kd * motor[id].measure.W;

            if (torque > torque_limit[id])
                torque = torque_limit[id];
            else if (torque < -torque_limit[id])
                torque = -torque_limit[id];

            motor[id].target.T = torque;
            HAL_Delay(2U);
        }

        motor[id].target.T = 0.0f;
        HAL_Delay(pause_ms);
    }
}

//测试代码，可以删除 ai写的
Single_Leg_Stage single_leg_stage = Single_Leg_Return;
Single_Leg_Debug single_leg_debug = {};

static constexpr float single_leg_torque_limit[2] = {10.0f, 10.0f};//轴 N·m，沿用当前遥控测试限幅。
//前几距离
static constexpr float single_leg_step_length = 0.160f;
//高度
static constexpr float single_leg_step_height = 0.15f;
static constexpr uint32_t single_leg_stance_ms = 2000U;
static constexpr uint32_t single_leg_swing_ms = 4000U;

void single_leg_test(void)
{
    const float return_kp = 20.0f; // 输出轴 N·m/rad
    const float return_kd = 0.4f;  // 输出轴 N·m/(rad/s)
    const float return_max_speed = 0.3f; // 输出轴 rad/s
    const float foot_kp = 150.0f;       // N/m
    const float foot_kd = 5.0f;         // N·s/m
    const float prepare_seconds = 2.0f;

    static bool initialized = false;
    static uint32_t last_update_tick = 0U;
    static uint32_t stage_start_tick = 0U;
    static uint32_t settled_ms = 0U;
    static float return_seconds;
    static Kine boot_motor;
    static foot reference_foot;
    static Point prepare_start;

    const uint32_t now = HAL_GetTick();
    const uint32_t update_ms = now - last_update_tick;
    if (update_ms < 2U)
        return;
    last_update_tick = now;

    LEG *test_leg = &leg[single_leg_id];
    Param *param = &test_leg->const_param;
    if (!initialized)
    {
        // 每次上电或复位前，须对齐 leg_init() 中参考姿态对应的机械标记。
        param->start_motor_Alpha = motor[single_leg_hip_id].measure.Pos;
        param->start_motor_Beta = motor[single_leg_knee_id].measure.Pos;
    }
    Get_Now_Pos_Spd(single_leg_id);

    if (!initialized)
    {
        boot_motor = test_leg->Motor;
        single_leg_debug.boot_pos[0] = boot_motor.Pos.Alpha;
        single_leg_debug.boot_pos[1] = boot_motor.Pos.Beta;
        single_leg_debug.reference_pos[0] = param->start_motor_Alpha;
        single_leg_debug.reference_pos[1] = param->start_motor_Beta;
        Kine reference_joint = {};
        reference_joint.Pos.Alpha = param->start_Alpha;
        reference_joint.Pos.Beta = param->start_Beta;
        Kinematic_Solution(param, &reference_foot, &reference_joint);
        const float distance = fmaxf(
            fabsf(param->start_motor_Alpha - boot_motor.Pos.Alpha),
            fabsf(param->start_motor_Beta - boot_motor.Pos.Beta));
        // 三次平滑插值的峰值速度是平均速度的1.5倍。
        return_seconds = fmaxf(4.0f, 1.5f * distance / return_max_speed);
        for (uint8_t id = single_leg_hip_id; id <= single_leg_knee_id; ++id)
        {
            motor[id].K_p = 0.0f;
            motor[id].K_w = 0.0f;
            motor[id].command_mode = 1U;
        }
        single_leg_stage = Single_Leg_Hold;
        stage_start_tick = now;
        initialized = true;
    }

    single_leg_debug.update_count++;
    single_leg_debug.stage_elapsed_ms = now - stage_start_tick;
    single_leg_debug.return_error_deg[0] =
        (param->start_motor_Alpha - test_leg->Motor.Pos.Alpha) / CHANGE_TO_RADIAN;
    single_leg_debug.return_error_deg[1] =
        (param->start_motor_Beta - test_leg->Motor.Pos.Beta) / CHANGE_TO_RADIAN;
    const float elapsed = single_leg_debug.stage_elapsed_ms * 0.001f;
    if (single_leg_stage == Single_Leg_Return || single_leg_stage == Single_Leg_Hold)
    {
        const float u = single_leg_stage == Single_Leg_Return ?
                        fminf(elapsed / return_seconds, 1.0f) : 1.0f;
        const float blend = u * u * (3.0f - 2.0f * u);
        const float blend_speed = 6.0f * u * (1.0f - u) / return_seconds;
        Kine *target = &test_leg->Pctrl.Motor_Target;
        const float hip_distance = param->start_motor_Alpha - boot_motor.Pos.Alpha;
        const float knee_distance = param->start_motor_Beta - boot_motor.Pos.Beta;
        target->Pos.Alpha = boot_motor.Pos.Alpha + blend * hip_distance;
        target->Pos.Beta = boot_motor.Pos.Beta + blend * knee_distance;
        target->Spd.Alpha = blend_speed * hip_distance;
        target->Spd.Beta = blend_speed * knee_distance;
        test_leg->Motor_Torque.Alpha =
            return_kp * (target->Pos.Alpha - test_leg->Motor.Pos.Alpha) +
            return_kd * (target->Spd.Alpha - test_leg->Motor.Spd.Alpha);
        test_leg->Motor_Torque.Beta =
            return_kp * (target->Pos.Beta - test_leg->Motor.Pos.Beta) +
            return_kd * (target->Spd.Beta - test_leg->Motor.Spd.Beta);
        Motor_Convert_To_Joint(param, &test_leg->Pctrl.Joint_Target, target);
        Kinematic_Solution(param, &test_leg->Foot_Target, &test_leg->Pctrl.Joint_Target);

        if (single_leg_stage == Single_Leg_Return)
        {
            const bool arrived = elapsed >= return_seconds &&
                fabsf(param->start_motor_Alpha - test_leg->Motor.Pos.Alpha) < 2.0f * CHANGE_TO_RADIAN &&
                fabsf(param->start_motor_Beta - test_leg->Motor.Pos.Beta) < 2.0f * CHANGE_TO_RADIAN &&
                fabsf(test_leg->Motor.Spd.Alpha) < 0.1f &&
                fabsf(test_leg->Motor.Spd.Beta) < 0.1f;
            settled_ms = arrived ? settled_ms + update_ms : 0U;
            single_leg_debug.settled_ms = settled_ms;
            if (settled_ms >= 500U)
            {
                single_leg_stage = Single_Leg_Hold;
                stage_start_tick = now;
            }
        }
        else if (elapsed >= 1.0f)
        {
            prepare_start = test_leg->Foot.p;
            single_leg_stage = Single_Leg_Prepare;
            stage_start_tick = now;
        }
    }
    else
    {
        const float front_x = reference_foot.p.x + single_leg_step_length * 0.5f;
        const float rear_x = reference_foot.p.x - single_leg_step_length * 0.5f;
        const float stance_z = reference_foot.p.z;
        const float duration = single_leg_stage == Single_Leg_Prepare ? prepare_seconds :
                               (single_leg_stage == Single_Leg_Stance ? single_leg_stance_ms : single_leg_swing_ms) * 0.001f;
        const float u = fminf(elapsed / duration, 1.0f);
        const float blend = u * u * (3.0f - 2.0f * u);
        const float blend_speed = 6.0f * u * (1.0f - u) / duration;
        foot *target = &test_leg->Foot_Target;
        target->p.y = 0.0f;
        target->v.y = 0.0f;
        if (single_leg_stage == Single_Leg_Prepare)
        {
            target->p.x = prepare_start.x + blend * (front_x - prepare_start.x);
            target->p.z = prepare_start.z + blend * (stance_z - prepare_start.z);
            target->v.x = blend_speed * (front_x - prepare_start.x);
            target->v.z = blend_speed * (stance_z - prepare_start.z);
        }
        else if (single_leg_stage == Single_Leg_Stance)
        {
            target->p.x = front_x - blend * single_leg_step_length;
            target->p.z = stance_z;
            target->v.x = -blend_speed * single_leg_step_length;
            target->v.z = 0.0f;
        }
        else
        {
            const float lift = sinf(PI * u);
            target->p.x = rear_x + blend * single_leg_step_length;
            target->p.z = stance_z + single_leg_step_height * lift * lift;
            target->v.x = blend_speed * single_leg_step_length;
            target->v.z = single_leg_step_height * PI / duration * sinf(2.0f * PI * u);
        }

        // 使用足端速度反馈作阻尼，单位不依赖调用周期。
        test_leg->VMC_Output_Force.x = foot_kp * (target->p.x - test_leg->Foot.p.x) +
                                       foot_kd * (target->v.x - test_leg->Foot.v.x);
        test_leg->VMC_Output_Force.y = 0.0f;
        test_leg->VMC_Output_Force.z = foot_kp * (target->p.z - test_leg->Foot.p.z) +
                                       foot_kd * (target->v.z - test_leg->Foot.v.z);
        VMC_Jacobi_Matrix(test_leg, param, &test_leg->VMC_Output_Force, &test_leg->Motor_Torque);

        if (elapsed >= duration)
        {
            single_leg_stage = single_leg_stage == Single_Leg_Stance ?
                               Single_Leg_Swing : Single_Leg_Stance;
            stage_start_tick = now;
        }
    }

    test_leg->Motor_Torque.Alpha = fmaxf(-single_leg_torque_limit[0], fminf(single_leg_torque_limit[0], test_leg->Motor_Torque.Alpha));
    test_leg->Motor_Torque.Beta = fmaxf(-single_leg_torque_limit[1], fminf(single_leg_torque_limit[1], test_leg->Motor_Torque.Beta));
    Set_Motor_Target_Torque(test_leg);
}

static bool motor_feedback_ready(uint8_t id)
{
    const uint32_t feedback_timeout_ms = 50U;
    const uint32_t last_feedback = motor_feedback_tick[id];
    return motor[id].feedback_valid && motor[id].error == 0U &&
           HAL_GetTick() - last_feedback < feedback_timeout_ms;
}

bool motor_all_feedback_ready(void)
{
    // [Codex 修改] 四足参考采集沿用单腿的反馈有效性、故障码和 50 ms 时限。
    for (uint8_t id = 0U; id < MOTOR_COUNT; ++id)
    {
        if (!motor_feedback_ready(id))
            return false;
    }
    return true;
}

//单腿遥控的测试 AI写的
static bool single_leg_feedback_ready()
{
    return motor_feedback_ready(single_leg_hip_id) && motor_feedback_ready(single_leg_knee_id);
}

static foot single_leg_remote_step(Point start, uint32_t phase_elapsed_ms, bool swing)
{
    const uint32_t phase_ms = swing ? single_leg_swing_ms : single_leg_stance_ms;
    const float duration = phase_ms * 0.001f;
    const float u = (float)phase_elapsed_ms / phase_ms;
    const float blend = u * u * (3.0f - 2.0f * u);
    const float blend_speed = 6.0f * u * (1.0f - u) / duration;

    foot target = {start, {}};
    target.p.x += single_leg_step_length * (swing ? blend : 1.0f - blend);
    target.v.x = single_leg_step_length * (swing ? blend_speed : -blend_speed);
    if (swing)
    {
        const float lift = sinf(PI * u);
        target.p.z += single_leg_step_height * lift * lift;
        target.v.z = single_leg_step_height * PI / duration * sinf(2.0f * PI * u);
    }
    return target;
}

static Point single_leg_capture_hold(LEG *test_leg)
{
    test_leg->Pctrl.Motor_Target = {test_leg->Motor.Pos, {}};
    return test_leg->Foot.p;
}

void single_leg_remote_test(void)
{
    const uint32_t cycle_ms = single_leg_swing_ms + single_leg_stance_ms;
    const uint32_t neutral_ms = 150U;
    const float foot_kp = 100.0f;  // N/m
    const float foot_kd = 4.0f;   // N·s/m
    const float return_hip_damping = 1.6f; // 输出轴 N·m/(rad/s)
    const float hold_kp = 20.0f;          // 输出轴 N·m/rad
    const float hold_kd = 0.4f;           // 输出轴 N·m/(rad/s)    //保持的力矩

    static bool reference_captured = false;
    static bool switch_released = false;
    static uint32_t last_update_tick = 0U;
    static uint32_t step_start_tick;
    static uint32_t last_outside_tick;
    static Point start;

    const uint32_t now = HAL_GetTick();
    if (now - last_update_tick < 2U)
        return;
    last_update_tick = now;

    LEG *test_leg = &leg[single_leg_id];
    Param *param = &test_leg->const_param;
    // [Codex 修改] 单腿测试只依赖所选两台反馈，也只设置这两台增益。
    const bool feedback_ready = single_leg_feedback_ready();
    if (feedback_ready && !reference_captured)
    {
        // 上电或复位前须对齐机械标记。重新拨 SWB 不重采机械参考。
        param->start_motor_Alpha = motor[single_leg_hip_id].measure.Pos;
        param->start_motor_Beta = motor[single_leg_knee_id].measure.Pos;
        single_leg_debug.boot_pos[0] = single_leg_debug.reference_pos[0] = param->start_motor_Alpha;
        single_leg_debug.boot_pos[1] = single_leg_debug.reference_pos[1] = param->start_motor_Beta;
        for (uint8_t id : single_leg_motor_ids)
        {
            motor[id].K_p = 0.0f;
            motor[id].K_w = 0.0f;
        }
        reference_captured = true;
    }

    const bool ready = feedback_ready && SBUS_IsOnline();
    const int16_t swb = g_sbus_channels[5];
    if (!ready || swb != 2000 || !switch_released)
    {
        switch_released = ready && swb == 1000;
        motor[single_leg_hip_id].target.T = 0.0f;
        motor[single_leg_knee_id].target.T = 0.0f;
        single_leg_stage = Single_Leg_Disabled;
        single_leg_debug.stage_elapsed_ms = 0U;
        single_leg_debug.settled_ms = 0U;
        return;
    }

    Get_Now_Pos_Spd(single_leg_id);
    if (single_leg_stage == Single_Leg_Disabled)
    {
        start = single_leg_capture_hold(test_leg);
        last_outside_tick = now - neutral_ms;
        single_leg_stage = Single_Leg_Hold;
    }

    const float stick_x = g_sbus_channels[0] - 1500.0f;
    const float stick_z = g_sbus_channels[1] - 1500.0f;
    const bool outside = stick_x * stick_x + stick_z * stick_z >= 200.0f * 200.0f;
    if (outside)
        last_outside_tick = now;
    const uint32_t centered_ms = now - last_outside_tick;

    if (single_leg_stage == Single_Leg_Hold || single_leg_stage == Single_Leg_Settle)
    {
        if (outside)
        {
            step_start_tick = now;
            single_leg_stage = Single_Leg_Swing;
        }
        else if (centered_ms >= neutral_ms)
        {
            single_leg_stage = Single_Leg_Hold;
        }
    }

    foot target = {start, {}};
    uint32_t stage_elapsed_ms = 0U;
    if (single_leg_stage == Single_Leg_Swing || single_leg_stage == Single_Leg_Stance)
    {
        uint32_t elapsed_ms = now - step_start_tick;
        if (elapsed_ms >= cycle_ms && outside)
        {
            step_start_tick = now;
            elapsed_ms = 0U;
        }

        if (elapsed_ms < cycle_ms)
        {
            const bool swing = elapsed_ms < single_leg_swing_ms;
            single_leg_stage = swing ? Single_Leg_Swing : Single_Leg_Stance;
            stage_elapsed_ms = swing ? elapsed_ms : elapsed_ms - single_leg_swing_ms;
            target = single_leg_remote_step(start, stage_elapsed_ms, swing);
        }
        else
        {
            // 步末立即锁定实测姿态，回中计时未满时维持该姿态等待确认。
            start = single_leg_capture_hold(test_leg);
            target.p = start;
            single_leg_stage = centered_ms >= neutral_ms ? Single_Leg_Hold : Single_Leg_Settle;
        }
    }

    single_leg_debug.update_count++;
    single_leg_debug.stage_elapsed_ms = stage_elapsed_ms;
    single_leg_debug.settled_ms = centered_ms < neutral_ms ? centered_ms : neutral_ms;
    test_leg->Foot_Target = target;
    if (single_leg_stage == Single_Leg_Hold || single_leg_stage == Single_Leg_Settle)
    {
        const Order &hold_pos = test_leg->Pctrl.Motor_Target.Pos;
        test_leg->VMC_Output_Force = {};
        test_leg->Motor_Torque.Alpha = hold_kp * (hold_pos.Alpha - test_leg->Motor.Pos.Alpha) -
                                     hold_kd * test_leg->Motor.Spd.Alpha;
        test_leg->Motor_Torque.Beta = hold_kp * (hold_pos.Beta - test_leg->Motor.Pos.Beta) -
                                    hold_kd * test_leg->Motor.Spd.Beta;
    }
    else
    {
        test_leg->VMC_Output_Force = {
            foot_kp * (target.p.x - test_leg->Foot.p.x) + foot_kd * (target.v.x - test_leg->Foot.v.x),
            0.0f,
            foot_kp * (target.p.z - test_leg->Foot.p.z) + foot_kd * (target.v.z - test_leg->Foot.v.z),
        };
        VMC_Jacobi_Matrix(test_leg, param, &test_leg->VMC_Output_Force, &test_leg->Motor_Torque);
        if (single_leg_stage == Single_Leg_Stance)
            test_leg->Motor_Torque.Alpha -= return_hip_damping * test_leg->Motor.Spd.Alpha;
    }
    test_leg->Motor_Torque.Alpha = fmaxf(-single_leg_torque_limit[0], fminf(single_leg_torque_limit[0], test_leg->Motor_Torque.Alpha));
    test_leg->Motor_Torque.Beta = fmaxf(-single_leg_torque_limit[1], fminf(single_leg_torque_limit[1], test_leg->Motor_Torque.Beta));
    Set_Motor_Target_Torque(test_leg);
}

//遥控的测试 AI写的
void motor_control_text()
{
    static uint32_t last_update_tick = 0U;
    const uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_update_tick) < 2U)
        return;
    last_update_tick = now;

    const float max_speed = 0.5f; // 输出轴 rad/s
    const float speed_gain = 1.6f; // 软件速度误差增益，输出轴 N·m/(rad/s)
    const float torque_limit[2] = {0.9f, 0.8f}; // ID0、ID1输出轴 N·m
    const bool enabled = SBUS_IsOnline() && g_sbus_channels[5] == 2000;
    const float stick[2] = {
        g_sbus_channels[0] - 1500.0f,
        g_sbus_channels[1] - 1500.0f
    };
    const bool outside_deadzone =
        stick[0] * stick[0] + stick[1] * stick[1] >= 200.0f * 200.0f;

    for (uint8_t id = 0U; id < 2U; ++id)
    {
        float target_speed = enabled && outside_deadzone ?
                             max_speed * stick[id] / 500.0f : 0.0f;
        if (target_speed > max_speed)
            target_speed = max_speed;
        else if (target_speed < -max_speed)
            target_speed = -max_speed;

        // 允许控制时回中做零速制动；SWB低档或离线只归零力矩。
        float torque = enabled ?
                       speed_gain * (target_speed - motor[id].measure.W) : 0.0f;
        if (torque > torque_limit[id])
            torque = torque_limit[id];
        else if (torque < -torque_limit[id])
            torque = -torque_limit[id];

        // 内置PD关闭，全部控制力矩都经过上面的软件限幅。
        motor[id].K_p = 0.0f;
        motor[id].K_w = 0.0f;
        motor[id].command_mode = 1U;
        motor[id].target.Pos = motor[id].measure.Pos;
        motor[id].target.W = target_speed;
        motor[id].target.T = torque;
    }
}
/////////////////////////////////////////////////////////////////////////////////////////////

