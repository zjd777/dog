/*
 * 文件：DM02_control-main/dm02_motor/User_File/task/motor_task.cpp
 * 作用：宇树电机任务，保留原有 RS485 接收、初始化及周期发送。
 * 用途：USART2 连接前腿（腿0、3），USART3 连接后腿（腿1、2）。
 * 依赖：motor_task.h、motor_YS.h、crc_ccitt.h、tim.h。
 * 接口：motor[] 统一保存上层目标和反馈，在本任务边界换算力矩与增益。
 * 编码：UTF-8。
 */
#include "motor_task.h"
#include "control_task.h"
#include "dog.h"
#include "action.h"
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
static constexpr float motor_ys_gear_ratio = 6.33f;
/////测试的参数  
//static constexpr为前缀的都是ai加的
//本工程可见，再编译时带入，运行时不可更改
static constexpr uint8_t single_leg_id = 0;     // 腿号 0～3 依次对应右前、右后、左后、左前。


static constexpr uint8_t single_leg_hip_id = 2U * single_leg_id;
static constexpr uint8_t single_leg_knee_id = single_leg_hip_id + 1U;
static constexpr uint8_t single_leg_motor_ids[] = {single_leg_hip_id, single_leg_knee_id};
static constexpr uint8_t first_active_motor_id = SINGLE_LEG_REMOTE_TEST ? single_leg_hip_id : 0U;
static constexpr uint8_t end_active_motor_id = SINGLE_LEG_REMOTE_TEST ? single_leg_knee_id + 1U : MOTOR_COUNT;
static volatile uint32_t motor_feedback_tick[MOTOR_COUNT];
static volatile bool uart_rearm_required; // 即使控制两拍之间已恢复，也必须先撤力再重新解锁
static volatile uint32_t feedback_interval_ms[MOTOR_COUNT]; // 最近两帧合法反馈的间隔，首帧为 0

// 出处：DOG_四足控制与安全验收方案.md 第 1 节“三条独立计时路径”。
// 15 拍是项目候选值。Core/Src/tim.c 的 TIM8 名义周期为 1 ms，独立于 SysTick。
static constexpr uint8_t control_timeout_ticks = 15U;
static volatile uint8_t control_ticks_left; // 0 表示未启用或已超时，只有 TIM8 扣减
volatile bool control_timeout_latched = false; // 超时后持续发送模式 0，重新拨挡不能解除
volatile bool torque_fault_latched = false; // 非有限力矩锁存，所有参与电机改发模式 0

// ===== 反馈可信度保护：集中调参区（输出轴，未实机标定）=====
// 出处：DOG_四足控制与安全验收方案.md 第 1 节“上电和信号检查”。
// 按本次确认将原候选 0.15 / 0.08 放宽至 0.20 / 0.10，不改变机械限位。
static constexpr float max_delta_pos = 0.20f; // 4 ms 内最大位移，rad，约 11.46°
static constexpr float max_residual = 0.10f;  // 位移与速度积分的最大偏差，rad，约 5.73°
static constexpr uint32_t nominal_interval_ms = 4U; // TIM8 四拍轮发一次
static constexpr float max_speed_rad_s = 30.0f; // motor_task.h 中 24 V 输出轴转速参考值
static constexpr uint32_t allowance_cap_ms = 16U; // 借用方案的冻结时间，只限制位移余量
volatile bool feedback_fault_latched = false; // 异常帧只触发一次，后续保持模式 0
// ===== 反馈可信度保护：集中调参区结束 =====

// 被拒绝的回包单独留存，fault_debug.motors[id] 仍是上次可信值。
struct Rejected_Feedback {
    uint32_t dt_ms;
    uint8_t mode;
    uint8_t error;
    float pos_rad;
    float speed_rad_s;
    float delta_rad;
    float limit_rad;
    float residual_rad;
};

// 四腿遥控测试的当前阶段，急停时也能保存。
enum Phase { Disabled, Hold, FirstCycle, Walking, Returning };
static Phase phase = Disabled;

// 首次故障现场，仅供调试器读取。复位清除，valid 为 true 后再查看。
struct Fault_Debug {
    bool valid;
    Fault_Reason reason;
    uint32_t tick_ms;
    uint8_t control_ticks_left; // 故障时剩余的 TIM8 拍数
    uint8_t motor_id; // 255 表示无特定电机
    uint16_t swc_raw; // 仅急停时保存触发帧的原始值
    Rejected_Feedback rejected; // 仅反馈可信度故障有效
    float raw_torque; // 仅 Fault_NonFiniteTorque 有效，保留限幅前的 NaN 或 ±Inf（N·m）
    int16_t channels[7]; // 主循环最近发布的 CH1～CH7 原始值
    Single_Leg_Stage single_stage;
    Phase four_stage;
    DOG_State dog_state; // 三个阶段字段只看当前编译模式对应的一项
    Motor_Control motors[MOTOR_COUNT]; // 清零前的目标与反馈，力矩单位 N·m
    uint32_t feedback_age_ms[MOTOR_COUNT]; // 未收到反馈时为 UINT32_MAX
    uint32_t interval_ms[MOTOR_COUNT]; // 最近一次回包间隔，与当前反馈年龄分开
    Kine joint[4]; // 最近一次解算的关节角和角速度，rad、rad/s
    Point foot_m[4];
    Point target_m[4];
};
Fault_Debug fault_debug = {};

static void save_fault(Fault_Reason reason, uint8_t motor_id, uint16_t swc_raw,
                       const Rejected_Feedback *rejected, float raw_torque = 0.0f)
{
    // 急停中断和控制共用同一份记录，只让首次报告者写入。
    static bool claimed;
    if (__atomic_test_and_set(&claimed, __ATOMIC_RELAXED))
        return;

    fault_debug.tick_ms = HAL_GetTick();
    fault_debug.control_ticks_left = control_ticks_left;
    fault_debug.reason = reason;
    fault_debug.motor_id = motor_id;
    fault_debug.swc_raw = swc_raw;
    fault_debug.raw_torque = raw_torque;
    if (rejected)
        fault_debug.rejected = *rejected;
    for (uint8_t i = 0; i < 7; ++i)
        fault_debug.channels[i] = g_sbus_channels[i];
    fault_debug.single_stage = single_leg_stage;
    fault_debug.four_stage = phase;
    if (!SINGLE_LEG_REMOTE_TEST && !FOUR_LEG_REMOTE_TEST)
        fault_debug.dog_state = GetNowDogState();
    for (uint8_t id = first_active_motor_id; id < end_active_motor_id; ++id)
    {
        fault_debug.motors[id] = motor[id];
        fault_debug.interval_ms[id] = feedback_interval_ms[id];
        fault_debug.feedback_age_ms[id] = motor[id].feedback_valid ?
            fault_debug.tick_ms - motor_feedback_tick[id] : UINT32_MAX;
    }
    for (uint8_t i = first_active_motor_id / 2U; i < end_active_motor_id / 2U; ++i)
    {
        fault_debug.joint[i] = leg[i].Joint;
        fault_debug.foot_m[i] = leg[i].Foot.p;
        fault_debug.target_m[i] = leg[i].Foot_Target.p;
    }
    __atomic_store_n(&fault_debug.valid, true, __ATOMIC_RELEASE);
}

void capture_fault(Fault_Reason reason, uint8_t motor_id, uint16_t swc_raw)
{
    save_fault(reason, motor_id, swc_raw, nullptr);
}

void motor_torque_fault(uint8_t id, float torque)
{
    // 先拦截 TIM8 的正常发送，再保存现场，沿用首次故障不覆盖的规则。
    torque_fault_latched = true;
    save_fault(Fault_NonFiniteTorque, id, 0U, nullptr, torque);
}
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
static constexpr UART_HandleTypeDef *motor_uart(uint8_t motor_id)
{
    const uint8_t leg_id = motor_id / 2U;
    return (leg_id == Leg_Front_Right || leg_id == Leg_Front_Left) ? &huart2 : &huart3;
}

// 初始化和运行期只处理实际参与轮询的电机串口。
#if SINGLE_LEG_REMOTE_TEST
static constexpr UART_HandleTypeDef *active_ports[] = {motor_uart(single_leg_hip_id)};
#else
static constexpr UART_HandleTypeDef *active_ports[] = {&huart2, &huart3};
#endif

// 各项锁存共用模式 0，正常控制恢复后也不能覆盖。
static bool motor_output_disabled()
{
    return emergency_stop_latched || control_timeout_latched || feedback_fault_latched || torque_fault_latched;
}

// ===== 反馈可信度保护：接收入口唯一判定点 =====
static bool feedback_accepted(uint8_t id, uint32_t dt_ms)
{
    const Motor_Control &last = motor[id];
    // 初始化使能等待期间尚未要求 FOC，第一帧也没有历史位置可比。
    if (last.command_mode != Motor_YS_Status_ENABLE)
        return true;

    const Class_Motor_YS &rx = motor_YS[id];
    const float pos = rx.Get_Now_Pos();
    const float speed = rx.Get_Now_W();
    const float delta = pos - last.measure.Pos;
    // 丢帧时只给超出 4 ms 的部分增加位移余量，最长按 16 ms 算。
    const uint32_t bounded_ms = dt_ms < allowance_cap_ms ? dt_ms : allowance_cap_ms;
    const uint32_t extra_ms = bounded_ms > nominal_interval_ms ? bounded_ms - nominal_interval_ms : 0U;
    const float limit = max_delta_pos + max_speed_rad_s * (extra_ms * 0.001f);
    // 梯形积分保留运动方向，用真实回包间隔（ms 转 s），最后才取绝对值。
    const float residual = fabsf(delta - (last.measure.W + speed) * 0.5f * (dt_ms * 0.001f));

    Fault_Reason reason;
    if (rx.Get_mode() != Motor_YS_Status_ENABLE)
        reason = Fault_FeedbackMode;
    else if (fabsf(delta) > limit)
        reason = Fault_PositionJump;
    else if (residual > max_residual)
        reason = Fault_PositionResidual;
    else
        return true;

    feedback_fault_latched = true;
    const Rejected_Feedback rejected = {dt_ms, rx.Get_mode(), rx.Get_MError(), pos, speed,
                                        delta, limit, residual};
    save_fault(reason, id, 0U, &rejected);
    return false;
}
// ===== 反馈可信度保护：判定结束 =====

// USART2/3 共用接收入口。
static void motor_rx_handler(UART_HandleTypeDef *uart, uint8_t *frame)
{
    auto &port = motor_uart_debug(uart);
    port.frame_received = true;
    if (frame[0] != 0xFD || frame[1] != 0xEE)
    {
        ++port.bad_header;
        return;
    }

    const uint16_t crc = crc_ccitt(frame, RS485_recv_Data_N - 2U);
    if (frame[14] != (crc & 0xFFU) || frame[15] != (crc >> 8))
    {
        ++port.bad_crc;
        return;
    }

    const uint8_t id = frame[2] & 0x0FU;
    if (id < first_active_motor_id || id >= end_active_motor_id || motor_uart(id) != uart)
    {
        ++port.bad_id;
        return;
    }

    // 帧同步只证明串口恢复，电机反馈仍需通过下方的模式和位置检查。
    const uint32_t now = HAL_GetTick();
    port.last_frame_ms = now;
    if (port.waiting_frame)
    {
        port.waiting_frame = false;
        ++port.resync_count;
    }

    // 反馈故障后保留最后可信值，避免后续回包覆盖现场。
    if (feedback_fault_latched)
        return;

    const uint32_t dt_ms = now - motor_feedback_tick[id];
    motor_YS[id].UART_recv(frame); // 先解码到驱动接收缓存，通过后才更新控制数据和时间戳
    // 主动发模式 0 后仍可观察回包，不按运行期 FOC 判据误报。
    if (!motor_output_disabled() && !feedback_accepted(id, dt_ms))
        return;
    if (motor[id].feedback_valid)
        feedback_interval_ms[id] = dt_ms;
    motor_YS_Data_recv(&motor_YS[id], &motor[id]);
    motor_feedback_tick[id] = now;
}

// 出处：DOG_四足控制与安全验收方案.md 第 2 节。单台丢包不重启整路。ai写的
static void service_motor_rx(UART_HandleTypeDef *uart, bool polling)
{
    constexpr uint32_t silence_ms = 20U;
    auto &port = motor_uart_debug(uart);
    const uint32_t last_frame = port.last_frame_ms;
    const uint32_t now = HAL_GetTick();
    if (!port.restart_pending)
    {
        // 初始化逐台询问，尚未轮询时只处理 HAL 明确报告的停收。
        if ((!polling && port.last_restart_status == HAL_OK) ||
            now - last_frame <= silence_ms || now - port.last_attempt_ms <= silence_ms)
            return;
        // 完全静默只重启一次。重启失败或仍收到错帧时，间隔 20 ms 后再试。
        if (port.waiting_frame && !port.frame_received && port.last_restart_status == HAL_OK)
            return;
    }

    if (polling)
    {
        capture_fault(uart == &huart2 ? Fault_USART2Rx : Fault_USART3Rx, UINT8_MAX, 0U);
        uart_rearm_required = true;
        // 保留位置与时间戳用于连续性检查，受影响的每台电机必须重新收到可信反馈。
        for (uint8_t id = first_active_motor_id; id < end_active_motor_id; ++id)
            if (motor_uart(id) == uart)
                motor[id].feedback_valid = 0U;
    }
    port.restart_pending = false;
    port.waiting_frame = true;
    port.frame_received = false;
    port.last_attempt_ms = now;
    ++port.restart_count;
    port.last_restart_status = USART_RX485_restart(uart);
    if (port.last_restart_status != HAL_OK)
        ++port.restart_failures;
}

void motor_uart_service(void)
{
    for (auto *uart : active_ports)
        service_motor_rx(uart, true);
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
        service_motor_rx(huart, false);
        if (motor_output_disabled())
            return false;
        if ((uint32_t)(HAL_GetTick() - start_tick) >= timeout_ms)
        {
            capture_fault(Fault_InitTimeout, id, 0U);
            return false;
        }

        __motor->enable();
        HAL_Delay(1);
    }

    // 接收入口已写入反馈，初始化不再从驱动缓存重复拷贝。
    if (data->error != 0U)
    {
        capture_fault(Fault_MotorError, id, 0U);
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
    // 只启动参与控制的串口，DMA 未启动时不发送使能指令。
    for (auto *uart : active_ports)
    {
        auto &port = motor_uart_debug(uart);
        port.last_restart_status = USART_RX485_init(uart, motor_rx_handler);
        if (port.last_restart_status != HAL_OK)
        {
            capture_fault(uart == &huart2 ? Fault_USART2Rx : Fault_USART3Rx, UINT8_MAX, 0U);
            return 0U;
        }
    }

    for (uint8_t id = first_active_motor_id; id < end_active_motor_id; ++id)
    {
        const bool ready = motor_YS_Init(motor_uart(id), &motor_YS[id], id, &motor[id]);
        // 失败或急停时，向已尝试使能的电机发送失能帧，包括当前电机。
        if (!ready || motor_output_disabled())
        {
            for (uint8_t active = first_active_motor_id; active <= id; ++active)
            {
                motor_YS[active].lose();
                HAL_Delay(1);
            }
            return 0U;
        }
    }

    // 20 ms 从轮询开始算，排除顺序使能其他电机花费的时间。
    for (auto *uart : active_ports)
        motor_uart_debug(uart).last_attempt_ms = HAL_GetTick();
    return 1U;
}

void control_output_commit(bool active)
{
    // 首次解锁先覆盖第一轮计算，之后只在所有参与电机写完时续期。
    if (!motor_output_disabled())
        control_ticks_left = active ? control_timeout_ticks : 0U;
}

// TIM8 每拍先检查，再选择发送源。单腿的两个空拍也必须计时。
void motor_task()
{
    if (!motor_output_disabled() && control_ticks_left != 0U && --control_ticks_left == 0U)
    {
        control_timeout_latched = true;
        capture_fault(Fault_ControlTimeout, UINT8_MAX, 0U);
    }
#if SINGLE_LEG_REMOTE_TEST  //单腿测试
    static constexpr uint8_t send_ids[][1] = {{single_leg_hip_id}, {single_leg_knee_id}};
    // 每 4 ms 依次发送髋、膝，再空两拍。急停时仍每 1 ms 轮发失能指令。
    static uint8_t tick = 0;
    const uint8_t send_phase = tick++ % 4U;
    if (send_phase >= 2U && !motor_output_disabled())
        return;
#else
    // 每行对应 TIM8 的 1 ms，左列走 USART2，右列走 USART3，四拍轮完八台。
    static constexpr uint8_t send_ids[][2] = {{0, 2}, {1, 3}, {6, 4}, {7, 5}};
#endif
    static uint8_t slot = 0;
    for (uint8_t id : send_ids[slot])
    {
        // 超时、反馈故障沿用 SWC 的全零帧。模式 0 见 Device/unitree/motor_YS.h
        // 的 Motor_YS_Status_DISABLE。只覆盖发送源，恢复计算也不能覆盖锁存。
        static const Motor_Control disabled = {};
        motor_YS_Data_send(&motor_YS[id], motor_output_disabled() ? &disabled : &motor[id]);
        motor_YS[id].UART_send();
    }
    if (++slot == sizeof(send_ids) / sizeof(send_ids[0]))
        slot = 0;
}
////////////////////////////////////////////////////////////////////
//此处往下全都是ai写的测试代码

Single_Leg_Stage single_leg_stage = Single_Leg_Return;
Single_Leg_Debug single_leg_debug = {};

// 悬空遥控测试，X、Z 刚度相同，单位 N/m。
static constexpr float test_kp = SINGLE_LEG_REMOTE_TEST ? 900.0f : 1200.0f;
// 单腿步长 4 cm，四腿步长 3 cm（相对解锁位置前后各 1.5 cm）。
static constexpr float test_step_length = SINGLE_LEG_REMOTE_TEST ? 0.040f : 0.030f;
static constexpr float test_step_height = SINGLE_LEG_REMOTE_TEST ? 0.050f : 0.030f; // 抬脚高度，单位 m
static constexpr uint32_t test_stance_ms = SINGLE_LEG_REMOTE_TEST ? 1500U : 600U; // 单腿回程或四腿半周期，单位 ms
static constexpr uint32_t test_swing_ms = SINGLE_LEG_REMOTE_TEST ? 1500U : 400U; // 摆动时长，单位 ms
static constexpr uint32_t four_leg_return_ms = 1500U; // 四腿悬空收步时间，单位 ms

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

bool motor_active_feedback_ready(void)
{
    // 复用原有反馈失效分支，三种模式均清零并要求 SWB 先低后高。
    if (uart_rearm_required)
    {
        uart_rearm_required = false;
        return false;
    }
    // 采集四足参考时仍用 motor_all_feedback_ready，避免把等待回包记成故障。
    for (uint8_t id = first_active_motor_id; id < end_active_motor_id; ++id)
    {
        if (!motor_feedback_ready(id))
        {
            capture_fault(motor[id].error ? Fault_MotorError : Fault_FeedbackTimeout, id, 0U);
            return false;
        }
    }
    return true;
}

static foot test_step(uint8_t id, Point start, uint32_t phase_elapsed_ms, bool swing, float length)
{
    const uint32_t phase_ms = swing ? test_swing_ms : test_stance_ms;
    const float front_x = start.x + length;
    // 以手动摆腿的高度为地面，贝塞尔局部 Z 向下，抬脚用负偏移。
    foot target = {};
    target.p = bezier_trajectory(id, swing ? start.x : front_x, start.z,
                                 swing ? front_x : start.x, start.z,
                                 swing ? -test_step_height : 0.0f, 0.0f, start.z,
                                 phase_ms * 0.001f, phase_elapsed_ms * 0.001f, &target.v);
    return target;
}

static bool test_stick_moved()
{
    const float stick_x = g_sbus_channels[0] - SBUS_MID;
    const float stick_z = g_sbus_channels[1] - SBUS_MID;
    return stick_x * stick_x + stick_z * stick_z >= SBUS_STICK_THRESHOLD * SBUS_STICK_THRESHOLD;
}

static void apply_test_torque(LEG *test_leg, const foot &target)
{
    // 摆动、回程和保持共用足端 PD，悬空测试不加前馈或额外关节力矩。
    PD gains = {};
    gains.Kp_x = gains.Kp_z = test_kp;
    gains.Kd_x = gains.Kd_z = suspended_kd_z;
    test_leg->Foot_Target = target;
    Apply_Foot_Target_Force(test_leg, &gains, 0.0f);
}

// 两种测试只记录控制期间的掉线和异常挡位，正常拨低不占用快照。
static void record_test_remote_fault(bool online, int16_t swb)
{
    if (!online)
        capture_fault(Fault_RemoteOffline, UINT8_MAX, 0U);
    else if (swb != SBUS_LOW && swb != SBUS_HIGH)
        capture_fault(Fault_InvalidSWB, UINT8_MAX, 0U);
}

void single_leg_remote_test(void)
{
    const uint32_t cycle_ms = test_swing_ms + test_stance_ms;
    const uint32_t neutral_ms = 150U;
    static bool reference_captured = false;
    static bool switch_released = false;
    static uint32_t last_update_tick = 0U;
    static uint32_t start_tick; // 当前步态周期或保持的起点，Settle 转 Hold 时连续计时。
    static uint32_t last_outside_tick;
    static Point start;

    const uint32_t now = HAL_GetTick();
    if (now - last_update_tick < 2U)
        return;
    last_update_tick = now;

    LEG *test_leg = &leg[single_leg_id];
    Param *param = &test_leg->const_param;
    // [Codex 修改] 单腿测试只依赖所选两台反馈，也只设置这两台增益。
    const bool feedback_ready = motor_active_feedback_ready();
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
    if (feedback_ready && single_leg_stage != Single_Leg_Disabled && single_leg_stage != Single_Leg_Return)
        record_test_remote_fault(ready, swb);
    // 低挡同步实测关节角和足端位置，便于解锁前检查姿态，不锁存摆腿过程中的越界。
    if (feedback_ready && swb == SBUS_LOW)
        Get_Now_Pos_Spd(single_leg_id);

    // SWB 低挡允许手动摆腿，从解锁首拍起检查实测关节角。
    if (!ready || swb != SBUS_HIGH || !switch_released ||
        !joint_limits_ok(single_leg_id, single_leg_id + 1U))
    {
        switch_released = ready && swb == SBUS_LOW;
        test_leg->Motor_Torque = {};
        motor[single_leg_hip_id].target.T = 0.0f;
        motor[single_leg_knee_id].target.T = 0.0f;
        control_output_commit(false);
        single_leg_stage = Single_Leg_Disabled;
        single_leg_debug.stage_elapsed_ms = 0U;
        single_leg_debug.settled_ms = 0U;
        return;
    }

    if (single_leg_stage == Single_Leg_Disabled)
    {
        control_output_commit(true);
        start = test_leg->Foot.p;
        start_tick = now;
        last_outside_tick = now - neutral_ms;
        single_leg_stage = Single_Leg_Hold;
    }

    const bool outside = test_stick_moved();
    if (outside)
        last_outside_tick = now;
    const uint32_t centered_ms = now - last_outside_tick;

    if (single_leg_stage == Single_Leg_Hold || single_leg_stage == Single_Leg_Settle)
    {
        if (outside)
        {
            start_tick = now;
            single_leg_stage = Single_Leg_Swing;
        }
        else if (centered_ms >= neutral_ms)
        {
            single_leg_stage = Single_Leg_Hold;
        }
    }

    foot target = {start, {}};
    uint32_t stage_elapsed_ms = now - start_tick;
    if (single_leg_stage == Single_Leg_Swing || single_leg_stage == Single_Leg_Stance)
    {
        if (stage_elapsed_ms >= cycle_ms && outside)
        {
            start_tick = now;
            stage_elapsed_ms = 0U;
        }

        if (stage_elapsed_ms < cycle_ms)
        {
            const bool swing = stage_elapsed_ms < test_swing_ms;
            single_leg_stage = swing ? Single_Leg_Swing : Single_Leg_Stance;
            if (!swing)
                stage_elapsed_ms -= test_swing_ms;
            target = test_step(single_leg_id, start, stage_elapsed_ms, swing, test_step_length);
        }
        else
        {
            // 步末锁定实测足端，等待回中确认期间也保持同一目标。
            start = test_leg->Foot.p;
            start_tick = now;
            stage_elapsed_ms = 0U;
            target.p = start;
            single_leg_stage = centered_ms >= neutral_ms ? Single_Leg_Hold : Single_Leg_Settle;
        }
    }

    single_leg_debug.update_count++;
    single_leg_debug.stage_elapsed_ms = stage_elapsed_ms;
    single_leg_debug.settled_ms = centered_ms < neutral_ms ? centered_ms : neutral_ms;
    apply_test_torque(test_leg, target);
    control_output_commit(true); // 主循环未到 2 ms 提前返回时不能续期
}

// 每条腿以手动摆放的位置为中心，第一半步从中心出发，后续在前后半步之间往复。
static void four_leg_test_step(uint8_t i, Point center, uint32_t elapsed_ms, bool first_step)
{
    const uint32_t phase_ms = elapsed_ms % test_stance_ms;
    const bool first_pair = i == Leg_Front_Right || i == Leg_Rear_Left;
    const bool swing = first_pair == (elapsed_ms < test_stance_ms);
    const float half = test_step_length * 0.5f;
    const float end_x = center.x + (swing ? half : -half);
    const float start_x = first_step ? center.x : center.x + (swing ? -half : half);
    const float length = swing ? end_x - start_x : start_x - end_x;
    center.x = swing ? start_x : end_x;

    // 700 ms 摆动居中放入 1 s 支撑窗口，首尾各保持 150 ms。
    uint32_t t = phase_ms;
    const uint32_t wait_ms = (test_stance_ms - test_swing_ms) / 2U;
    if (swing)
    {
        t = phase_ms < wait_ms ? 0U : phase_ms - wait_ms;
        if (t > test_swing_ms)
            t = test_swing_ms;
    }
    // 贝塞尔起点已有向上速度，等待起步时目标速度须为零。
    const foot target = swing && phase_ms < wait_ms ? foot{center, {}} : test_step(i, center, t, swing, length);
    apply_test_torque(&leg[i], target);
}

void four_leg_remote_test(void)
{
    static bool switch_released = false;
    static uint32_t start_tick;
    static Point center[4]; // 解锁时记录，收步后保留，防止再次起步时中心漂移。
    static float return_x[4]; // 周期末的足端目标 X（m），避免跟踪误差引起收步目标跳变。

    const bool feedback_ready = motor_active_feedback_ready();
    const bool ready = feedback_ready && SBUS_IsOnline();
    const int16_t swb = g_sbus_channels[5];
    if (feedback_ready && phase != Disabled)
        record_test_remote_fault(ready, swb);
    // 任意一腿越界或反馈失效，八台电机同时撤销目标力矩。
    if (!ready || swb != SBUS_HIGH || !switch_released || !joint_limits_ok(0, 4))
    {
        switch_released = ready && swb == SBUS_LOW;
        phase = Disabled;
        for (auto &l : leg)
            l.Motor_Torque = {};
        for (auto &m : motor)
            m.target.T = 0.0f;
        control_output_commit(false);
        return;
    }

    const uint32_t now = HAL_GetTick();
    const bool outside = test_stick_moved();
    if (phase == Disabled)
    {
        control_output_commit(true);
        start_tick = now;
        for (uint8_t i = 0; i < 4; ++i)
            center[i] = leg[i].Foot.p;
        phase = Hold;
    }
    if (phase == Hold && outside)
    {
        start_tick = now;
        phase = FirstCycle;
    }
    // 回中后走完当前周期再收步。收步期间推杆不打断轨迹。
    if ((phase == FirstCycle || phase == Walking) && now - start_tick >= 2U * test_stance_ms)
    {
        if (outside)
        {
            start_tick += 2U * test_stance_ms;
            phase = Walking;
        }
        else
        {
            phase = Returning;
            start_tick = now;
            for (uint8_t i = 0; i < 4; ++i)
                return_x[i] = leg[i].Foot_Target.p.x;
        }
    }
    const uint32_t elapsed = now - start_tick;
    if (phase == Returning && elapsed >= four_leg_return_ms)
        phase = Hold;
    for (uint8_t i = 0; i < 4; ++i)
    {
        if (phase == Returning)
        {
            // 复用摆腿贝塞尔曲线，抬高量为零，沿解锁高度水平收回，首尾速度为零。
            const Point end = center[i];
            foot target = {};
            target.p = bezier_trajectory(i, return_x[i], end.z, end.x, end.z,
                                         0.0f, 0.0f, end.z, four_leg_return_ms * 0.001f,
                                         elapsed * 0.001f, &target.v);
            apply_test_torque(&leg[i], target);
        }
        else if (phase == Hold)
            apply_test_torque(&leg[i], {center[i], {}});
        else
            four_leg_test_step(i, center[i], elapsed, phase == FirstCycle && elapsed < test_stance_ms);
    }
    control_output_commit(true); // 四腿全部完成后才续期
}

