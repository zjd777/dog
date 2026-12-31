/*
 * 工程文件说明
 * 文件：DM02_control-main/dm02_motor/User_File/task/motor_task.h
 * 作用：宇树电机任务入口声明。
 * 用途：声明 motor_task_init 和 motor_task，供控制任务调用。
 * 主要符号（节选）：motor_task_init、motor_task。
 * 依赖：struct_typedef.h。
 */
#ifndef MOTOR_TASK_H
#define MOTOR_TASK_H

#ifdef __cplusplus

extern "C"
{
#endif
	
#include <stdbool.h>
#include "struct_typedef.h"

#define MOTOR_COUNT 8U

// 两个测试开关均为 0 时使用正式四足状态机。
#ifndef SINGLE_LEG_REMOTE_TEST
#define SINGLE_LEG_REMOTE_TEST 0 // 仅初始化 single_leg_id 对应的两台电机。
#endif
#ifndef FOUR_LEG_REMOTE_TEST
#define FOUR_LEG_REMOTE_TEST 0 // 置 1 时仅测试八电机悬空对角步态，跳过起立。
#endif
#if SINGLE_LEG_REMOTE_TEST && FOUR_LEG_REMOTE_TEST
#error "Select only one remote test mode"
#endif

/* 上层统一使用减速器输出端的 rad、rad/s、N·m，槽号不是通信 ID。 */
typedef struct
{
    float Pos;
    float W;
    float T;
} Motor_Value;
/* 各运行方式均用 command_mode=1（FOC）；P/W/T 指 target.Pos/W/T。
 * 位控：P=目标位置，W=目标速度（保持时为0），T=0，K_p>0，K_w>=0（提供阻尼）。
 * 速度：W=目标速度，T=0，K_p=0，K_w>0；P不起作用。
 * 阻尼：W=T=K_p=0，K_w>0；P不起作用，不保持原位置。
 * 力矩（含足端VMC）：T=目标力矩，K_p=K_w=0；P/W不起作用。
 * 零力矩：T=K_p=K_w=0；P/W不起作用，不保持位置。
 * 输出力矩=T+K_p*(P-反馈位置)+K_w*(W-反馈速度)。
 * 以下为输出轴端的协议表示范围，不是实际可用上限：
 * P约±65051 rad（多圈），W约±127 rad/s，T约±810 N·m；
 * K_p约0~1025.72 N·m/rad，K_w约0~1025.72 N·m/(rad/s)。
 * 厂家最大输出力矩23.7 N·m、最高转速30 rad/s（24V），非持续同时工作点。
 * 两种遥控测试共用输出轴力矩限幅，电机内置增益均为 0。
 * 逆解关节角约束：髋[-100,+10]°，膝朝后时相对膝角[0,+170]°；须经标定转换到P。
 * 上述协议范围、关节角约束是说明，本结构体及发送层不自动实施限幅。
 */
typedef struct
{
    Motor_Value target;
    Motor_Value measure;
    float K_p;                 // 输出端 N·m/rad
    float K_w;                 // 输出端 N·m/(rad/s)
    uint8_t command_mode;       // 0：锁定；1：FOC
    uint8_t mode;               // 电机实际反馈模式
    uint8_t feedback_valid;     // 未收到合法反馈的槽保持为0
    uint8_t error;
    float temperature;
} Motor_Control;

extern Motor_Control motor[MOTOR_COUNT];
extern volatile uint32_t motor_feedback_tick[MOTOR_COUNT]; // 最近合法反馈的 HAL 毫秒时间

typedef enum
{
    Single_Leg_Return = 0,
    Single_Leg_Hold,
    Single_Leg_Prepare,
    Single_Leg_Stance,
    Single_Leg_Swing,
    Single_Leg_Disabled,
    Single_Leg_Settle,
} Single_Leg_Stage;

extern Single_Leg_Stage single_leg_stage;

typedef struct
{
    uint32_t update_count;
    uint32_t stage_elapsed_ms;
    uint32_t settled_ms;
    float boot_pos[2];
    float reference_pos[2];
    float return_error_deg[2];
} Single_Leg_Debug;

extern Single_Leg_Debug single_leg_debug;
//

struct Pos_motor;
/* 仅设置全部逻辑槽的增益，不发送、不使能。 */
void Set_All_Motor_Param(const struct Pos_motor *param);

// void motor_task_init();
uint8_t motor_task_init(void);
void motor_uart_service(void); // 主循环处理电机串口接收恢复
bool motor_all_feedback_ready(void);
bool motor_active_feedback_ready(void); // 运行中检查参与控制的电机，并记录首次故障。
extern volatile bool control_timeout_latched; // TIM8 输出超时锁存，仅复位清除
extern volatile bool feedback_fault_latched; // 模式或位置异常，锁存模式 0 至复位
extern volatile bool torque_fault_latched; // 原始力矩非有限，锁存模式 0 至复位
void motor_torque_fault(uint8_t id, float torque); // 通信 ID、限幅前输出轴力矩（N·m）
void control_output_commit(bool active); // 解锁开始计时，完整更新后续期，撤力完成后停计
void motor_task();
void single_leg_remote_test(void);
void four_leg_remote_test(void);
#ifdef __cplusplus
};

#endif

#endif
