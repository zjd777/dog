/*
 * 工程文件说明（注释整理，不修改程序逻辑）
 * 文件：Corgi_for_ROBOCON/corgi/My/action.h
 * 作用：基础动作与状态机回调。
 * 用途：组织起立、下蹲、保持等动作；依赖原腿模型、动作参数和电机接口。
 * 主要符号（节选）：Stand_Up、Squat_Down、Abs_Diff_Judge、Judge_Keep_State、Keep_All_Leg、Keep_One_Leg。
 * 依赖：dog.h、stdbool.h、math.h。
 * 注意：仅统一编码并补注释，不修复原算法、通信、超时或安全联锁问题；移植前按当前硬件检查依赖。
 * 编码：UTF-8；原作者、版权声明和自动生成标记保留。
 */
/*
 * 文件：action.h
 * 用途：基础动作与状态回调。
 * 说明：定义基础动作参数、虚拟力控制参数及站立、蹲下、足端保持等接口。
 */
#ifndef _ACTION_H
#define _ACTION_H

#include "dog.h"
#include "stdbool.h"
#include "math.h"

// 正式四足：0 沿用悬空零前馈，1 仅测试承重起立、保持和下蹲，禁止起步。
#ifndef STAND_LOAD_TEST
#define STAND_LOAD_TEST 0
#endif

// 首轮调试确认值。单腿、四腿遥控和正式悬空共用，X/Z 刚度 N/m、阻尼 N·s/m。
#define SUSPENDED_KP 300.0f
#define SUSPENDED_KD 11.0f
#define SUSPENDED_PD {.Kp_x = SUSPENDED_KP, .Kd_x = SUSPENDED_KD, \
                      .Kp_z = SUSPENDED_KP, .Kd_z = SUSPENDED_KD, .Feedforward_z = 0.0f}

// 仅正式承重组允许使用较高限幅。遥控测试始终按悬空处理。
#define LOAD_POSTURE_ACTIVE (STAND_LOAD_TEST && !SINGLE_LEG_REMOTE_TEST && !FOUR_LEG_REMOTE_TEST)
#if LOAD_POSTURE_ACTIVE
#define OUTPUT_TORQUE_LIMIT_NM 23.0f
#else
#define OUTPUT_TORQUE_LIMIT_NM 12.0f
#endif

// 独立前馈开关：实测后再开启。关闭时也跳过起立前的预加载等待。
#ifndef STAND_FEEDFORWARD_ENABLE
#define STAND_FEEDFORWARD_ENABLE 0
#endif

typedef enum
{
  Launch = 0,
  Run = 1,
  Finish = 2,
} action_state;

typedef struct
{
  // 全状态通用参数
  action_state Launch_Flag;
  Point Init_Pos[4];

  // Keep状态参数
  float Max_Diff;
  PD VMC_Stance_Keep[4];  // Keep状态VMC支撑相参数
  Pos_motor Posctrl_keep; // Keep状态电机位控参数
	uint8_t keep_type;      // Keep类型
	
  // Stand状态参数
  float stand_height[4];
  float stand_tm;
  PD VMC_Swing_Stand[4];   // Stand状态VMC摆动相参数
  Pos_motor Posctrl_stand; // stand状态电机位控参数

  // Squat状态参数;
  float squat_x[4];
  float squat_z[4];
  float squat_tm;
  PD VMC_Swing_Squat[4];   // Squat状态VMC摆动相参数
  Pos_motor Posctrl_Squat; // Squat状态电机位控参数

} action_param;

extern action_param Action_Param;

#ifdef __cplusplus
extern "C" {
#endif
extern bool posture_timed_out; // 姿态超时后禁止行走，下一次姿态动作到位后解除。
bool Is_Low_Posture(void);
#ifdef __cplusplus
}
#endif
void Stand_Up(float t, float tm, float *h);
void Squat_Down(float t, float tm, float *x, float *z);
bool Abs_Diff_Judge(float a, float b, float Max_Diff);
bool Judge_Keep_State(void);
void Keep_All_Leg(float X0, float X1, float X2, float X3, float Z0, float Z1, float Z2, float Z3, const PD *Stance,
                  float feedforward_scale);
void Keep_One_Leg(uint8_t legid, float X, float Z, PD *Stance);

#endif
