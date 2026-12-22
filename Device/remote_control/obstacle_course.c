/*
 * 工程文件说明（注释整理，不修改程序逻辑）
 * 文件：Corgi_for_ROBOCON/corgi/My/obstacle_course.c
 * 作用：障碍赛遥控动作映射。
 * 用途：将原遥控通道映射到步态参数、方向和状态请求；通道标定与动作绑定属于原机。
 * 主要符号（节选）：GamePad_Control_Obs、GamePad_Control_Country。
 * 依赖：pos_ctrl.h、dog.h、walk.h、math.h、stm32h7xx.h、sbus.h、fsm.h 等（完整依赖见下方 include）。
 * 注意：仅统一编码并补注释，不修复原算法、通信、超时或安全联锁问题；移植前按当前硬件检查依赖。
 * 编码：UTF-8；原作者、版权声明和自动生成标记保留。
 */
/*
 * 文件：obstacle_course.c
 * 用途：障碍赛遥控动作编排。
 * 说明：读取 SBUS 摇杆与开关，设置步态和控制模式，并按障碍赛或越野操作选择站立、行走、跳跃等动作。
 */
#include "pos_ctrl.h"
#include "dog.h"
#include "walk.h"
#include "math.h"
#include <stdlib.h>
#include "stm32h7xx.h"
// #include "sbus.h"
#include "bsp_sbus.h"
#include "walk.h"
#include "fsm.h"
#include "obstacle_course.h"
// #include "Backflip.h"

/*
右摇杆 前后左右
左摇杆:
					无
		跳跃      后空翻
					无
后空翻：
在双木桥上 左腿对齐双木桥中间横杆的正中间
靠最右面原地起跳，第一次第二次都是
台阶 靠最右边 腿最长关节处和楼梯差不多重合

跳跃：
GroundForward在楼梯上往上跳 脚在楼梯中间 身体靠左防止掉下去
 下台阶：步高0.02 周期0.8 下沉步高0 步长0.08 偏航修正Kp0.015 最大修正步长0.06 力控 加垂直于地面修正
斜坡+在路上走：步高0.04 周期0.3 下沉步高0 步长0.03 偏航修正Kp0.015 最大修正步长0.06 位控 不加垂直于地面和任何俯仰修正 记得一换步态
微调步态：步高0.02 周期0.5 下沉步高0 步长0.007 偏航修正Kp0.015 最大修正步长0.008 力控 加垂直于地面修正

左二二状态拨杆：
拨上去keep 拨下来Walk

右二二状态拨杆：
拨上去正走 拨下来反走
*/

// 保留原摇杆识别范围，原 ±40 换算为 SBUS 原始值 ±64。
#define OBS_STICK_WINDOW 64

float std_step_length[3] = {0.1, 0.08, 0.035};
//用来处理遥控发来的数据，把通道的值转换成步态参数，写进全局变量Action_Param，gait_param让waik_away来读取
void GamePad_Control_Obs(void)
{
	if ((abs(g_sbus_channels[2] - SBUS_MID) <= OBS_STICK_WINDOW) && (abs(g_sbus_channels[3] - SBUS_LOW)) <= OBS_STICK_WINDOW && (g_sbus_channels[5] == SBUS_LOW))
	{
		if (GetNextDogState() != Jump)
		{
			Change_Ctrl_State(Pos_Ctrl);
			Change_Dog_Pitch_State(Follow_Ground);
			ChangeDogState(Jump);
		}
	}
	// 后空翻暂缓，保留原遥控分支。
//	else if ((abs(g_sbus_channels[2] - SBUS_MID) <= OBS_STICK_WINDOW) && ((abs(g_sbus_channels[3] - SBUS_HIGH)) <= OBS_STICK_WINDOW) && (g_sbus_channels[5] == SBUS_LOW))
//	{
//		if (GetNextDogState() != Backflip)
//		{
//			Change_Ctrl_State(Force_Ctrl);
//			Change_Dog_Pitch_State(Follow_Dog);
//			ChangeDogState(Backflip);
//		}
//	}
	
	else if ((abs(g_sbus_channels[2] - SBUS_HIGH) <= OBS_STICK_WINDOW) && ((abs(g_sbus_channels[3] - SBUS_MID)) <= OBS_STICK_WINDOW) && (g_sbus_channels[5] == SBUS_LOW))
	{
		SetDogChangeAble(ENABLE);
		ChangeDogState(Stand);
		SetDogChangeAble(ENABLE);
		ChangeDogState(Keep);
		Action_Param.stand_height[0] = 0.2f;
		Action_Param.stand_height[1] = 0.2f;
		Action_Param.stand_height[2] = 0.2f;
		Action_Param.stand_height[3] = 0.2f;
	}

	else if ((abs(g_sbus_channels[2] - SBUS_LOW) <= OBS_STICK_WINDOW) && ((abs(g_sbus_channels[3] - SBUS_MID)) <= OBS_STICK_WINDOW) && (g_sbus_channels[5] == SBUS_LOW))
	{
		Action_Param.stand_height[0] = 0.1475f;
		Action_Param.stand_height[1] = 0.1475f;
		Action_Param.stand_height[2] = 0.1475f;
		Action_Param.stand_height[3] = 0.1475f;
		SetDogChangeAble(ENABLE);
		ChangeDogState(Stand);
		SetDogChangeAble(ENABLE);
		ChangeDogState(Keep);
		Change_Ctrl_State(Pos_Ctrl);

	}
	else if ((abs(g_sbus_channels[2] - SBUS_MID) <= OBS_STICK_WINDOW) && ((abs(g_sbus_channels[3] - SBUS_MID)) <= OBS_STICK_WINDOW) && (g_sbus_channels[5] == SBUS_LOW))
	{
		if (GetNextDogState() != Keep)
		{
			Change_Dog_Pitch_State(Follow_Ground);			
			ChangeDogState(Keep);
		}
	}
	else if ((abs(g_sbus_channels[2] - SBUS_MID) <= OBS_STICK_WINDOW) && ((abs(g_sbus_channels[3] - SBUS_MID)) <= OBS_STICK_WINDOW) && (g_sbus_channels[5] == SBUS_HIGH))
	{
		if (GetNextDogState() != Walk)
		{
			Change_Dog_Pitch_State(Follow_Ground);			
			ChangeDogState(Walk);
		}
	}

	if ((g_sbus_channels[4] == SBUS_LOW) && (GetNowDogState() == Keep))
	{
		gait_param.step_height = 0.045f;
		gait_param.term = 0.8f;
		gait_param.step_height_down = 0;
		gait_param.std_step_length = 0.08f;
		gait_param.VMC_Euler_Walk.Kp_x = 0.0045f;
		gait_param.Yaw_max = 0.04;
		Change_Ctrl_State(Force_Ctrl);
		Change_Dog_Pitch_State(Follow_Ground);
	}
	else if ((g_sbus_channels[4] == SBUS_MID) && (GetNowDogState() == Keep) /* && (Backfliptype != Second_Flip) */) // 斜坡+在路上走
	{
		gait_param.step_height = 0.05f;
		gait_param.term = 0.3f;
		gait_param.step_height_down = 0;
		gait_param.std_step_length = 0.08f;
		gait_param.VMC_Euler_Walk.Kp_x = 0.0025f;
		gait_param.Yaw_max = 0.03f;
		Change_Ctrl_State(Pos_Ctrl);
		Change_Dog_Pitch_State(Follow_Dog);
	}
	else if ((g_sbus_channels[4] == SBUS_HIGH) && (GetNowDogState() == Keep)) // 微调步态
	{
		gait_param.step_height = 0.02f;
		gait_param.term = 0.4f;
		gait_param.step_height_down = 0;
		gait_param.std_step_length = 0.01f;
		gait_param.VMC_Euler_Walk.Kp_x = 0.0005;
		gait_param.Yaw_max = 0.008;
		Change_Ctrl_State(Pos_Ctrl);
		Change_Dog_Pitch_State(Follow_Ground);
	}

	if ((g_sbus_channels[6] == SBUS_HIGH) && (GetNowDogState() != Walk))
	{
		Set_Walk_Dire(Back);
	}
	else if ((g_sbus_channels[6] == SBUS_LOW) && (GetNowDogState() != Walk))
	{
		Set_Walk_Dire(Front);
	}
	
	float CHx = g_sbus_channels[0] - SBUS_MID;
	float CHy = g_sbus_channels[1] - SBUS_MID;

	if (sqrtf(CHx * CHx + CHy * CHy) < SBUS_STICK_THRESHOLD)
	{
		Euler_Angle.Gamepad_Last_Yaw = 0;
		Euler_Angle.Target_Yaw = Euler_Angle.Yaw;
		gait_param.std_step_length = 0;
	}
	else
	{
		if (g_sbus_channels[4] == SBUS_LOW)
		{
			gait_param.std_step_length = std_step_length[0];
		}
		else if (g_sbus_channels[4] == SBUS_MID)
		{
			gait_param.std_step_length = std_step_length[1];
		}
		else if (g_sbus_channels[4] == SBUS_HIGH)
		{
			gait_param.std_step_length = std_step_length[2];
		}
		float Dleta_Angle1, Dleta_Angle2;
		float now_ctrl_yaw = atan2f(-CHx, CHy) * 57.296f;
		if (fabs(now_ctrl_yaw) <= 15)
			now_ctrl_yaw = 0.00000001;
		if (Euler_Angle.Gamepad_Last_Yaw == 0)
		{
			Euler_Angle.Target_Yaw += now_ctrl_yaw;
			Euler_Angle.Gamepad_Last_Yaw = now_ctrl_yaw;
		}

		if (now_ctrl_yaw > (Euler_Angle.Gamepad_Last_Yaw))
		{
			Dleta_Angle1 = now_ctrl_yaw - Euler_Angle.Gamepad_Last_Yaw;
			Dleta_Angle2 = -360.0f + now_ctrl_yaw - Euler_Angle.Gamepad_Last_Yaw;
		}
		else
		{
			Dleta_Angle1 = now_ctrl_yaw - Euler_Angle.Gamepad_Last_Yaw;
			Dleta_Angle2 = 360.0f + now_ctrl_yaw - Euler_Angle.Gamepad_Last_Yaw;
		}

		if ((fabs(Dleta_Angle1)) > (fabs(Dleta_Angle2)))
		{
			Euler_Angle.Target_Yaw += Dleta_Angle2;
		}
		else
		{
			Euler_Angle.Target_Yaw += Dleta_Angle1;
		}
		Euler_Angle.Gamepad_Last_Yaw = now_ctrl_yaw;
	}
}


void GamePad_Control_Country(void)
{
	if ((abs(g_sbus_channels[2] - SBUS_MID) <= OBS_STICK_WINDOW) && (abs(g_sbus_channels[3] - SBUS_LOW)) <= OBS_STICK_WINDOW && (g_sbus_channels[5]) == SBUS_LOW)
	{
		if (GetNextDogState() != Jump)
		{
			Change_Ctrl_State(Pos_Ctrl);
			Change_Dog_Pitch_State(Follow_Ground);
			ChangeDogState(Jump);
		}
	}
//	else if ((abs(g_sbus_channels[2] - SBUS_MID) <= OBS_STICK_WINDOW) && ((abs(g_sbus_channels[3] - SBUS_HIGH)) <= OBS_STICK_WINDOW) && (g_sbus_channels[5]) == SBUS_LOW)
//	{
//		if (GetNextDogState() != Backflip)
//		{
//			Change_Ctrl_State(Force_Ctrl);
//			Change_Dog_Pitch_State(Follow_Dog);
//			ChangeDogState(Backflip);
//		}
//	}
	else if ((abs(g_sbus_channels[2] - SBUS_MID) <= OBS_STICK_WINDOW) && ((abs(g_sbus_channels[3] - SBUS_MID)) <= OBS_STICK_WINDOW) && (g_sbus_channels[5]) == SBUS_LOW)
	{
		if (GetNextDogState() != Keep)
		{
			Change_Dog_Pitch_State(Follow_Ground);			
			ChangeDogState(Keep);
		}
	}
	else if ((abs(g_sbus_channels[2] - SBUS_MID) <= OBS_STICK_WINDOW) && ((abs(g_sbus_channels[3] - SBUS_MID)) <= OBS_STICK_WINDOW) && (g_sbus_channels[5]) == SBUS_HIGH)
	{
		if (GetNextDogState() != Walk)
		{
			Change_Dog_Pitch_State(Follow_Ground);			
			ChangeDogState(Walk);
		}
	}

	if ((g_sbus_channels[4] == SBUS_LOW) && (GetNowDogState() == Keep))
	{
//		if(g_sbus_channels[7] == SBUS_LOW) // 下台阶
//		{
				gait_param.step_height = 0.05f;
				gait_param.term = 0.65f;
				gait_param.step_height_down = 0.005f;
				gait_param.std_step_length = 0.15f;
				gait_param.VMC_Euler_Walk.Kp_x = 0.0045f;
				gait_param.Yaw_max = 0.03f;
				Change_Ctrl_State(Force_Ctrl);
				Change_Dog_Pitch_State(Follow_Ground);
//		}
//		if(g_sbus_channels[7] == SBUS_MID) // 双木桥走
//		{
//				gait_param.step_height = 0.02f;
//				gait_param.term = 0.5f;
//				gait_param.step_height_down = 0;
//				gait_param.std_step_length = 0.08f;
//				gait_param.VMC_Euler_Walk.Kp_x = 0.01;
//				gait_param.Yaw_max = 0.04;
//				Change_Ctrl_State(Pos_Ctrl);
//				Change_Dog_Pitch_State(Follow_Ground);
//		}
	}
	else if ((g_sbus_channels[4] == SBUS_MID) && (GetNowDogState() == Keep) /* && (Backfliptype != Second_Flip) */) // 斜坡+在路上走
	{
		gait_param.step_height = 0.05f;
		gait_param.term = 0.15f;
		gait_param.step_height_down = 0;
		gait_param.std_step_length = 0.15f;
		gait_param.VMC_Euler_Walk.Kp_x = 0.0025f;
		gait_param.Yaw_max = 0.03f;
		Change_Ctrl_State(Pos_Ctrl);
		Change_Dog_Pitch_State(Follow_Ground);
	}
	else if ((g_sbus_channels[4] == SBUS_HIGH) && (GetNowDogState() == Keep)) // 微调步态
	{
		gait_param.step_height = 0.04f;
		gait_param.term = 0.5f;
		gait_param.step_height_down = 0;
		gait_param.std_step_length = 0.007f;
		gait_param.VMC_Euler_Walk.Kp_x = 0.015;
		gait_param.Yaw_max = 0.008;
		Change_Ctrl_State(Pos_Ctrl);
		Change_Dog_Pitch_State(Follow_Ground);
	}

	if ((g_sbus_channels[6] == SBUS_HIGH) && (GetNowDogState() != Walk))
	{
		Set_Walk_Dire(Back);
	}
	else if ((g_sbus_channels[6] == SBUS_LOW) && (GetNowDogState() != Walk))
	{
		Set_Walk_Dire(Front);
	}
	
	float CHx = g_sbus_channels[0] - SBUS_MID;
	float CHy = g_sbus_channels[1] - SBUS_MID;

	if (sqrtf(CHx * CHx + CHy * CHy) < SBUS_STICK_THRESHOLD)
	{
		Euler_Angle.Gamepad_Last_Yaw = 0;
		Euler_Angle.Target_Yaw = Euler_Angle.Yaw;
		gait_param.std_step_length = 0;
	}
	else
	{
		if (g_sbus_channels[4] == SBUS_LOW)
		{
			gait_param.std_step_length = std_step_length[0];
		}
		else if (g_sbus_channels[4] == SBUS_MID)
		{
			gait_param.std_step_length = std_step_length[1];
		}
		else if (g_sbus_channels[4] == SBUS_HIGH)
		{
			gait_param.std_step_length = std_step_length[2];
		}
		float Dleta_Angle1, Dleta_Angle2;
		float now_ctrl_yaw = atan2f(-CHx, CHy) * 57.296f;
		if (fabs(now_ctrl_yaw) <= 15)
			now_ctrl_yaw = 0.00000001;
		if (Euler_Angle.Gamepad_Last_Yaw == 0)
		{
			Euler_Angle.Target_Yaw += now_ctrl_yaw;
			Euler_Angle.Gamepad_Last_Yaw = now_ctrl_yaw;
		}

		if (now_ctrl_yaw > (Euler_Angle.Gamepad_Last_Yaw))
		{
			Dleta_Angle1 = now_ctrl_yaw - Euler_Angle.Gamepad_Last_Yaw;
			Dleta_Angle2 = -360.0f + now_ctrl_yaw - Euler_Angle.Gamepad_Last_Yaw;
		}
		else
		{
			Dleta_Angle1 = now_ctrl_yaw - Euler_Angle.Gamepad_Last_Yaw;
			Dleta_Angle2 = 360.0f + now_ctrl_yaw - Euler_Angle.Gamepad_Last_Yaw;
		}

		if ((fabs(Dleta_Angle1)) > (fabs(Dleta_Angle2)))
		{
			Euler_Angle.Target_Yaw += Dleta_Angle2;
		}
		else
		{
			Euler_Angle.Target_Yaw += Dleta_Angle1;
		}
		Euler_Angle.Gamepad_Last_Yaw = now_ctrl_yaw;
	}
}

