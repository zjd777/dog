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
#include "obstacle_course.h"
/**
 * @brief 1ms的回调函数
 * @return void
 */
 
bool control_system_init_bl;
static bool imu_enabled;

void Task1ms_Callback(){
	
	if(control_system_init_bl)motor_task();
    //测试函数
	// if(control_system_init_bl)motor_control_text();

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

    remote_control_init();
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
    if (imu_enabled)
        IMU_Update();

    SBUS_Handle();
    single_leg_remote_test();
    // GamePad_Control_Obs();
}


/**
 * @brief 定时器的中断回调函数
 * @param htim   定时器TIM_HandleTypeDef的指针
 * @return void
 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)     //有关状态机的切换tim3
    {
        Euler_Update(&Euler_Angle);
        //状态的执行和切换函数，切换请求再遥控那一部分
        DogFSM();
    /* 每 3 ms 进入一次，预留状态机调度入口。 */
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


