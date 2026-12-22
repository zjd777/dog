/*
 * 工程文件说明（注释整理，不修改程序逻辑）
 * 文件：DM02_control-main/dm02_motor/User_File/Driver/remote_control/remote_control.cpp
 * 作用：大疆 DBUS 遥控解码。
 * 用途：接收并解码 18 字节通道/开关/鼠标/键盘数据；原函数名带 SBUS，但协议不是标准 25 字节 SBUS。
 * 主要符号（节选）：Remote_Message_Moniter、SBUS_TO_RC、SBUS_TO_RC_Handle、remote_control_init。
 * 依赖：remote_control.h、string.h。
 * 注意：仅统一编码并补注释，不修复原算法、通信、超时或安全联锁问题；移植前按当前硬件检查依赖。
 * 编码：UTF-8；原作者、版权声明和自动生成标记保留。
 */
#include "remote_control.h"
#include "bsp_sbus.h"
#include "bsp_uart.h"
#include "string.h"

extern UART_HandleTypeDef huart5;

Remote_Info_Typedef remote_ctrl={
	
    .rc_lost = true,
    .online_cnt = 0xFAU,
};

void Remote_Message_Moniter(Remote_Info_Typedef  *__remote_ctrl);
void SBUS_TO_RC(volatile const uint8_t *sbus_buf, Remote_Info_Typedef  *__remote_ctrl);
/**
 * @brief 遥控器接收回调函数
 * @param huart  串口编号
 * @param Buffer  接收数据
 * @return void
 */
void SBUS_TO_RC_Handle(UART_HandleTypeDef *Header, uint8_t *Buffer){
    SBUS_TO_RC(Buffer,&remote_ctrl );

}

/**
 * @brief 启动遥控接收，等待 SWA 处于中挡（992），SWB、SWC 均为低挡（192）。
 * @return 串口接收启动失败时返回 false，档位就绪后返回 true。
 */
// void remote_control_init(){
//     USART_init(&huart5,SBUS_TO_RC_Handle);
// }
bool remote_control_init()
{
    if (HAL_UART_Receive_IT(&huart5, &RxTemp_2, 1U) != HAL_OK)
        return false;

    // 主控制循环尚未运行，等待期间在这里解码 SBUS 帧。遥控在控制前必须拨到对应的挡位
    while (!SBUS_Handle() || !SBUS_IsOnline() ||
           emergency_stop_latched || g_sbus_channels[4] != SBUS_MID ||
           g_sbus_channels[5] != SBUS_LOW || g_sbus_channels[6] != SBUS_LOW)
    {
    }

    return true;
}

void SBUS_TO_RC(volatile const uint8_t *sbus_buf, Remote_Info_Typedef  *__remote_ctrl)
{
    if (sbus_buf == NULL || __remote_ctrl == NULL) return;

    __remote_ctrl->rc.ch[0] = (  sbus_buf[0]       | (sbus_buf[1] << 8 ) ) & 0x07ff;                            //!< Channel 0
    __remote_ctrl->rc.ch[1] = ( (sbus_buf[1] >> 3) | (sbus_buf[2] << 5 ) ) & 0x07ff;                            //!< Channel 1
    __remote_ctrl->rc.ch[2] = ( (sbus_buf[2] >> 6) | (sbus_buf[3] << 2 ) | (sbus_buf[4] << 10) ) & 0x07ff;      //!< Channel 2
    __remote_ctrl->rc.ch[3] = ( (sbus_buf[4] >> 1) | (sbus_buf[5] << 7 ) ) & 0x07ff;                            //!< Channel 3
    __remote_ctrl->rc.ch[4] = (  sbus_buf[16] 	   | (sbus_buf[17] << 8) ) & 0x07ff;                 			      //!< Channel 4

    __remote_ctrl->rc.s[0] = ((sbus_buf[5] >> 4) & 0x0003);                  //!< Switch left
    __remote_ctrl->rc.s[1] = ((sbus_buf[5] >> 4) & 0x000C) >> 2;             //!< Switch right

    __remote_ctrl->mouse.x = sbus_buf[6] | (sbus_buf[7] << 8);                    //!< Mouse X axis
    __remote_ctrl->mouse.y = sbus_buf[8] | (sbus_buf[9] << 8);                    //!< Mouse Y axis
    __remote_ctrl->mouse.z = sbus_buf[10] | (sbus_buf[11] << 8);                  //!< Mouse Z axis
    __remote_ctrl->mouse.press_l = sbus_buf[12];                                  //!< Mouse Left Is Press ?
    __remote_ctrl->mouse.press_r = sbus_buf[13];                                  //!< Mouse Right Is Press ?
    __remote_ctrl->key.v = sbus_buf[14] | (sbus_buf[15] << 8);                    //!< KeyBoard value             //NULL

    __remote_ctrl->rc.ch[0] -= RC_CH_VALUE_OFFSET;
    __remote_ctrl->rc.ch[1] -= RC_CH_VALUE_OFFSET;
    __remote_ctrl->rc.ch[2] -= RC_CH_VALUE_OFFSET;  
    __remote_ctrl->rc.ch[3] -= RC_CH_VALUE_OFFSET;
    __remote_ctrl->rc.ch[4] -= RC_CH_VALUE_OFFSET;

	__remote_ctrl->online_cnt = 0xFAU;
		
	__remote_ctrl->rc_lost = false;
}

void Remote_Message_Moniter(Remote_Info_Typedef  *__remote_ctrl)
{
 
  if(__remote_ctrl->online_cnt <= 0x32U)
  {
    memset(__remote_ctrl,0,sizeof(Remote_Info_Typedef));

		__remote_ctrl->rc_lost = true;
		
  }
  else if(__remote_ctrl->online_cnt > 0)
  {
    __remote_ctrl->online_cnt--;
  }
}
