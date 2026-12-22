
#include "bsp_sbus.h"
#include "UART.h"
#include "control_task.h"
#include "bsp.h"
#include "string.h"


#define SBUS_RECV_MAX    25
#define SBUS_START       0x0F
#define SBUS_END         0x00

// Parameters related to receiving data  接收数据相关参数
uint8_t sbus_start = 0;
uint8_t sbus_buf_index = 0;
volatile uint8_t sbus_new_cmd = 0;

// data-caching mechanism  数据缓存
uint8_t inBuffer[SBUS_RECV_MAX] = {0};
volatile uint8_t failsafe_status = SBUS_SIGNAL_FAILSAFE;

uint8_t sbus_data[SBUS_RECV_MAX] = {0};
int16_t g_sbus_channels[18] = {0};
// 仅有效帧可以触发急停，后续帧和串口错误都不清除锁存。
volatile uint8_t emergency_stop_latched = 0U;
//最近完整帧的接收时间
static volatile uint32_t sbus_last_rx_tick = 0;
static volatile uint8_t sbus_frame_ok = 0;   //帧是否报告正常
volatile uint32_t sbus_uart_error_count = 0U;
volatile uint32_t sbus_uart_last_error = 0U;

// SWC 接 CH7，中断和主循环共用同一套原始位映射。
static uint16_t swc_raw(const uint8_t *frame)
{
    return ((frame[9] >> 2) | (frame[10] << 6)) & 0x07FFU;
}

// 主循环只解析已取出的完整帧，临时通道不会被 TIM3 读到。
static void SBUS_Parse_Data(const uint8_t *frame, int16_t *channels)
{
    channels[0]  = ((frame[1] | frame[2] << 8) & 0x07FF);
    channels[1]  = ((frame[2] >> 3 | frame[3] << 5) & 0x07FF);
    channels[2]  = ((frame[3] >> 6 | frame[4] << 2 | frame[5] << 10) & 0x07FF);
    channels[3]  = ((frame[5] >> 1 | frame[6] << 7) & 0x07FF);
    channels[4]  = ((frame[6] >> 4 | frame[7] << 4) & 0x07FF);
    channels[5]  = ((frame[7] >> 7 | frame[8] << 1 | frame[9] << 9) & 0x07FF);
    channels[6]  = swc_raw(frame);
    channels[7]  = ((frame[10] >> 5 | frame[11] << 3) & 0x07FF);
    channels[8]  = ((frame[12] | frame[13] << 8) & 0x07FF);
    channels[9]  = ((frame[13] >> 3 | frame[14] << 5) & 0x07FF);
    #if SBUS_ALL_CHANNELS || defined(ALL_CHANNELS)
    channels[10] = ((frame[14] >> 6 | frame[15] << 2 | frame[16] << 10) & 0x07FF);
    channels[11] = ((frame[16] >> 1 | frame[17] << 7) & 0x07FF);
    channels[12] = ((frame[17] >> 4 | frame[18] << 4) & 0x07FF);
    channels[13] = ((frame[18] >> 7 | frame[19] << 1 | frame[20] << 9) & 0x07FF);
    channels[14] = ((frame[20] >> 2 | frame[21] << 6) & 0x07FF);
    channels[15] = ((frame[21] >> 5 | frame[22] << 3) & 0x07FF);
    #endif
}

// UART5 逐字节接收，仅将完整有效帧交给主循环。
void SBUS_Reveive(uint8_t data)
{
    // If the protocol start flag is met, data is received  如果符合协议开始标志，则开始接收数据
    if (sbus_start == 0 && data == SBUS_START)
    {
        sbus_start = 1;
        // [Codex 修改] 新帧帧头保留上一完整帧的待处理标志。
        sbus_buf_index = 0;
        inBuffer[sbus_buf_index] = data;
        inBuffer[SBUS_RECV_MAX - 1] = 0xff;
    }
    else if (sbus_start)
    {
        sbus_buf_index++;
        inBuffer[sbus_buf_index] = data;
    }

    // Finish receiving a frame of data  完成接收一帧数据
    if (sbus_start & (sbus_buf_index >= (SBUS_RECV_MAX - 1)))
    {
        sbus_start = 0;
        if (inBuffer[SBUS_RECV_MAX - 1] == SBUS_END)
        {
            // 在接收入口判定丢帧和失控。异常帧立即离线，不发布其通道值。
            sbus_last_rx_tick = HAL_GetTick();
            const uint8_t flags = inBuffer[23];
            failsafe_status = (flags & (1U << 2)) ? SBUS_SIGNAL_LOST :
                              (flags & (1U << 3)) ? SBUS_SIGNAL_FAILSAFE : SBUS_SIGNAL_OK;
            sbus_frame_ok = (failsafe_status == SBUS_SIGNAL_OK);
            if (!sbus_frame_ok)
            {
                sbus_new_cmd = 0U;
                return;
            }

            memcpy(sbus_data, inBuffer, SBUS_RECV_MAX);
            sbus_new_cmd = 1U;
            // CH7 高于原始中点立即锁存急停，不等待主循环。
            if (swc_raw(inBuffer) > SBUS_MID && !emergency_stop_latched)
            {
                emergency_stop_latched = 1U;
                // 此时主循环还未解析触发急停的这一帧。
                capture_fault(Fault_EmergencyStop, UINT8_MAX, swc_raw(inBuffer));
            }
        }
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart2 || huart == &huart3)
    {
        motor_uart_error(huart);
        return;
    }
    if (huart != &huart5)
        return;

    sbus_uart_error_count++;
    sbus_uart_last_error = huart->ErrorCode;

    sbus_start = 0U;
    sbus_buf_index = 0U;
    sbus_new_cmd = 0U;
    sbus_frame_ok = 0U;
    failsafe_status = SBUS_SIGNAL_LOST;

    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_PEF | UART_CLEAR_FEF |
                               UART_CLEAR_NEF | UART_CLEAR_OREF);
    __HAL_UART_SEND_REQ(huart, UART_RXDATA_FLUSH_REQUEST);

    // ORE时HAL已结束接收；非阻塞错误仍在接收时沿用原接收任务。
    if (huart->RxState == HAL_UART_STATE_READY)
        (void)HAL_UART_Receive_IT(huart, &RxTemp_2, 1U);
}

uint8_t SBUS_Handle(void)
{
    if (!sbus_new_cmd)
        return 0U;

    uint8_t frame[SBUS_RECV_MAX];
    int16_t channels[18] = {0};
    // 取帧与清标志同时完成，避免 UART5 在复制中途覆盖帧或丢掉下一帧通知。
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!sbus_new_cmd)
    {
        __set_PRIMASK(mask);
        return 0U;
    }
    memcpy(frame, sbus_data, sizeof(frame));
    sbus_new_cmd = 0U;
    __set_PRIMASK(mask);

    SBUS_Parse_Data(frame, channels);

    // 只在整组提交时短暂屏蔽中断，TIM3 和故障快照均读取同一帧的原始值。
    __disable_irq();
    memcpy(g_sbus_channels, channels, sizeof(channels));
    __set_PRIMASK(mask);

#if SBUS_ALL_CHANNELS
    for (uint8_t i = 0; i < 16; ++i)
        printf("%d%c", channels[i], i == 15 ? '\n' : ',');
#endif
    return 1U;
}

uint8_t SBUS_IsOnline(void)
{
    if (!sbus_frame_ok)
        return 0U;

    // 100ms 为示例超时，后续根据接收周期确定。
    if ((uint32_t)(HAL_GetTick() - sbus_last_rx_tick) >= 100U)
        return 0U;

    return 1U;
}
