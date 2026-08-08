#include "can_app.h"
#include <string.h>
#include "strains.h"
#include "kth7823.h"
#include "temperature.h"
#include "tmc_contrl.h"
// 如果这里需要包含电机的头文件，可以自行添加，比如 #include "motor.h"

// CAN 滤波器配置和启动
void CAN_App_Init(void)
{
    FDCAN_FilterTypeDef sFilterConfig;

    // 配置标准 ID 过滤器 (接收所有主控发给本机的报文)
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    
    // 只匹配方向位(Bit 10 必须为 0, 即 Host to Board) 和 设备ID位 (Bit 0~4 必须匹配本机ID)
    sFilterConfig.FilterID1 = (CAN_DIR_HOST_TO_BOARD << CAN_ID_DIR_SHIFT) | CAN_DEVICE_ID;
    sFilterConfig.FilterID2 = (1 << CAN_ID_DIR_SHIFT) | 0x1F; 

    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();
    }
    
    // 拒绝其他不匹配的报文
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
//HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
    // =======================================================
    // 非常关键：开启 TDC (发送延迟补偿)，应对高波特率下的 CAN-FD
    // =======================================================
    HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan1, hfdcan1.Init.DataTimeSeg1 * hfdcan1.Init.DataPrescaler, 0);
    HAL_FDCAN_EnableTxDelayCompensation(&hfdcan1);

    // 启动 FDCAN
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
        Error_Handler();
    }

    // 激活 RX FIFO0 收到新数据时的中断
    if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
    {
        Error_Handler();
    }
}
// FDCAN 接收中断回调函数
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
    {
        FDCAN_RxHeaderTypeDef RxHeader;
        uint8_t RxData[64];

        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
        {
            if (RxHeader.IdType == FDCAN_STANDARD_ID)
            {
                uint32_t id = RxHeader.Identifier;
                uint8_t msg_type = (id >> CAN_ID_MSG_TYPE_SHIFT) & 0x07;

                // ========== 处理电机控制指令 ==========
                if (msg_type == MSG_TYPE_MOTOR_CTRL)
                {
                    // 判断是否为 livelybot 协议的控制包头 0x01
                    if (RxData[0] == 0x01) 
                    {
                        float target_value = 0.0f;

                        // 1. 【停止指令】 (按键松开时下发)
                        if (RxData[2] == 0x00) 
                        {
                            TMC_Set_Motor_Cmd(MOTOR_MODE_STOP, 0.0f);
                        }
                        // 2. 【力矩指令】 (按键按下时下发)
                        else if (RxData[2] == 0x0A && RxData[3] == 0x0C) 
                        {
                            memcpy(&target_value, &RxData[14], sizeof(float)); // 力矩数据在偏移 14
                            TMC_Set_Motor_Cmd(MOTOR_MODE_TORQUE, target_value);
                        }
                    }
                }
            }
        }
    }
}