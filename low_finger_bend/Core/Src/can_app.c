#include "can_app.h"
#include <string.h>
#include "strains.h"
#include "kth7823.h"
#include "temperature.h"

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

// 发送合并后的状态反馈报文
// 负载长度：2个 uint16 (应变片, 各2字节) + 1个 uint16 (角度, 2字节) + 1个 uint16 (温度, 2字节) = 8字节。
extern volatile uint16_t adc2_buf[1];

void CAN_Send_Sensor_Feedback(void)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0};

    // 拼装 11 位标准 ID
    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_BOARD_TO_HOST, MSG_TYPE_SENSOR_FB, 0, 0, CAN_DEVICE_ID);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8; 
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;   // 开启 CAN-FD 数据段波特率加速 (BRS)
    TxHeader.FDFormat = FDCAN_FD_CAN;        // 声明为 CAN-FD 格式
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    // 1. 获取应变片原始 ADC 值
    uint16_t s1 = hstrains1.raw_adc_value;
    uint16_t s2 = hstrains2.raw_adc_value;
    // 2. 获取角度
    uint16_t angle = g_hall_angle;
    // 3. 获取温度原始 ADC 值
    uint16_t temp = adc2_buf[0];

    // 内存拷贝打包，占用 8 字节
    uint8_t offset = 0;
    memcpy(&TxData[offset], &s1, 2);    offset += 2;
    memcpy(&TxData[offset], &s2, 2);    offset += 2;
    memcpy(&TxData[offset], &angle, 2); offset += 2;
    memcpy(&TxData[offset], &temp, 2);  offset += 2;

    // 发送报文
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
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
                
                // 解析各字段
                // uint8_t dev_id   = (id >> CAN_ID_DEV_ID_SHIFT)   & 0x1F;
                uint8_t query    = (id >> CAN_ID_QUERY_SHIFT)    & 0x01;
                // uint8_t upgrade  = (id >> CAN_ID_UPGRADE_SHIFT)  & 0x01;
                uint8_t msg_type = (id >> CAN_ID_MSG_TYPE_SHIFT) & 0x07;
                // uint8_t dir      = (id >> CAN_ID_DIR_SHIFT)      & 0x01;

                // 硬件掩码已保证收到的是 主机->设备 且 Device ID 匹配

                // ========== 1. 处理电机控制指令 ==========
                if (msg_type == MSG_TYPE_MOTOR_CTRL)
                {
                    // 解析控制指令 RxData 并控制电机
                    // float target_speed = 0.0f;
                    // memcpy(&target_speed, RxData, 4);
                    // motor_set_speed(target_speed);
                    
                    // 收到控制指令后，马上反馈所有状态
                    CAN_Send_Sensor_Feedback();
                }
                // ========== 2. 其他情况：比如查询指令 ==========
                else if (query == 1)
                {
                    CAN_Send_Sensor_Feedback();
                }
            }
        }
    }
}
