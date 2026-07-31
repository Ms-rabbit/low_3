#include "can_app.h"
#include "string.h"
#include "main.h"

// 存储节点的全局数组
WaveNode_t g_WaveNodes[MAX_WAVE_NODES];
BendNode_t g_BendNodes[MAX_BEND_NODES];

// 主机端 CAN 滤波器配置和启动
void CAN_App_Host_Init(void)
{
    FDCAN_FilterTypeDef sFilterConfig;

    // 配置标准 ID 过滤器 (接收所有下位机发给主机的反馈报文)
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    
    // 假设接收所有的标准帧，你可以根据 CAN_ID_TX_FEEDBACK 规则在此处缩小掩码范围
    sFilterConfig.FilterID1 = 0x000;
    sFilterConfig.FilterID2 = 0x000; 

    if (HAL_FDCAN_ConfigFilter(&hfdcan2, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();
    }
    
    // 对于不在过滤器中的报文，一律接收并放到 RX FIFO0（或者根据需要拒绝）
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

    // =======================================================
    // 开启 TDC (发送延迟补偿)，与下位机保持一致
    // =======================================================
    HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan2, hfdcan2.Init.DataTimeSeg1 * hfdcan2.Init.DataPrescaler, 0);
    HAL_FDCAN_EnableTxDelayCompensation(&hfdcan2);

    // 启动 FDCAN
    if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
    {
        Error_Handler();
    }

    // 激活 RX FIFO0 收到新数据时的中断
    if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
    {
        Error_Handler();
    }
}

// FDCAN 接收中断回调函数 (主控端)
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
    {
        FDCAN_RxHeaderTypeDef RxHeader;
        uint8_t RxData[8];

        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
        {
            if (RxHeader.IdType == FDCAN_STANDARD_ID)
            {
                uint32_t id = RxHeader.Identifier;
                
                // 提取报文的各个位域
                uint8_t dir = GET_DIR(id);
                uint8_t msg_type = GET_MSG_TYPE(id);
                uint8_t node_id = GET_DEV_ID(id);
                
                // 我们只处理来自下位机的传感器反馈报文
                if (dir == CAN_DIR_BOARD_TO_HOST && msg_type == MSG_TYPE_SENSOR_FB)
                {
                    // ==========================================
                    // 1. 判断是否为 Wave 节点 (大端模式, 有 RPM)
                    // ==========================================
                    if (IS_WAVE_NODE(node_id) && node_id < MAX_WAVE_NODES)
                    {
                        // 解析角度 (2 字节, 大端)
                        g_WaveNodes[node_id].Angle = (RxData[0] << 8) | RxData[1];
                        
                        // 解析温度 (2 字节, 大端)
                        g_WaveNodes[node_id].Temperature = (RxData[2] << 8) | RxData[3];
                        
                        // 解析转速 (4 字节 float)
                        float current_rpm = 0.0f;
                        memcpy(&current_rpm, &RxData[4], sizeof(float));
                        g_WaveNodes[node_id].RPM = current_rpm;
                        
                        g_WaveNodes[node_id].LastUpdateTick = HAL_GetTick();
                    }
                    // ==========================================
                    // 2. 判断是否为 Bend 节点 (小端模式, 有应变片)
                    // ==========================================
                    else if (IS_BEND_NODE(node_id))
                    {
                        uint8_t idx = node_id - 5; // 根据你分配的 ID 段计算数组索引，这里假设 5~9 为 Bend
                        if (idx < MAX_BEND_NODES)
                        {
                            uint8_t offset = 0;
                            // 应变片 1 (2字节, 内存拷贝小端)
                            memcpy(&g_BendNodes[idx].Strain1, &RxData[offset], 2); offset += 2;
                            // 应变片 2
                            memcpy(&g_BendNodes[idx].Strain2, &RxData[offset], 2); offset += 2;
                            // 角度
                            memcpy(&g_BendNodes[idx].Angle, &RxData[offset], 2); offset += 2;
                            // 温度
                            memcpy(&g_BendNodes[idx].Temperature, &RxData[offset], 2);
                            
                            g_BendNodes[idx].LastUpdateTick = HAL_GetTick();
                        }
                    }
                }
            }
        }
    }
}

// 主机下发电机控制指令
void CAN_Send_Motor_Ctrl(uint8_t node_id, uint8_t enable, uint8_t direction, uint8_t pwm_val)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0}; // FDCAN即便只发2字节，也可以填充0对齐，但DLC按需设置

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_MOTOR_CTRL, 0, 0, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_2; // 下位机主要解析前2个字节
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;   // 开启 CAN-FD 数据段加速
    TxHeader.FDFormat = FDCAN_FD_CAN;        // CAN-FD 格式
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    // 拼装 Byte 0 (ctrl_flags)
    uint8_t ctrl_flags = 0;
    if (enable)    ctrl_flags |= 0x01;  // Bit 0: 使能位
    if (direction) ctrl_flags |= 0x02;  // Bit 1: 方向位
    TxData[0] = ctrl_flags;

    // 拼装 Byte 1 (pwm_val)
    TxData[1] = pwm_val;

    // 发送报文
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}

// 主机下发独立置零指令
void CAN_Send_Zeroing(uint8_t node_id)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0}; 

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_ZEROING, 0, 0, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_0; // 置零指令不需要数据段，凭 ID 即可
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}
