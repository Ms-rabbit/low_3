#include "can_app.h"
#include "motor.h"
#include "hall.h"
#include <string.h>

volatile float can_motor_target_angle = 0.0f;

// CAN 滤波器配置和启动
void CAN_App_Init(void)
{
    FDCAN_FilterTypeDef sFilterConfig;

    // 配置标准 ID 过滤器 (接收所有主控发给本机的报文)
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    
    // 只匹配方向位(Bit 10 必须为 1) 和 设备ID位 (Bit 0~4 必须匹配本机ID)
    sFilterConfig.FilterID1 = CAN_DIR_HOST_TO_BOARD | CAN_DEVICE_ID;
    sFilterConfig.FilterID2 = (1 << 10) | 0x1F; 

    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();
    }
    
    // 拒绝其他不匹配的报文
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

    // =======================================================
    // 非常关键：因为你用了 5Mbps 的超高数据波特率，必须开启 TDC (发送延迟补偿)
    // 否则发出去的包因为物理层回环延迟，单片机会误判为“位错误”导致发不出！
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

// (发送代码保持不变)
extern uint16_t temperature; // 从 main.c 获取的 ADC 变量

// 发送合并后的状态反馈报文
void CAN_Send_Feedback(void)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = CAN_ID_TX_FEEDBACK;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8; // 数据长度 (即使是 8 字节，用 CAN-FD 也能提速)
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;   // 开启 CAN-FD 数据段波特率加速 (BRS)
    TxHeader.FDFormat = FDCAN_FD_CAN;        // 声明为 CAN-FD 格式
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    // 1. 反馈处理后的相对角度，单位为 0.01 度 (2 字节)
    float m_angle = (float)hall_angle / 65536.0f * 360.0f;
    float o_angle = (float)hall_offset / 65536.0f * 360.0f;
    float rel_angle = m_angle - o_angle;
    
    // 跨越处理：保证显示在 -180 ~ 180 度之间
    if (rel_angle > 180.0f) rel_angle -= 360.0f;
    else if (rel_angle < -180.0f) rel_angle += 360.0f;

    int16_t current_angle_0_01 = (int16_t)(rel_angle * 100.0f);
    TxData[0] = (current_angle_0_01 >> 8) & 0xFF;
    TxData[1] = current_angle_0_01 & 0xFF;

    // 2. 反馈温敏电阻 ADC 值 (2 字节)
    TxData[2] = (temperature >> 8) & 0xFF;
    TxData[3] = temperature & 0xFF;

    // 3. 反馈转速大小 (float, 4 字节)
    float current_rpm = motor_real_rpm;
    memcpy(&TxData[4], &current_rpm, sizeof(float));

    // 发送报文
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

// FDCAN 接收中断回调函数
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
                // ========== 1. 处理电机控制指令 ==========
                if (RxHeader.Identifier == CAN_ID_RX_MOTOR_CTRL)
                {
                    // 若当前处于板载单项测试模式，忽略外部CAN控制指令，防止测试被覆盖
                    if (wave_test_mode != 0)
                    {
                        return;
                    }

                    // 解析控制指令 RxData 直接存入全局 volatile 变量，供 main 循环调用
                    can_motor_enable = (RxData[0] & 0x01) ? 1 : 0;      // Bit 0: 使能位
                    if (can_motor_enable) {
                        // 提取主控发来的浮点数目标角度
                        float rx_target_angle = 0.0f;
                        memcpy((void*)&rx_target_angle, &RxData[1], sizeof(float));
                        // 固件内置侧摆关节软件限位 [-40.0°, 90.0°]，超限拒绝执行运动指令
                        if (rx_target_angle >= -40.0f && rx_target_angle <= 90.0f) {
                            can_motor_target_angle = rx_target_angle;
                        }
                    }
                }
                // ========== 2. 处理独立置零指令 ==========
                else if (RxHeader.Identifier == CAN_ID_RX_ZEROING)
                {
                    // 收到置零报文，执行置零逻辑并校验清除霍尔故障 (BR-GL-063 / BR-GL-064)
                    hall_clear_fault();
                    hall_offset = hall_read_angle();
                    Write_Flash_Raw(hall_offset);
                    g_hall_zero_offset_fault = 0U;
                    if (g_hall_fault_status == HALL_FAULT_NONE) {
                        CAN_Send_Fault_Code(0x0000U, 0U, 0U);
                        CAN_Send_Error_Code(0x0000U, 0U, 0U);
                    }
                }
                // ========== 3. 处理主控下发的故障码/错误码查询请求 ==========
                else if (((RxHeader.Identifier >> 7) & 0x07U) == 4U)
                {
                    if (g_hall_fault_status != HALL_FAULT_NONE) {
                        CAN_Send_Fault_Code(0x0101U, 3U, g_hall_fault_status);
                    } else if (g_hall_zero_offset_fault != 0U) {
                        CAN_Send_Fault_Code(0x0102U, 2U, HALL_FAULT_ZERO_OFFSET);
                    } else {
                        CAN_Send_Fault_Code(0x0000U, 0U, 0U);
                    }
                }
                else if (((RxHeader.Identifier >> 7) & 0x07U) == 5U)
                {
                    if (g_hall_fault_status != HALL_FAULT_NONE) {
                        CAN_Send_Error_Code(0x0401U, 2U, g_hall_fault_status);
                    } else if (g_hall_zero_offset_fault != 0U) {
                        CAN_Send_Error_Code(0x0105U, 1U, HALL_FAULT_ZERO_OFFSET);
                    } else {
                        CAN_Send_Error_Code(0x0000U, 0U, 0U);
                    }
                }
            }
        }
    }
}

// ============================================================================
// 发送 8 字节故障码报文 (MSG_TYPE_FAULT_CODE = 4, 严格遵循 IR-12-002 / 3.14.4)
// ============================================================================
void CAN_Send_Fault_Code(uint16_t fault_code, uint8_t fault_level, uint8_t sub_reason)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = CAN_ID_TX_FAULT_CODE;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = (uint8_t)(fault_code & 0xFFU);
    TxData[1] = (uint8_t)((fault_code >> 8) & 0xFFU);
    TxData[2] = fault_level;
    TxData[3] = CAN_DEVICE_ID;
    TxData[4] = (uint8_t)(hall_angle & 0xFFU);
    TxData[5] = (uint8_t)((hall_angle >> 8) & 0xFFU);
    TxData[6] = sub_reason;
    TxData[7] = (uint8_t)(temperature & 0xFFU);

    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

// ============================================================================
// 发送 8 字节全局错误码报文 (MSG_TYPE_ERROR_CODE = 5, 严格遵循 IR-12-002)
// ============================================================================
void CAN_Send_Error_Code(uint16_t error_code, uint8_t fault_level, uint8_t sub_reason)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = CAN_ID_TX_ERROR_CODE;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = (uint8_t)(error_code & 0xFFU);
    TxData[1] = (uint8_t)((error_code >> 8) & 0xFFU);
    TxData[2] = fault_level;
    TxData[3] = CAN_DEVICE_ID;
    TxData[4] = (uint8_t)(hall_angle & 0xFFU);
    TxData[5] = (uint8_t)((hall_angle >> 8) & 0xFFU);
    TxData[6] = sub_reason;
    TxData[7] = (uint8_t)(temperature & 0xFFU);

    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}
