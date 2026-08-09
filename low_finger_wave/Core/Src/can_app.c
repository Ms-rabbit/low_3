#include "can_app.h"
#include "motor.h"
#include "hall.h"
#include <string.h>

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

    // 1. 反馈角度 SPI 值 (2 字节)
    uint16_t current_angle = hall_angle;
    TxData[0] = (current_angle >> 8) & 0xFF;
    TxData[1] = current_angle & 0xFF;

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
                    // 解析控制指令 RxData
                    uint8_t ctrl_flags = RxData[0];
                    uint8_t enable = (ctrl_flags & 0x01) ? 1 : 0;      // Bit 0: 使能位
                    uint8_t direction = (ctrl_flags & 0x02) ? 1 : 0;   // Bit 1: 方向位
                    
                    // Byte 1: PWM 值 (0~100)
                    uint8_t pwm_val = RxData[1];

                    // 执行控制指令
                    if (enable)
                    {
                        motor_set_dir(direction);
                        motor_set_pwm(pwm_val);
                        motor_enable();
                    }
                    else
                    {
                        motor_disable();
                    }
                    
                    // 收到控制指令后，马上反馈所有状态
                    //CAN_Send_Feedback();
                }
                // ========== 2. 处理独立置零指令 ==========
                else if (RxHeader.Identifier == CAN_ID_RX_ZEROING)
                {
                    // 收到置零报文，执行置零逻辑
                    //hall_offset = hall_read_angle();
                    //Write_Flash_Raw(hall_offset);
                }
            }
        }
    }
}
