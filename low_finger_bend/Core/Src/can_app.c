#include "can_app.h"
#include <string.h>
#include "strains.h"
#include "kth7823.h"
#include "temperature.h"
#include "tmc_contrl.h"
// 如果这里需要包含电机的头文件，可以自行添加，比如 #include "motor.h"
uint16_t flags=0;// CAN 滤波器配置和启动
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

//// FDCAN 接收中断回调函数
//void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
//{
//    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
//    {
//        FDCAN_RxHeaderTypeDef RxHeader;
//        uint8_t RxData[64];

//        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
//        {
//            if (RxHeader.IdType == FDCAN_STANDARD_ID)
//            {
//                uint32_t id = RxHeader.Identifier;
//                
//                // 解析各字段
//                // uint8_t dev_id   = (id >> CAN_ID_DEV_ID_SHIFT)   & 0x1F;
//                uint8_t query    = (id >> CAN_ID_QUERY_SHIFT)    & 0x01;
//                // uint8_t upgrade  = (id >> CAN_ID_UPGRADE_SHIFT)  & 0x01;
//                uint8_t msg_type = (id >> CAN_ID_MSG_TYPE_SHIFT) & 0x07;
//                // uint8_t dir      = (id >> CAN_ID_DIR_SHIFT)      & 0x01;

//                // 硬件掩码已保证收到的是 主机->设备 且 Device ID 匹配

//                // ========== 1. 处理电机控制指令 ==========
//                if (msg_type == MSG_TYPE_MOTOR_CTRL)
//                {
//                    // 解析控制指令 RxData 并控制电机
//                    // float target_speed = 0.0f;
//                    // memcpy(&target_speed, RxData, 4);
//                    // motor_set_speed(target_speed);
//                    
//                    // 收到控制指令后，马上反馈所有状态
//                    CAN_Send_Sensor_Feedback();
//                }
//                // ========== 2. 其他情况：比如查询指令 ==========
//                else if (query == 1)
//                {
//                    CAN_Send_Sensor_Feedback();
//                }
//            }
//        }
//    }
//}
// ============================================================================
// 3. CAN Tx：电机状态汇报器 (只搬运 32位 原始数据)
// ============================================================================
void CAN_Send_Motor_State(void)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[24] = {0}; 

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_BOARD_TO_HOST, MSG_TYPE_MOTOR_CTRL, 0, 0, CAN_DEVICE_ID); 
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_24; 
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    // --- 1. 读取 TMC6460 原始寄存器数据 ---
    uint32_t pos_raw = 0, vel_raw = 0, tqe_raw = 0, fault_raw = 0;
    tmc6460_readField(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_ACTUAL_FIELD, &pos_raw);
    tmc6460_readField(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_ACTUAL_FIELD, &vel_raw);
    tmc6460_readField(MOTOR_IC_ID, TMC6460_FOC_PID_TORQUE_FLUX_ACTUAL_TORQUE_FIELD, &tqe_raw);
    tmc6460_readRegister(MOTOR_IC_ID, TMC6460_CHIP_STATUS_FLAGS, &fault_raw);

    // --- 2. 直接强制转换为有符号的 32 位整型 (不做任何除法缩放) ---
    int32_t real_pos = (int32_t)pos_raw;
    int32_t real_vel = (int32_t)vel_raw;
    int32_t real_tqe = (int32_t)tqe_raw;

    uint8_t current_mode = 2; // Torque
    uint8_t fault_code = (fault_raw == 0) ? 0 : 1; 

    // --- 3. 按照大 MCU 的 TINT32 (0x28) 格式打包 ---
    TxData[0] = 0x28;   // 注意：特征头改为 0x28，告诉大MCU这是 INT32 原始数据！
    TxData[1] = 0x04;   
    TxData[2] = 0x00;   
    TxData[3] = current_mode;
    
    // 直接拷贝 32 位原始整型进内存
    memcpy(&TxData[7],  &real_pos, sizeof(int32_t)); 
    memcpy(&TxData[11], &real_vel, sizeof(int32_t)); 
    memcpy(&TxData[15], &real_tqe, sizeof(int32_t)); 
    
    TxData[19] = 0x21; 
    TxData[20] = 0x0F;
    TxData[21] = fault_code; 

    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}
// ============================================================================
// 4. CAN Rx：接收解析器与 TMC6460 SPI 下发
// ============================================================================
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
                
                uint8_t query    = (id >> CAN_ID_QUERY_SHIFT)    & 0x01;
                uint8_t msg_type = (id >> CAN_ID_MSG_TYPE_SHIFT) & 0x07;

                // ========== 1. 处理电机控制指令 ==========
                if (msg_type == MSG_TYPE_MOTOR_CTRL)
                {
                    // 判断是否为 livelybot 协议的控制包头 0x01
                    if (RxData[0] == 0x01) 
                    {
                        float target_value = 0.0f;

                        // 1. 【停止指令】
                        if (RxData[2] == 0x00) 
                        {
                            // 目标力矩直接清零
                            tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_TORQUE_FLUX_TARGET, 0);
                            // 切回 PWM_ON (1) 待机状态，挂起 FOC 控制
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 1);
							flags=1;
							
                        }
                        // 2. 【电流指令】
                        else if (RxData[2] == 0x09 && RxData[3] == 0x0E) 
                        {
                            memcpy(&target_value, &RxData[5], sizeof(float)); // 电流数据在偏移 5
                            
                            // 安培(A) 转换为内部 mA 计量值
                            int32_t current_internal = (int32_t)(target_value * 1000.0f * 27.5944109731f);
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_FIELD, 1);
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_PWM_CHOP_FIELD, 7); 
                            
                            // 【关键修复】：切入 Torque 模式前，必须先将目标力矩/磁通清零，重置 FOC 状态机
                            tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_TORQUE_FLUX_TARGET, 0);
                            
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 2); // Torque 模式
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_FOC_PID_TORQUE_FLUX_TARGET_TORQUE_FIELD, current_internal);
														flags=2;

                        }
                        // 3. 【力矩指令】
                        else if (RxData[2] == 0x0A && RxData[3] == 0x0C) 
                        {
                            memcpy(&target_value, &RxData[14], sizeof(float)); // 力矩数据在偏移 14
                            
                            // 牛米(Nm) 转为电流(A) -> 再转为内部计量值
                            float kt = 0.5256f; // 注意: 需要替换为你的电机力矩常数 (Nm/A)
                            float target_current_A = target_value / kt; 
                            int32_t torque_internal = (int32_t)(target_current_A * 1000.0f * 27.5944109731f);
                            
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_FIELD, 1);
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_PWM_CHOP_FIELD, 7); 
                            
                            // 【关键修复】：切入 Torque 模式前，必须先清零，防止历史磁通导致电机失控发烫
                            tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_TORQUE_FLUX_TARGET, 0);
                            
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 2); // Torque 模式
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_FOC_PID_TORQUE_FLUX_TARGET_TORQUE_FIELD, torque_internal);
                        }
                        // 4. 【速度指令】
                        else if (RxData[2] == 0x0A && RxData[3] == 0x0E) 
                        {
                            memcpy(&target_value, &RxData[9], sizeof(float)); // 速度数据在偏移 9
                            
                            // TODO: 根据你的编码器配置将速度单位换算为内部值
                            int32_t vel_internal = (int32_t)(target_value * 100.0f); // 缩放系数需微调
                            
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_FIELD, 1);
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_PWM_CHOP_FIELD, 7); 
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 3); // Velocity 模式
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET_FIELD, vel_internal);
                        }
                        // 5. 【位置指令】
                        else if (RxData[2] == 0x0A && RxData[3] == 0x0D) 
                        {
                            memcpy(&target_value, &RxData[5], sizeof(float)); // 位置数据在偏移 5
                            
                            // TODO: 根据你的编码器配置将位置单位(圈/度)换算为内部值
                            int32_t pos_internal = (int32_t)(target_value * 100.0f); // 缩放系数需微调
                            
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_FIELD, 1);
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_PWM_CHOP_FIELD, 7); 
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 4); // Position 模式
                            tmc6460_writeField(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_TARGET_FIELD, pos_internal);
                        }
                    }
                    
                    // 指令执行完，向大 MCU 反馈原始寄存器数据
                    CAN_Send_Motor_State();     
                    CAN_Send_Sensor_Feedback();
                }
                // ========== 2. 其他情况：纯查询指令 ==========
                else if (query == 1)
                {
                    CAN_Send_Motor_State();
                    CAN_Send_Sensor_Feedback();
							flags=3;

                }
            }
        }
    }
}