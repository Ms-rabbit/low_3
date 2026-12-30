#include "can_app.h"

volatile uint8_t g_fault_override_active = 0; /* 故障屏蔽单指调试标志 */
volatile uint8_t g_zero_calib_pending    = 0; /* 标零延迟到主循环执行标志，严禁在 Priority 0 中断内擦写 Flash */
volatile uint8_t g_flash_save_pending    = 0; /* Flash 固化延迟到主循环执行标志 */
volatile uint8_t g_offset_sync_pending   = 0; /* 参数同步更新零偏后的外环复位标志 */
volatile uint8_t g_phi_e_calib_pending   = 0; /* 自动电角度偏置标定+写Flash延迟标志 */
volatile uint8_t g_phi_e_manual_pending  = 0; /* 手动下发电角度偏置+写Flash延迟标志 */
volatile uint16_t g_phi_e_manual_val     = 0;
#include <string.h>
#include "strains.h"
#include "kth7823.h"
#include "temperature.h"
#include "tmc_contrl.h"
#include "ota_shared.h"
#include "ota_flash.h"
volatile uint8_t g_ota_enter_boot_pending = 0;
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

    /* 添加广播 ID 过滤 (FilterIndex = 1, 匹配 DevID = 0) */
    sFilterConfig.FilterIndex = 1;
    sFilterConfig.FilterID1 = (CAN_DIR_HOST_TO_BOARD << CAN_ID_DIR_SHIFT) | 0x00;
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

    // 上电初始化完成后主动向主控推送一次本节点的硬件 UID、固件版本与真实零偏
}
// FDCAN 接收中断回调函数
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
    {
        FDCAN_RxHeaderTypeDef RxHeader;
        static uint8_t RxData[64];

        /* 关键修复：循环排空 3 级深度 RX FIFO0，防止突发广播/控制帧积压导致后续位置指令全部被丢弃 */
        while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
        {
            if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) != HAL_OK)
            {
                break;
            }
            if (RxHeader.IdType == FDCAN_STANDARD_ID)
            {
                uint32_t id = RxHeader.Identifier;
                if (((id >> CAN_ID_UPGRADE_SHIFT) & 0x01U) != 0U)
                {
                    if ((id & 0x1FU) == CAN_DEVICE_ID &&
                        (RxData[0] == OTA_CMD_ENTER_BOOT || RxData[0] == OTA_CMD_START))
                    {
                        TMC_Set_Motor_Cmd(MOTOR_MODE_STOP, 0.0f);
                        g_ota_enter_boot_pending = 1U;
                    }
                    continue;
                }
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
                            uint8_t *p_target = (uint8_t *)&target_value;
                            p_target[0] = RxData[14];
                            p_target[1] = RxData[15];
                            p_target[2] = RxData[16];
                            p_target[3] = RxData[17];
                            TMC_Set_Motor_Cmd(MOTOR_MODE_TORQUE, target_value);
                        }
                        // 3. 【速度指令】
                        else if (RxData[2] == 0x0A && RxData[3] == 0x0E) 
                        {
                            uint8_t *p_target = (uint8_t *)&target_value;
                            p_target[0] = RxData[9];
                            p_target[1] = RxData[10];
                            p_target[2] = RxData[11];
                            p_target[3] = RxData[12];
                            TMC_Set_Motor_Cmd(MOTOR_MODE_VELOCITY, target_value);
                        }
                        // 4. 【位置指令】(支持双阶段目标: 指根 target_value + 指中 mid_target)
                        else if (RxData[2] == 0x0A && RxData[3] == 0x0D) 
                        {
                            uint8_t *p_target = (uint8_t *)&target_value;
                            p_target[0] = RxData[5];
                            p_target[1] = RxData[6];
                            p_target[2] = RxData[7];
                            p_target[3] = RxData[8];

                            float mid_target = 0.0f;
                            // 若主控下发 16 字节 DLC，则解析 Byte 9..12 的指中目标角度
                            if (RxHeader.DataLength >= FDCAN_DLC_BYTES_16) {
                                uint8_t *p_mid = (uint8_t *)&mid_target;
                                p_mid[0] = RxData[9];
                                p_mid[1] = RxData[10];
                                p_mid[2] = RxData[11];
                                p_mid[3] = RxData[12];
                            }

                            // 电机内编调试模式允许 [-360°, +360°]；正常模式允许 [-180°, +180°] 以便重装磁铁未标零时使能就地保位不甩动
                            float lim_max = (g_motor_internal_mode_req != 0U) ? 360.0f : 180.0f;
                            if (target_value >= -lim_max && target_value <= lim_max) {
                                TMC_Set_DualStage_Target(target_value, mid_target);
                            }
                        }
                    }
                }
                // ========== 处理独立置零指令 ==========
                else if (msg_type == MSG_TYPE_ZEROING)
                {
                    /* 关键修复：严禁在最高优先级 FDCAN 中断中擦写 Flash（会冻结 CPU/SysTick ~22ms 并丢帧）；
                     * 仅置位待处理标志，由主循环 1ms 上下文原子完成：KTH7823 新鲜采样 + Flash 落盘 + TMC6460 与外环全状态清零 */
                    g_zero_calib_pending = 1U;
                }
                // ========== 处理主控下发的故障码/错误码查询请求 ==========
                else if (msg_type == MSG_TYPE_FAULT_CODE)
                {
                    if (g_hall_fault_status != HALL_FAULT_NONE) {
                        CAN_Send_Fault_Code(0x0101U, 3U, g_hall_fault_status);
                    } else {
                        CAN_Send_Fault_Code(0x0000U, 0U, 0U);
                    }
                }
                else if (msg_type == MSG_TYPE_ERROR_CODE)
                {
                    if (g_hall_fault_status != HALL_FAULT_NONE) {
                        CAN_Send_Error_Code(0x0401U, 2U, g_hall_fault_status);
                    } else {
                        CAN_Send_Error_Code(0x0000U, 0U, 0U);
                    }
                }
                // ========== 处理版本与参数配置同步报文 ==========
                else if (msg_type == MSG_TYPE_VERSION_PARAM)
                {
                    uint8_t subcmd = RxData[0];
                    if (subcmd == 0x01) // 查询版本信息与 96-bit 硬件 UID
                    {
                        CAN_Send_Version_Report();
                    }
                    else if (subcmd == 0x02) // 参数同步
                    {
                        uint8_t param_id = RxData[1];
                        int32_t val = (int32_t)(RxData[2] | (RxData[3] << 8) | (RxData[4] << 16) | (RxData[5] << 24));
                        if (param_id == 0x06) {
                            uint8_t mask = (uint8_t)(val & 0xFF);
                            if ((mask & 0x80U) && (mask & (1U << (CAN_DEVICE_ID - 1)))) {
                                g_fault_override_active = 1U;
                            } else {
                                g_fault_override_active = 0U;
                            }
                        }
                        if (param_id == 0x07) {
                            uint8_t mask = (uint8_t)(val & 0xFF);
                            g_motor_internal_mode_req = (mask & (1U << (CAN_DEVICE_ID - 1))) ? 1U : 0U;
                        }
                        if (param_id == (0x40 + (CAN_DEVICE_ID - 1))) {
                            g_kth7823_offset = (uint16_t)val;
                            g_offset_sync_pending = 1U;
                        }
                        if (param_id == (0x45 + (CAN_DEVICE_ID - 1))) {
                            g_phi_e_manual_val = (uint16_t)(val & 0xFFFF);
                            g_phi_e_manual_pending = 1U;
                        }
                        if (param_id == 0x48) {
                            uint8_t target_node = (uint8_t)(val & 0xFF);
                            if (target_node == 0U || target_node == CAN_DEVICE_ID) {
                                g_phi_e_calib_pending = 1U;
                            }
                        }
                    }
                    else if (subcmd == 0x03) // 固化至本地 Flash
                    {
                        g_flash_save_pending = 1U;
                    }
                    else if (subcmd == 0x04) // 应变片重新采样 100 次标定基准值 (Tare)
                    {
                        hstrains1.fault_status = STRAIN_FAULT_NONE;
                        hstrains2.fault_status = STRAIN_FAULT_NONE;
                        g_strain_fault_status = STRAIN_FAULT_NONE;
                        if (!(hstrains1.fault_status & (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL))) {
                            Strains_StartTare(&hstrains1, 100);
                        }
                        if (!(hstrains2.fault_status & (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL))) {
                            Strains_StartTare(&hstrains2, 100);
                        }
                    }
                }
            }
        }
    }
}

// ============================================================================
// 发送硬件 UID、版本信息与本地 Flash 零点标定偏置 (48字节 CAN-FD)
// ============================================================================
void CAN_Send_Version_Report(void)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[48] = {0};

    TxHeader.Identifier = (CAN_DIR_BOARD_TO_HOST << CAN_ID_DIR_SHIFT) | (MSG_TYPE_VERSION_PARAM << CAN_ID_MSG_TYPE_SHIFT) | CAN_DEVICE_ID;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_48;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = 0x01;
    TxData[1] = 1; TxData[2] = 0; TxData[3] = 0; // HW v1.0.0
    TxData[4] = 2; TxData[5] = 1; TxData[6] = 0; // FW v2.1.0
    {
        Ota_Meta_t meta;
        if (Ota_FingerLoadMeta(&meta) && meta.app_version != 0U) {
            TxData[4] = (uint8_t)((meta.app_version >> 16U) & 0xFFU);
            TxData[5] = (uint8_t)((meta.app_version >> 8U)  & 0xFFU);
            TxData[6] = (uint8_t)(meta.app_version          & 0xFFU);
        }
    }
    TxData[7] = 2; // dev_type: 弯曲指

    uint32_t uid0 = HAL_GetUIDw0();
    uint32_t uid1 = HAL_GetUIDw1();
    uint32_t uid2 = HAL_GetUIDw2();
    memcpy(&TxData[8], &uid0, 4);
    memcpy(&TxData[12], &uid1, 4);
    memcpy(&TxData[16], &uid2, 4);
    strncpy((char *)&TxData[20], __DATE__, 12);
    strncpy((char *)&TxData[32], __TIME__, 9);
    TxData[41] = 0;
    TxData[42] = (uint8_t)(g_kth7823_offset & 0xFF);
    TxData[43] = (uint8_t)((g_kth7823_offset >> 8) & 0xFF);
    TxData[44] = (uint8_t)(g_calibrated_phi_e_offset & 0xFF);
    TxData[45] = (uint8_t)((g_calibrated_phi_e_offset >> 8) & 0xFF);
    TxData[46] = g_phi_e_calib_done;
    TxData[47] = g_calibrated_spienc_invert;

    uint32_t wait_count = 4000;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0) && (--wait_count > 0)) { __NOP(); }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

// ============================================================================
// 发送传感器状态反馈 (应变片、角度、温度)
// ============================================================================
void CAN_Send_Sensor_FB(void)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0};

    // 构建 ID，方向位为 CAN_DIR_BOARD_TO_HOST
    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_BOARD_TO_HOST, MSG_TYPE_SENSOR_FB, 0, 0, CAN_DEVICE_ID);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8; 
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    // 获取传感器数据并强制转换为 16 位整型
    int16_t strain1 = (int16_t)Strains_GetFilteredValue(&hstrains1);
    int16_t strain2 = (int16_t)Strains_GetFilteredValue(&hstrains2);
    int32_t angle_diff = (int32_t)g_hall_angle - (int32_t)g_kth7823_offset;
    while (angle_diff > 32767) angle_diff -= 65536;
    while (angle_diff < -32768) angle_diff += 65536;
    int16_t angle = (int16_t)angle_diff;
    int16_t temp = (int16_t)Temperature_GetFiltered();

    // 存入 TxData (小端模式存储)
    TxData[0] = strain1 & 0xFF;
    TxData[1] = (strain1 >> 8) & 0xFF;
    
    TxData[2] = strain2 & 0xFF;
    TxData[3] = (strain2 >> 8) & 0xFF;
    
    TxData[4] = angle & 0xFF;
    TxData[5] = (angle >> 8) & 0xFF;
    
    TxData[6] = temp & 0xFF;
    TxData[7] = (temp >> 8) & 0xFF;

    {
        uint32_t wait_count = 4000;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

// ============================================================================
// 发送电机状态反馈 (位置、速度、力矩)
// ============================================================================
void CAN_Send_Motor_State_FB(void)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[32] = {0}; 

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_BOARD_TO_HOST, MSG_TYPE_MOTOR_CTRL, 0, 0, CAN_DEVICE_ID);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_32; 
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = 0x28; // TINT32 特征头

    /* 附带上电/去皮 100 次采样得出的 ADC 基准值与 DAC 拉低补偿值，供主控与上位机观测 */
    uint16_t z1 = (uint16_t)(hstrains1.zero_offset + 0.5f);
    uint16_t z2 = (uint16_t)(hstrains2.zero_offset + 0.5f);
    uint16_t d1 = (uint16_t)dac1_value;
    uint16_t d2 = (uint16_t)dac2_value;
    TxData[1]  = (uint8_t)(z1 & 0xFF);
    TxData[2]  = (uint8_t)((z1 >> 8) & 0xFF);
    TxData[3]  = (uint8_t)(z2 & 0xFF);
    TxData[4]  = (uint8_t)((z2 >> 8) & 0xFF);
    TxData[5]  = (uint8_t)(d1 & 0xFF);
    TxData[6]  = (uint8_t)((d1 >> 8) & 0xFF);
    TxData[19] = (uint8_t)(d2 & 0xFF);
    TxData[20] = (uint8_t)((d2 >> 8) & 0xFF);

    int32_t motor_pos = 0;
    int32_t motor_vel = 0;
    int32_t motor_tqe = 0;

    // 从 TMC6460 中安全读取原始 32 位状态值 (内部会处理好 SPI 极性切换)
    TMC_Get_Motor_State(&motor_pos, &motor_vel, &motor_tqe);
    
    // 直接按 4 字节存入数组的指定偏移量
    uint8_t *p_pos = (uint8_t *)&motor_pos;
    TxData[7] = p_pos[0]; TxData[8] = p_pos[1]; TxData[9] = p_pos[2]; TxData[10] = p_pos[3];
    
    uint8_t *p_vel = (uint8_t *)&motor_vel;
    TxData[11] = p_vel[0]; TxData[12] = p_vel[1]; TxData[13] = p_vel[2]; TxData[14] = p_vel[3];
    
    uint8_t *p_tqe = (uint8_t *)&motor_tqe;
    TxData[15] = p_tqe[0]; TxData[16] = p_tqe[1]; TxData[17] = p_tqe[2]; TxData[18] = p_tqe[3];

    // Bit 1 标识霍尔传感器故障状态
    TxData[21] = (g_hall_fault_status != HALL_FAULT_NONE) ? 0x02U : 0x00U;

    // Byte 22: 当前所处的弯曲阶段 (0: 第一阶段基节, 1: 第二阶段指中蜷缩)
    TxData[22] = (uint8_t)g_finger_stage;
    // Byte 23: 指中当前实际蜷缩角度 (0 ~ 60°, 分辨率 0.5°, 0~120)
    int16_t mid_code = (int16_t)(g_mid_actual_deg * 2.0f + 0.5f);
    TxData[23] = (uint8_t)(mid_code > 255 ? 255 : (mid_code < 0 ? 0 : mid_code)); 

    // Byte 24..31: TMC6460 片内结温、诊断位掩码、STATUS_FLAGS|EVENTS 融合快照与静默失控标志 (32B CAN-FD 扩展)
    TxData[24] = g_tmc_chip_temp_c;
    TxData[25] = g_tmc_diag_flags;
    uint32_t ev_snap = g_tmc_status_flags | (g_tmc_chip_events & 0x20003470U);
    TxData[26] = (uint8_t)(ev_snap & 0xFFU);
    TxData[27] = (uint8_t)((ev_snap >> 8) & 0xFFU);
    TxData[28] = (uint8_t)((ev_snap >> 16) & 0xFFU);
    TxData[29] = (uint8_t)((ev_snap >> 24) & 0xFFU);
    TxData[30] = g_tmc_silent_stall;
    TxData[31] = 0x00U;

    {
        uint32_t wait_count = 4000;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

// ============================================================================
// 发送 8 字节故障码报文 (MSG_TYPE_FAULT_CODE = 4, 严格遵循 IR-12-002 / 3.14.4)
// Byte 0~1: u16 fault_code (小端, 如 0x0101 单轴霍尔传感器断路)
// Byte 2:   u8  fault_level (3 = FATAL / 一级严重 P0)
// Byte 3:   u8  joint_ch_id (本机 CAN_DEVICE_ID)
// Byte 4~5: s16 触发时刻霍尔原始角度快照
// Byte 6:   u8  sub_reason (HALL_FAULT_xxx 子原因位掩码: 0x01无反馈, 0x02断线, 0x04数据异常)
// Byte 7:   u8  触发时刻温度快照 (℃)
// ============================================================================
void CAN_Send_Fault_Code(uint16_t fault_code, uint8_t fault_level, uint8_t sub_reason)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_BOARD_TO_HOST, MSG_TYPE_FAULT_CODE, 0, 0, CAN_DEVICE_ID);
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
    TxData[4] = (uint8_t)(g_hall_angle & 0xFFU);
    TxData[5] = (uint8_t)((g_hall_angle >> 8) & 0xFFU);
    TxData[6] = sub_reason;
    TxData[7] = (uint8_t)((int16_t)Temperature_GetFiltered() & 0xFF);

    {
        uint32_t wait_count = 4000;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

// ============================================================================
// 发送 8 字节全局错误码报文 (MSG_TYPE_ERROR_CODE = 5, 严格遵循 IR-12-002)
// Byte 0~1: u16 error_code (小端, 如 0x0401 ERR_HALL_DISCONNECT)
// Byte 2:   u8  fault_level (2 = FAULT)
// Byte 3:   u8  joint_ch_id (本机 CAN_DEVICE_ID)
// Byte 4~5: s16 触发时刻霍尔原始角度快照
// Byte 6:   u8  sub_reason (HALL_FAULT_xxx 子原因位掩码)
// Byte 7:   u8  触发时刻温度快照 (℃)
// ============================================================================
void CAN_Send_Error_Code(uint16_t error_code, uint8_t fault_level, uint8_t sub_reason)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_BOARD_TO_HOST, MSG_TYPE_ERROR_CODE, 0, 0, CAN_DEVICE_ID);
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
    TxData[4] = (uint8_t)(g_hall_angle & 0xFFU);
    TxData[5] = (uint8_t)((g_hall_angle >> 8) & 0xFFU);
    TxData[6] = sub_reason;
    TxData[7] = (uint8_t)((int16_t)Temperature_GetFiltered() & 0xFF);

    {
        uint32_t wait_count = 4000;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}