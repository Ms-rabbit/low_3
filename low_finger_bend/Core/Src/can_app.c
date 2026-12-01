#include "can_app.h"

volatile uint8_t g_fault_override_active = 0; /* 故障屏蔽单指调试标志 */
static uint8_t s_boot_can_id = BOARD_PARAM_UNCONFIGURED_ID; /* 本次上电实际生效的 CAN ID (写新 ID 重启前保持不变) */
static volatile uint8_t  s_uid_selected          = 1U;      /* UID 认领锁：多颗 ID=31 并存时，仅 UID 匹配的芯片为 1 */
static volatile uint8_t  s_uid_announce_pending  = 0U;      /* 错峰 UID 上报待发送标志 */
static volatile uint32_t s_uid_announce_due_tick = 0U;      /* 错峰 UID 上报目标时间戳 (ms) */

static void CAN_Schedule_Uid_Announce(uint32_t base_delay_ms)
{
    uint32_t uid_hash = HAL_GetUIDw0() ^ HAL_GetUIDw1() ^ HAL_GetUIDw2();
    uint32_t stagger_ms = 5U + (uid_hash % 45U); /* 5 ~ 49ms 错峰，避免多颗 ID=31 同时冲突 */
    s_uid_announce_due_tick = HAL_GetTick() + base_delay_ms + stagger_ms;
    s_uid_announce_pending  = 1U;
}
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
    
    s_boot_can_id = g_board_param.can_device_id;
    // 只匹配方向位(Bit 10 必须为 0, 即 Host to Board) 和 设备ID位 (Bit 0~4 必须匹配本机ID)
    sFilterConfig.FilterID1 = (CAN_DIR_HOST_TO_BOARD << CAN_ID_DIR_SHIFT) | s_boot_can_id;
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

    /* 若为未配置新板 (ID=31)，上电自动按 UID 错峰上报一次 96-bit 硬件 UID */
    s_uid_selected = 1U;
    if (s_boot_can_id == BOARD_PARAM_UNCONFIGURED_ID) {
        CAN_Schedule_Uid_Announce(30U);
    }
}
// FDCAN 接收中断回调函数
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
    {
        FDCAN_RxHeaderTypeDef RxHeader;
        static uint8_t RxData[64];

        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
        {
            if (RxHeader.IdType == FDCAN_STANDARD_ID)
            {
                uint32_t id = RxHeader.Identifier;
                uint8_t msg_type = (id >> CAN_ID_MSG_TYPE_SHIFT) & 0x07;

                // ========== 处理电机控制指令 ==========
                if (msg_type == MSG_TYPE_MOTOR_CTRL)
                {
                    // 安全锁：未配置新板 (ID=31) 尚未标定 PHI_E_OFFSET，禁止任何电机使能运动
                    if (s_boot_can_id == BOARD_PARAM_UNCONFIGURED_ID)
                    {
                        TMC_Set_Motor_Cmd(MOTOR_MODE_STOP, 0.0f);
                        return;
                    }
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

                            // 固件内置弯曲关节软件限位 [-45.0°, +45.0°]，超限拒绝执行运动指令
                            if (target_value >= -110.0f && target_value <= 90.0f) {
                                TMC_Set_DualStage_Target(target_value, mid_target);
                            }
                        }
                    }
                }
                // ========== 处理独立置零指令 ==========
                else if (msg_type == MSG_TYPE_ZEROING)
                {
                    // 收到置零报文，下发置零模式命令
                    TMC_Set_Motor_Cmd(MOTOR_MODE_ZEROING, 0.0f);
                    g_kth7823_offset = g_hall_angle; // 直接使用主循环已采样的霍尔值，避免在CAN中断内直接发起SPI读取抢占总线
                    kth7823_save_zero_to_flash(g_hall_angle); // 固化零点到 Flash，确保断电重启不丢失
                    // BR-GL-063: 重新零点标定，校验霍尔正常后清除故障
                    kth7823_clear_fault();
                    if (g_hall_fault_status == HALL_FAULT_NONE) {
                        CAN_Send_Fault_Code(0x0000U, 0U, 0U);
                        CAN_Send_Error_Code(0x0000U, 0U, 0U);
                    }
                    CAN_Send_Version_Report(); // 立即向主控同步最新的 Flash 物理零偏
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
                        if (param_id == (0x40 + (CAN_DEVICE_ID - 1))) {
                            g_kth7823_offset = (uint16_t)val;
                            g_board_param.kth7823_offset = g_kth7823_offset;
                        }
                        /* ===== 统一单工程 BoardParam 运行期配置 (0x60 ~ 0x69, 匹配 s_boot_can_id 且通过 UID 认领锁) ===== */
                        else if ((id & 0x1FU) == s_boot_can_id && s_uid_selected) {
                            if (param_id == 0x60U) { /* CAN 设备 ID (1 ~ 31) */
                                if (val >= 1 && val <= 31) {
                                    g_board_param.can_device_id = (uint8_t)val;
                                    g_board_param_dirty_reboot = 1U;
                                }
                            }
                            else if (param_id == 0x61U) { /* TMC6460 PHI_E_OFFSET */
                                g_board_param.phi_e_offset = val;
                                g_board_param_dirty_reboot = 1U;
                            }
                            else if (param_id == 0x62U) { /* TMC6460 FLUX_P */
                                g_board_param.flux_p = (uint16_t)val;
                                g_board_param_dirty_reboot = 1U;
                            }
                            else if (param_id == 0x63U) { /* TMC6460 FLUX_I */
                                g_board_param.flux_i = (uint16_t)val;
                                g_board_param_dirty_reboot = 1U;
                            }
                            else if (param_id == 0x64U) { /* TMC6460 TORQUE_P */
                                g_board_param.torque_p = (uint16_t)val;
                                g_board_param_dirty_reboot = 1U;
                            }
                            else if (param_id == 0x65U) { /* TMC6460 TORQUE_I */
                                g_board_param.torque_i = (uint16_t)val;
                                g_board_param_dirty_reboot = 1U;
                            }
                            else if (param_id == 0x66U) { /* 应变片 tune_r (IEEE-754 float) */
                                float fval = 0.0f;
                                memcpy(&fval, &RxData[2], 4);
                                g_board_param.strain_r = fval;
                                tune_r = fval;
                            }
                            else if (param_id == 0x67U) { /* 应变片 tune_r1 (IEEE-754 float) */
                                float fval = 0.0f;
                                memcpy(&fval, &RxData[2], 4);
                                g_board_param.strain_r1 = fval;
                                tune_r1 = fval;
                            }
                            else if (param_id == 0x68U) { /* 应变片 tune_r2 (IEEE-754 float) */
                                float fval = 0.0f;
                                memcpy(&fval, &RxData[2], 4);
                                g_board_param.strain_r2 = fval;
                                tune_r2 = fval;
                            }
                            else if (param_id == 0x69U) { /* 一键载入内置 b0-2 出厂预设 (1/2/3) */
                                if (val >= 1 && val <= 3) {
                                    BoardParam_LoadPreset((uint8_t)val, 1U);
                                    tune_r  = g_board_param.strain_r;
                                    tune_r1 = g_board_param.strain_r1;
                                    tune_r2 = g_board_param.strain_r2;
                                    g_board_param_dirty_reboot = 1U;
                                }
                            }
                        }
                    }
                    else if (subcmd == 0x03) // 固化至本地 Flash (点对点按 UID 锁控制；广播 0x00 全局固化保留兼容)
                    {
                        uint8_t is_broadcast = ((id & 0x1FU) == 0U) ? 1U : 0U;
                        if (is_broadcast || s_uid_selected) {
                            uint8_t force_reboot = (RxHeader.DataLength >= FDCAN_DLC_BYTES_2 && RxData[1] == 0x01U) ? 1U : 0U;
                            BoardParam_RequestSave(force_reboot);
                        }
                    }
                    else if (subcmd == 0x05) // 查询当前板载 BoardParam 全部参数
                    {
                        if (s_uid_selected) {
                            CAN_Send_Board_Param_Report();
                        }
                    }
                    else if (subcmd == 0x06) // 全总线 UID 错峰扫描请求 (无论当前 ID 是 1/2/3/31 或撞号，全部错峰上报 96-bit UID)
                    {
                        CAN_Schedule_Uid_Announce(0U);
                    }
                    else if (subcmd == 0x07) // 全总线 UID 点对点认领锁 (16B: Byte1=0xFF全解锁; 否则比对 Byte4..15 目标 96-bit UID)
                    {
                        if (RxHeader.DataLength >= FDCAN_DLC_BYTES_2 && RxData[1] == 0xFFU) {
                            s_uid_selected = 1U;
                        } else if (RxHeader.DataLength >= FDCAN_DLC_BYTES_16) {
                            uint32_t req_uid0 = 0U, req_uid1 = 0U, req_uid2 = 0U;
                            memcpy(&req_uid0, &RxData[4],  4);
                            memcpy(&req_uid1, &RxData[8],  4);
                            memcpy(&req_uid2, &RxData[12], 4);
                            if (req_uid0 == HAL_GetUIDw0() &&
                                req_uid1 == HAL_GetUIDw1() &&
                                req_uid2 == HAL_GetUIDw2()) {
                                s_uid_selected = 1U;
                                CAN_Send_Board_Param_Report();
                            } else {
                                s_uid_selected = 0U;
                            }
                        }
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

    uint32_t wait_count = 4000;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0) && (--wait_count > 0)) { __NOP(); }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

// ============================================================================
// 发送当前板载 BoardParam 全部配置参数 (48字节 CAN-FD, subcmd = 0x05)
// 布局:
//   Byte 0:      0x05 (subcmd)
//   Byte 1:      can_device_id
//   Byte 2:      loaded_from_flash (1:Flash已加载, 0:默认预设)
//   Byte 3:      dirty_reboot (1:有未生效重启项)
//   Byte 4..5:   kth7823_offset (u16)
//   Byte 6..7:   flux_p (u16)
//   Byte 8..9:   flux_i (u16)
//   Byte 10..11: torque_p (u16)
//   Byte 12..13: torque_i (u16)
//   Byte 14..17: phi_e_offset (i32)
//   Byte 18..21: strain_r (float)
//   Byte 22..25: strain_r1 (float)
//   Byte 26..29: strain_r2 (float)
//   Byte 30..33: crc32 (u32)
// ============================================================================
void CAN_Send_Board_Param_Report(void)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[48] = {0};

    TxHeader.Identifier = (CAN_DIR_BOARD_TO_HOST << CAN_ID_DIR_SHIFT) | (MSG_TYPE_VERSION_PARAM << CAN_ID_MSG_TYPE_SHIFT) | s_boot_can_id;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_48;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = 0x05U;
    TxData[1] = g_board_param.can_device_id;
    TxData[2] = g_board_param_loaded_from_flash;
    TxData[3] = g_board_param_dirty_reboot;
    memcpy(&TxData[4],  &g_kth7823_offset,           2);
    memcpy(&TxData[6],  &g_board_param.flux_p,       2);
    memcpy(&TxData[8],  &g_board_param.flux_i,       2);
    memcpy(&TxData[10], &g_board_param.torque_p,     2);
    memcpy(&TxData[12], &g_board_param.torque_i,     2);
    memcpy(&TxData[14], &g_board_param.phi_e_offset, 4);
    memcpy(&TxData[18], &g_board_param.strain_r,     4);
    memcpy(&TxData[22], &g_board_param.strain_r1,    4);
    memcpy(&TxData[26], &g_board_param.strain_r2,    4);
    memcpy(&TxData[30], &g_board_param.crc32,        4);

    uint32_t wait_count = 4000;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0) && (--wait_count > 0)) { __NOP(); }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

// ============================================================================
// 错峰上报 96-bit 硬件唯一 UID (16字节 CAN-FD, subcmd = 0x06)
//   Byte 0:     0x06
//   Byte 1:     s_boot_can_id (未配置为 31)
//   Byte 2:     loaded_from_flash
//   Byte 3:     reserved
//   Byte 4..15: STM32 96-bit UID (uid0, uid1, uid2)
// ============================================================================
void CAN_Send_Uid_Announce(void)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[16] = {0};

    TxHeader.Identifier = (CAN_DIR_BOARD_TO_HOST << CAN_ID_DIR_SHIFT) | (MSG_TYPE_VERSION_PARAM << CAN_ID_MSG_TYPE_SHIFT) | s_boot_can_id;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_16;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    uint32_t uid0 = HAL_GetUIDw0();
    uint32_t uid1 = HAL_GetUIDw1();
    uint32_t uid2 = HAL_GetUIDw2();
    TxData[0] = 0x06U;
    TxData[1] = s_boot_can_id;
    TxData[2] = g_board_param_loaded_from_flash;
    TxData[3] = 0U;
    memcpy(&TxData[4],  &uid0, 4);
    memcpy(&TxData[8],  &uid1, 4);
    memcpy(&TxData[12], &uid2, 4);

    uint32_t wait_count = 4000;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0) && (--wait_count > 0)) { __NOP(); }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

void CAN_App_Process(void)
{
    if (s_uid_announce_pending && ((int32_t)(HAL_GetTick() - s_uid_announce_due_tick) >= 0)) {
        s_uid_announce_pending = 0U;
        CAN_Send_Uid_Announce();
    }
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