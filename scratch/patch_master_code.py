import os

def patch_master():
    print("Patching low_master...")

    # 1. Patch protocol.h
    h_path = os.path.join("low_master", "Core", "Inc", "protocol.h")
    with open(h_path, "r", encoding="utf-8") as f:
        h = f.read().replace("\r\n", "\n")

    # Add Cmd_TargetCtrl_DualStage_Payload_t
    old_target_payload = """typedef struct {
    uint8_t  ctrl_mode;
    int16_t  target_val0;
    int16_t  target_val1;
    int16_t  target_val2;
    int16_t  target_val3;
    int16_t  target_val4;
} Cmd_TargetCtrl_Payload_t;"""

    new_target_payload = """typedef struct {
    uint8_t  ctrl_mode;
    int16_t  target_val0;
    int16_t  target_val1;
    int16_t  target_val2;
    int16_t  target_val3;
    int16_t  target_val4;
} Cmd_TargetCtrl_Payload_t;

typedef struct {
    uint8_t  ctrl_mode;
    int16_t  target_val0;
    int16_t  target_val1;
    int16_t  target_val2;
    int16_t  target_val3;
    int16_t  target_val4;
    int16_t  target_mid0; // J1 弯曲指中蜷缩目标 (0.01°)
    int16_t  target_mid1; // J2 弯曲指中蜷缩目标 (0.01°)
    int16_t  target_mid2; // J3 弯曲指中蜷缩目标 (0.01°)
} Cmd_TargetCtrl_DualStage_Payload_t;"""

    if old_target_payload in h and "Cmd_TargetCtrl_DualStage_Payload_t" not in h:
        h = h.replace(old_target_payload, new_target_payload)
        print("  [OK] Patched Cmd_TargetCtrl_DualStage_Payload_t in protocol.h")

    # Add target_mid to Cmd_Snapshot_t
    old_cmd_snapshot = """typedef struct {
    uint8_t  sys_ctrl;      /* SYS_CTRL_DISABLE / SYS_CTRL_ENABLE / SYS_CTRL_CLEAR_FAULT */
    uint8_t  joint_mask;    /* 独立控制使能掩码 (Bit 0~4) */
    uint8_t  stop_mode;     /* STOP_MODE_SMOOTH / STOP_MODE_FAST */
    uint8_t  ctrl_mode;     /* CTRL_MODE_POSITION / CTRL_MODE_COMPLIANT */
    int16_t  target_val[5]; /* 目标值（可能是角度0.01°或力矩mA，具体由控制模式/应用决定） */
} Cmd_Snapshot_t;"""

    new_cmd_snapshot = """typedef struct {
    uint8_t  sys_ctrl;      /* SYS_CTRL_DISABLE / SYS_CTRL_ENABLE / SYS_CTRL_CLEAR_FAULT */
    uint8_t  joint_mask;    /* 独立控制使能掩码 (Bit 0~4) */
    uint8_t  stop_mode;     /* STOP_MODE_SMOOTH / STOP_MODE_FAST */
    uint8_t  ctrl_mode;     /* CTRL_MODE_POSITION / CTRL_MODE_COMPLIANT */
    int16_t  target_val[5]; /* 目标值（可能是角度0.01°或力矩mA，具体由控制模式/应用决定） */
    int16_t  target_mid[3]; /* 3个弯曲手指的第二阶段 (指中蜷缩) 目标角度 (单位: 0.01°) */
} Cmd_Snapshot_t;"""

    if old_cmd_snapshot in h and "target_mid[3]" not in h:
        h = h.replace(old_cmd_snapshot, new_cmd_snapshot)
        print("  [OK] Patched Cmd_Snapshot_t in protocol.h")

    # Add stage and cur_mid_p to Fb_Snapshot_t
    old_fb_snapshot = "    uint16_t wave_raw_temp[2];/* 2 侧摆指 NTC 12位裸 ADC 读数 */\n} Fb_Snapshot_t;"
    new_fb_snapshot = """    uint16_t wave_raw_temp[2];/* 2 侧摆指 NTC 12位裸 ADC 读数 */
    uint8_t  stage[3];        /* 3 弯曲指当前所处阶段 (0: 基节, 1: 指中) */
    int16_t  cur_mid_p[3];    /* 3 弯曲指指中当前实际蜷缩角度 (0.01°) */
} Fb_Snapshot_t;"""

    if old_fb_snapshot in h and "cur_mid_p[3]" not in h:
        h = h.replace(old_fb_snapshot, new_fb_snapshot)
        print("  [OK] Patched Fb_Snapshot_t in protocol.h")

    with open(h_path, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(h)

    # 2. Patch protocol.c
    c_path = os.path.join("low_master", "Core", "Src", "protocol.c")
    with open(c_path, "r", encoding="utf-8") as f:
        c = f.read().replace("\r\n", "\n")

    # In Protocol_Init, init target_mid
    old_init = "            g_cmd_buf[b].target_val[i] = 0;\n        }"
    new_init = """            g_cmd_buf[b].target_val[i] = 0;
        }
        for (int i = 0; i < 3; i++) {
            g_cmd_buf[b].target_mid[i] = 0;
        }"""
    if old_init in c and "target_mid[i] = 0;" not in c:
        c = c.replace(old_init, new_init)
        print("  [OK] Patched Protocol_Init in protocol.c")

    # In Protocol_ParseBuffer, support 17-byte and 11-byte CMD_TARGET_CTRL
    old_target_parse = """            if (length == sizeof(Cmd_TargetCtrl_Payload_t)) {
                const Cmd_TargetCtrl_Payload_t *p = (const Cmd_TargetCtrl_Payload_t *)payload;"""

    new_target_parse = """            if (length >= sizeof(Cmd_TargetCtrl_Payload_t)) {
                const Cmd_TargetCtrl_Payload_t *p = (const Cmd_TargetCtrl_Payload_t *)payload;
                const Cmd_TargetCtrl_DualStage_Payload_t *p_dual = (length >= sizeof(Cmd_TargetCtrl_DualStage_Payload_t)) ? (const Cmd_TargetCtrl_DualStage_Payload_t *)payload : NULL;"""

    if old_target_parse in c and "p_dual" not in c:
        c = c.replace(old_target_parse, new_target_parse)
        print("  [OK] Patched CMD_TARGET_CTRL parse condition in protocol.c")

    # In Protocol_ParseBuffer, copy target_mid
    old_copy_target = """                    for (int i = 0; i < 5; i++) {
                        g_cmd_buf[write_idx].target_val[i] = targets[i];
                    }"""

    new_copy_target = """                    for (int i = 0; i < 5; i++) {
                        g_cmd_buf[write_idx].target_val[i] = targets[i];
                    }
                    for (int i = 0; i < 3; i++) {
                        if (p_dual != NULL) {
                            if (i == 0) g_cmd_buf[write_idx].target_mid[0] = p_dual->target_mid0;
                            else if (i == 1) g_cmd_buf[write_idx].target_mid[1] = p_dual->target_mid1;
                            else if (i == 2) g_cmd_buf[write_idx].target_mid[2] = p_dual->target_mid2;
                        } else {
                            g_cmd_buf[write_idx].target_mid[i] = 0;
                        }
                    }"""

    if old_copy_target in c and "p_dual->target_mid0" not in c:
        c = c.replace(old_copy_target, new_copy_target)
        print("  [OK] Patched copy target_mid in protocol.c")

    # In Protocol_SendStatusFeedback, pack 58 bytes (stage_mask in reserved byte 5, mid actual in tail)
    old_status_fb = """    payload->rgb_state  = fb->rgb_state;
    payload->pump_state = fb->pump_state;
    for (int i = 0; i < 5; i++) {
        payload->mag_raw[i] = fb->mag_raw[i];
    }

    tx_len = sizeof(Protocol_Header_t) + header->length;"""

    new_status_fb = """    payload->rgb_state  = fb->rgb_state;
    payload->pump_state = fb->pump_state;
    for (int i = 0; i < 5; i++) {
        payload->mag_raw[i] = fb->mag_raw[i];
    }

    // 附加上行双阶段数据 (满 64 字节 HID 帧，紧凑利用末尾 3 字节)
    // 载荷长度从 55 扩展到 58 字节
    header->length = 58;
    uint8_t stage_mask = (fb->stage[0] & 1) | ((fb->stage[1] & 1) << 1) | ((fb->stage[2] & 1) << 2);
    tx_buf[sizeof(Protocol_Header_t) + 1] = stage_mask; // 写入预留字节 reserved (Byte 5)
    
    // 末尾 3 字节存入 3 弯曲指的指中实际角度 (0~60°)
    tx_buf[sizeof(Protocol_Header_t) + 55] = (uint8_t)(fb->cur_mid_p[0] > 0 ? (fb->cur_mid_p[0] / 100) : 0);
    tx_buf[sizeof(Protocol_Header_t) + 56] = (uint8_t)(fb->cur_mid_p[1] > 0 ? (fb->cur_mid_p[1] / 100) : 0);
    tx_buf[sizeof(Protocol_Header_t) + 57] = (uint8_t)(fb->cur_mid_p[2] > 0 ? (fb->cur_mid_p[2] / 100) : 0);

    tx_len = sizeof(Protocol_Header_t) + header->length;"""

    if old_status_fb in c and "stage_mask" not in c:
        c = c.replace(old_status_fb, new_status_fb)
        print("  [OK] Patched Protocol_SendStatusFeedback in protocol.c")

    with open(c_path, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(c)

    # 3. Patch can_app.h
    can_h_path = os.path.join("low_master", "Core", "Inc", "can_app.h")
    with open(can_h_path, "r", encoding="utf-8") as f:
        can_h = f.read().replace("\r\n", "\n")

    # Add Stage and MidAngle to BendNode_t
    old_bend_node = """    // --- 新增: TMC6460 底层电机反馈状态 ---
    int32_t  MotorPos;       // 实际位置 (real_pos)
    int32_t  MotorVel;       // 实际速度 (real_vel)
    int32_t  MotorTqe;       // 实际电流/力矩 (real_tqe)
    uint8_t  MotorFault;     // 电机侧故障码
    uint32_t LastMotorUpdateTick; // 状态包看门狗"""

    new_bend_node = """    // --- 新增: TMC6460 底层电机反馈状态 ---
    int32_t  MotorPos;       // 实际位置 (real_pos)
    int32_t  MotorVel;       // 实际速度 (real_vel)
    int32_t  MotorTqe;       // 实际电流/力矩 (real_tqe)
    uint8_t  MotorFault;     // 电机侧故障码
    uint32_t LastMotorUpdateTick; // 状态包看门狗
    uint8_t  Stage;          // 0: 第一阶段基节, 1: 第二阶段指中蜷缩
    float    MidAngle;       // 指中实际蜷缩角度 (0 ~ 60°)"""

    if old_bend_node in can_h and "uint8_t  Stage;" not in can_h:
        can_h = can_h.replace(old_bend_node, new_bend_node)
        print("  [OK] Patched BendNode_t in can_app.h")

    # Declare CAN_Send_BendMotor_DualPosition
    old_func_decl = "void CAN_Send_BendMotor_Position(uint8_t node_id, float position);"
    new_func_decl = """void CAN_Send_BendMotor_Position(uint8_t node_id, float position);
void CAN_Send_BendMotor_DualPosition(uint8_t node_id, float base_position, float mid_position);"""

    if old_func_decl in can_h and "CAN_Send_BendMotor_DualPosition" not in can_h:
        can_h = can_h.replace(old_func_decl, new_func_decl)
        print("  [OK] Declared CAN_Send_BendMotor_DualPosition in can_app.h")

    with open(can_h_path, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(can_h)

    # 4. Patch can_app.c
    can_c_path = os.path.join("low_master", "Core", "Src", "can_app.c")
    with open(can_c_path, "r", encoding="utf-8") as f:
        can_c = f.read().replace("\r\n", "\n")

    # In HAL_FDCAN_RxFifo0Callback, extract Stage and MidAngle
    old_can_rx = """                                memcpy(&g_BendNodes[idx].MotorPos, &RxData[7],  4);
                                memcpy(&g_BendNodes[idx].MotorVel, &RxData[11], 4);
                                memcpy(&g_BendNodes[idx].MotorTqe, &RxData[15], 4);"""

    new_can_rx = """                                memcpy(&g_BendNodes[idx].MotorPos, &RxData[7],  4);
                                memcpy(&g_BendNodes[idx].MotorVel, &RxData[11], 4);
                                memcpy(&g_BendNodes[idx].MotorTqe, &RxData[15], 4);
                                g_BendNodes[idx].Stage    = RxData[22];
                                g_BendNodes[idx].MidAngle = (float)RxData[23] * 0.5f;"""

    if old_can_rx in can_c and "g_BendNodes[idx].Stage" not in can_c:
        can_c = can_c.replace(old_can_rx, new_can_rx)
        print("  [OK] Patched Stage and MidAngle extraction in can_app.c")

    # Implement CAN_Send_BendMotor_DualPosition
    old_send_pos = """void CAN_Send_BendMotor_Position(uint8_t node_id, float position)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[12] = {0}; // 数据在偏移 5，凑 FDCAN 档位 12

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_MOTOR_CTRL, 0, 0, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_12; 
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = 0x01; // 包头
    TxData[1] = 0x00;
    TxData[2] = 0x0A; // 位置控制特征 0x0A
    TxData[3] = 0x0D; // 位置控制特征 0x0D

    // 将 float 数据安全拆解为 4 字节放入 TxData
    uint8_t *p_pos = (uint8_t *)&position;
    TxData[5] = p_pos[0];
    TxData[6] = p_pos[1];
    TxData[7] = p_pos[2];
    TxData[8] = p_pos[3];


    // 增加防止 FIFO 满丢包的等待机制
    {
        uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}"""

    new_send_pos = """void CAN_Send_BendMotor_Position(uint8_t node_id, float position)
{
    CAN_Send_BendMotor_DualPosition(node_id, position, 0.0f);
}

void CAN_Send_BendMotor_DualPosition(uint8_t node_id, float base_position, float mid_position)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[16] = {0}; // 数据在偏移 5(base) 与 9(mid)，凑 FDCAN 档位 16

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_MOTOR_CTRL, 0, 0, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_16; 
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = 0x01; // 包头
    TxData[1] = 0x00;
    TxData[2] = 0x0A; // 位置控制特征 0x0A
    TxData[3] = 0x0D; // 位置控制特征 0x0D

    // 指根目标角度 (float)
    uint8_t *p_pos = (uint8_t *)&base_position;
    TxData[5] = p_pos[0];
    TxData[6] = p_pos[1];
    TxData[7] = p_pos[2];
    TxData[8] = p_pos[3];

    // 指中目标角度 (float)
    uint8_t *p_mid = (uint8_t *)&mid_position;
    TxData[9]  = p_mid[0];
    TxData[10] = p_mid[1];
    TxData[11] = p_mid[2];
    TxData[12] = p_mid[3];

    {
        uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}"""

    if old_send_pos in can_c and "CAN_Send_BendMotor_DualPosition" not in can_c:
        can_c = can_c.replace(old_send_pos, new_send_pos)
        print("  [OK] Implemented CAN_Send_BendMotor_DualPosition in can_app.c")

    with open(can_c_path, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(can_c)

    # 5. Patch app_freertos.c
    free_path = os.path.join("low_master", "Core", "Src", "app_freertos.c")
    with open(free_path, "r", encoding="utf-8") as f:
        free_c = f.read().replace("\r\n", "\n")

    # In control loop, call CAN_Send_BendMotor_DualPosition with target_mid
    old_call_bend = """                  if ((delta >= 0.005f && elapsed >= 10) || elapsed >= 50) {
                      CAN_Send_BendMotor_Position(i + 1, target_bend);
                      s_last_sent_bend[i] = target_bend;
                      s_last_bend_tick[i] = current_tick;
                  }"""

    new_call_bend = """                  if ((delta >= 0.005f && elapsed >= 10) || elapsed >= 50) {
                      float target_mid = (float)cmd.target_mid[i] / 100.0f;
                      CAN_Send_BendMotor_DualPosition(i + 1, target_bend, target_mid);
                      s_last_sent_bend[i] = target_bend;
                      s_last_bend_tick[i] = current_tick;
                  }"""

    if old_call_bend in free_c and "CAN_Send_BendMotor_DualPosition" not in free_c:
        free_c = free_c.replace(old_call_bend, new_call_bend)
        print("  [OK] Patched CAN_Send_BendMotor_DualPosition call in app_freertos.c")

    # In feedback loop, update stage and cur_mid_p into g_sys_feedback
    old_fb_update = """        g_sys_feedback.strain1[i] = g_BendNodes[i].Strain1;
        g_sys_feedback.strain2[i] = g_BendNodes[i].Strain2;"""

    new_fb_update = """        g_sys_feedback.strain1[i] = g_BendNodes[i].Strain1;
        g_sys_feedback.strain2[i] = g_BendNodes[i].Strain2;
        g_sys_feedback.stage[i] = g_BendNodes[i].Stage;
        g_sys_feedback.cur_mid_p[i] = (int16_t)(g_BendNodes[i].MidAngle * 100.0f);"""

    if old_fb_update in free_c and "g_sys_feedback.stage[i]" not in free_c:
        free_c = free_c.replace(old_fb_update, new_fb_update)
        print("  [OK] Patched g_sys_feedback stage and cur_mid_p in app_freertos.c")

    with open(free_path, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(free_c)

    print("Finished patching low_master.\n")

if __name__ == "__main__":
    patch_master()
