import os

def patch_bend(node_dir):
    print(f"Patching {node_dir}...")
    
    # 1. Patch tmc_contrl.h
    h_path = os.path.join(node_dir, "Core", "Inc", "tmc_contrl.h")
    with open(h_path, "r", encoding="utf-8") as f:
        h_code = f.read()

    if "FINGER_STAGE_BASE" not in h_code:
        target_h = "void TMC_Control_Init(void);\n\ntypedef enum {\n    MOTOR_MODE_NONE = 0,\n    MOTOR_MODE_STOP,\n    MOTOR_MODE_CURRENT,\n    MOTOR_MODE_TORQUE,\n    MOTOR_MODE_VELOCITY,\n    MOTOR_MODE_POSITION,\n    MOTOR_MODE_ZEROING\n} MotorControlMode_t;"
        replace_h = """void TMC_Control_Init(void);

typedef enum {
    MOTOR_MODE_NONE = 0,
    MOTOR_MODE_STOP,
    MOTOR_MODE_CURRENT,
    MOTOR_MODE_TORQUE,
    MOTOR_MODE_VELOCITY,
    MOTOR_MODE_POSITION,
    MOTOR_MODE_ZEROING
} MotorControlMode_t;

/* 双阶段弯曲控制状态机 */
typedef enum {
    FINGER_STAGE_BASE = 0,    // 第一阶段：基节弯曲 (磁编码器全闭环控制)
    FINGER_STAGE_MID  = 1     // 第二阶段：指中蜷缩 (电机脉冲增量闭环控制)
} FingerControlStage_t;

extern volatile FingerControlStage_t g_finger_stage;
extern volatile float g_mid_target_deg;
extern volatile float g_mid_actual_deg;
extern volatile int32_t g_motor_stage2_zero;
extern volatile float g_base_lock_deg;

void TMC_Set_DualStage_Target(float base_deg, float mid_deg);"""
        
        # normalized replace
        h_code_norm = h_code.replace("\r\n", "\n")
        if target_h in h_code_norm:
            h_code_norm = h_code_norm.replace(target_h, replace_h)
            with open(h_path, "w", encoding="utf-8", newline="\r\n") as f:
                f.write(h_code_norm)
            print(f"  [OK] Patched {h_path}")
        else:
            print(f"  [SKIP/ERR] target_h not found in {h_path}")

    # 2. Patch tmc_contrl.c
    c_path = os.path.join(node_dir, "Core", "Src", "tmc_contrl.c")
    with open(c_path, "r", encoding="utf-8") as f:
        c_code = f.read()

    c_norm = c_code.replace("\r\n", "\n")

    # A. Patch MotorCmd_t and stage variables
    target_cmd = "typedef struct {\n    MotorControlMode_t mode;\n    float target_val;\n} MotorCmd_t;"
    replace_cmd = """typedef struct {
    MotorControlMode_t mode;
    float target_val;
    float target_mid_val;
} MotorCmd_t;

// ============================================================================
// 双阶段控制全局状态与动态斜率解算变量
// ============================================================================
volatile FingerControlStage_t g_finger_stage = FINGER_STAGE_BASE;
volatile float g_mid_target_deg = 0.0f;       // 用户指中蜷缩目标角度 (°)
volatile float g_mid_actual_deg = 0.0f;       // 当前解算出的指中实际蜷缩角度 (°)
volatile int32_t g_motor_stage2_zero = 0;     // 进入第2阶段瞬间记录的电机绝对脉冲基准零点
volatile float g_base_lock_deg = 0.0f;        // 锁死的基节角度 (°)
static float s_mid_target_deg = 0.0f;         // 内部接收的最新指中目标
static uint8_t s_slope_stall_cnt = 0;         // 动态斜率停滞确认计数
static int8_t  s_curl_direction = 1;          // 动态识别出的蜷缩方向 (+1 或 -1)

#define PULSES_PER_JOINT_DEG 206461.0f
#define MID_FINGER_MAX_DEG   60.0f"""

    if target_cmd in c_norm and "g_finger_stage" not in c_norm:
        c_norm = c_norm.replace(target_cmd, replace_cmd)
        print("  [OK] Patched MotorCmd_t and global stage vars")

    # B. Patch TMC_OuterLoop_Init to reset stage variables
    target_init = "    s_user_target_deg    = init_pos;\n    s_applied_target_deg = init_pos;"
    replace_init = """    s_user_target_deg    = init_pos;
    s_applied_target_deg = init_pos;
    g_finger_stage       = FINGER_STAGE_BASE;
    g_mid_target_deg     = 0.0f;
    g_mid_actual_deg     = 0.0f;
    g_motor_stage2_zero  = 0;
    g_base_lock_deg      = init_pos;
    s_mid_target_deg     = 0.0f;
    s_slope_stall_cnt    = 0;
    s_curl_direction     = 1;"""

    if target_init in c_norm and "g_finger_stage       = FINGER_STAGE_BASE;" not in c_norm:
        c_norm = c_norm.replace(target_init, replace_init)
        print("  [OK] Patched TMC_OuterLoop_Init")

    # C. Patch TMC_OuterLoop_Process with slope detection & dual stage logic
    target_proc = """    if (g_outer_ctrl.mode == OUTER_LOOP_MODE_S_CURVE_VELOCITY) {
        if (s_current_mode != MOTOR_MODE_POSITION && s_current_mode != MOTOR_MODE_VELOCITY) {
            return;
        }

        QuinticScurve_t *sc = &g_outer_ctrl.scurve;"""

    replace_proc = """    if (g_outer_ctrl.mode == OUTER_LOOP_MODE_S_CURVE_VELOCITY) {
        if (s_current_mode != MOTOR_MODE_POSITION && s_current_mode != MOTOR_MODE_VELOCITY) {
            return;
        }

        // -------------------------------------------------------------
        // 读取 TMC6460 内部绝对电机脉冲 (用于动态斜率检测与第二阶段解算)
        // -------------------------------------------------------------
        int32_t current_motor_pos = 0;
        tmc6460_readField(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_ACTUAL_FIELD, &current_motor_pos);

        // =============================================================
        // 1. 动态斜率检测与阶段切换逻辑 (第一阶段 -> 第二阶段)
        // =============================================================
        if (g_finger_stage == FINGER_STAGE_BASE) {
            // 防区门限: 实际角度绝对值 > 18°，且角速度接近0，且控制器正试图驱动或上位机有指中需求
            if ((fabsf(actual_joint_deg) > 18.0f) && 
                (fabsf(s_filtered_joint_vel) < 3.0f) && 
                ((fabsf(g_outer_ctrl.current_cmd_vel) > 30.0f) || (g_mid_target_deg > 0.5f)))
            {
                if (++s_slope_stall_cnt >= 8) { // 连续 8 拍 (约 16ms) 确认撞死限位
                    g_finger_stage = FINGER_STAGE_MID;
                    g_motor_stage2_zero = current_motor_pos; // 锁存第二阶段电机脉冲零点基准！
                    g_base_lock_deg = actual_joint_deg;      // 锁死当前基节物理角度
                    s_curl_direction = (actual_joint_deg > 0.0f) ? 1 : -1; // 自适应确定蜷缩方向
                    s_slope_stall_cnt = 0;
                    g_outer_ctrl.integral_err = 0.0f;        // 清除第一阶段位置积分
                }
            } else {
                s_slope_stall_cnt = 0;
            }
        }

        // =============================================================
        // 2. 第二阶段：指中蜷缩执行 (电机脉冲增量闭环)
        // =============================================================
        if (g_finger_stage == FINGER_STAGE_MID) {
            // A. 解算当前指中实际蜷缩角度
            int32_t pulse_offset = (current_motor_pos - g_motor_stage2_zero) * (int32_t)s_curl_direction;
            if (pulse_offset < 0) {
                g_mid_actual_deg = 0.0f;
            } else {
                g_mid_actual_deg = (float)pulse_offset / PULSES_PER_JOINT_DEG;
            }

            // B. 检查是否需要退回第一阶段 (上位机指中目标归零，且基节目标往回拉)
            bool want_retract = false;
            if (g_mid_target_deg <= 0.1f) {
                if (s_curl_direction > 0 && s_user_target_deg < (g_base_lock_deg - 2.0f)) {
                    want_retract = true;
                } else if (s_curl_direction < 0 && s_user_target_deg > (g_base_lock_deg + 2.0f)) {
                    want_retract = true;
                }
            }

            // C. 目标脉冲计算与限幅
            float clamped_mid_target = g_mid_target_deg;
            if (clamped_mid_target > MID_FINGER_MAX_DEG) clamped_mid_target = MID_FINGER_MAX_DEG;
            if (clamped_mid_target < 0.0f) clamped_mid_target = 0.0f;

            int32_t target_delta_pulse = (int32_t)(clamped_mid_target * PULSES_PER_JOINT_DEG) * (int32_t)s_curl_direction;
            int32_t target_motor_pos = g_motor_stage2_zero + target_delta_pulse;
            int32_t pulse_err = target_motor_pos - current_motor_pos;

            // 如果请求回退，并且电机脉冲已经退回到了第二阶段零点附近 (<= 200 pulse)
            if (want_retract && (pulse_offset <= 200)) {
                g_finger_stage = FINGER_STAGE_BASE;
                g_mid_actual_deg = 0.0f;
                // 无缝切回基节闭环，让外环重新规划从当前限位角回退的 S 曲线
                TMC_OuterLoop_Plan(actual_joint_deg, s_user_target_deg);
                return;
            }

            // 第二阶段电机内部速度 P 控制 (稳健平滑推进，限速 400 RPM)
            float motor_rpm_cmd = (float)pulse_err * 0.002f;
            if (motor_rpm_cmd > 400.0f)  motor_rpm_cmd = 400.0f;
            if (motor_rpm_cmd < -400.0f) motor_rpm_cmd = -400.0f;

            // 保持在死区内停止微颤
            if (labs(pulse_err) < 300) {
                motor_rpm_cmd = 0.0f;
            }

            g_outer_ctrl.current_cmd_vel = motor_rpm_cmd;
            int32_t velocity_internal = velocity_RPM_to_internal(motor_rpm_cmd);
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET_FIELD, velocity_internal);
            return;
        }

        // -------------------------------------------------------------
        // 第一阶段：基节 S 曲线 + 磁编码器全闭环 (继续执行原逻辑)
        // -------------------------------------------------------------
        g_mid_actual_deg = 0.0f;

        QuinticScurve_t *sc = &g_outer_ctrl.scurve;"""

    if target_proc in c_norm and "int32_t current_motor_pos = 0;" not in c_norm:
        c_norm = c_norm.replace(target_proc, replace_proc)
        print("  [OK] Patched TMC_OuterLoop_Process dual-stage logic")

    # D. Patch TMC_Set_Motor_Cmd and add TMC_Set_DualStage_Target
    target_cmd_func = """void TMC_Set_Motor_Cmd(MotorControlMode_t mode, float target_val) {
    // 计算下一个写入位置
    uint8_t next_head = (cmd_head + 1) % CMD_QUEUE_SIZE;
    
    // 如果队列满了，强制让读指针也往前挪一位，丢弃最老的数据，避免后续判定为空
    if (next_head == cmd_tail) {
        cmd_tail = (cmd_tail + 1) % CMD_QUEUE_SIZE;
    }
    
    cmd_queue[cmd_head].mode = mode;
    cmd_queue[cmd_head].target_val = target_val;
    
    // 最后更新 head 指针 (单字节写入是原子的)
    cmd_head = next_head;
}"""

    replace_cmd_func = """void TMC_Set_Motor_Cmd(MotorControlMode_t mode, float target_val) {
    uint8_t next_head = (cmd_head + 1) % CMD_QUEUE_SIZE;
    if (next_head == cmd_tail) {
        cmd_tail = (cmd_tail + 1) % CMD_QUEUE_SIZE;
    }
    
    cmd_queue[cmd_head].mode = mode;
    cmd_queue[cmd_head].target_val = target_val;
    cmd_queue[cmd_head].target_mid_val = 0.0f;
    cmd_head = next_head;
}

void TMC_Set_DualStage_Target(float base_deg, float mid_deg) {
    uint8_t next_head = (cmd_head + 1) % CMD_QUEUE_SIZE;
    if (next_head == cmd_tail) {
        cmd_tail = (cmd_tail + 1) % CMD_QUEUE_SIZE;
    }
    
    cmd_queue[cmd_head].mode = MOTOR_MODE_POSITION;
    cmd_queue[cmd_head].target_val = base_deg;
    cmd_queue[cmd_head].target_mid_val = mid_deg;
    cmd_head = next_head;
}"""

    if target_cmd_func in c_norm and "TMC_Set_DualStage_Target" not in c_norm:
        c_norm = c_norm.replace(target_cmd_func, replace_cmd_func)
        print("  [OK] Patched TMC_Set_Motor_Cmd and added TMC_Set_DualStage_Target")

    # E. Patch TMC_Motor_Execute_1ms to copy target_mid_val
    target_exec_copy = "        mode_copy = cmd_queue[cmd_tail].mode;\n        target_copy = cmd_queue[cmd_tail].target_val;"
    replace_exec_copy = """        mode_copy = cmd_queue[cmd_tail].mode;
        target_copy = cmd_queue[cmd_tail].target_val;
        s_mid_target_deg = cmd_queue[cmd_tail].target_mid_val;
        g_mid_target_deg = s_mid_target_deg;"""

    if target_exec_copy in c_norm and "s_mid_target_deg = cmd_queue[cmd_tail].target_mid_val;" not in c_norm:
        c_norm = c_norm.replace(target_exec_copy, replace_exec_copy)
        print("  [OK] Patched TMC_Motor_Execute_1ms copy")

    with open(c_path, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(c_norm)

    # 3. Patch can_app.c
    can_path = os.path.join(node_dir, "Core", "Src", "can_app.c")
    with open(can_path, "r", encoding="utf-8") as f:
        can_code = f.read()
    can_norm = can_code.replace("\r\n", "\n")

    # A. In HAL_FDCAN_RxFifo0Callback, handle dual target
    target_can_pos = """                        // 4. 【位置指令】
                        else if (RxData[2] == 0x0A && RxData[3] == 0x0D) 
                        {
                            uint8_t *p_target = (uint8_t *)&target_value;
                            p_target[0] = RxData[5];
                            p_target[1] = RxData[6];
                            p_target[2] = RxData[7];
                            p_target[3] = RxData[8];
                            // 固件内置弯曲关节软件限位 [-45.0°, +45.0°]，超限拒绝执行运动指令
                            if (target_value >= -45.0f && target_value <= 45.0f) {
                                TMC_Set_Motor_Cmd(MOTOR_MODE_POSITION, target_value);
                            }
                        }"""

    replace_can_pos = """                        // 4. 【位置指令】(支持双阶段目标: 指根 target_value + 指中 mid_target)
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
                            if (target_value >= -45.0f && target_value <= 45.0f) {
                                TMC_Set_DualStage_Target(target_value, mid_target);
                            }
                        }"""

    if target_can_pos in can_norm and "TMC_Set_DualStage_Target" not in can_norm:
        can_norm = can_norm.replace(target_can_pos, replace_can_pos)
        print("  [OK] Patched can_app.c Rx callback")

    # B. In CAN_Send_Motor_State_FB, feedback stage and mid actual angle in unused bytes 22, 23
    target_fb = """    // Bit 1 标识霍尔传感器故障状态 (不改变原有 24 字节报文结构)
    TxData[21] = (g_hall_fault_status != HALL_FAULT_NONE) ? 0x02U : 0x00U;"""

    replace_fb = """    // Bit 1 标识霍尔传感器故障状态
    TxData[21] = (g_hall_fault_status != HALL_FAULT_NONE) ? 0x02U : 0x00U;

    // Byte 22: 当前所处的弯曲阶段 (0: 第一阶段基节, 1: 第二阶段指中蜷缩)
    TxData[22] = (uint8_t)g_finger_stage;
    // Byte 23: 指中当前实际蜷缩角度 (0 ~ 60°, 分辨率 0.5°, 0~120)
    int16_t mid_code = (int16_t)(g_mid_actual_deg * 2.0f + 0.5f);
    TxData[23] = (uint8_t)(mid_code > 255 ? 255 : (mid_code < 0 ? 0 : mid_code));"""

    if target_fb in can_norm and "TxData[22] = (uint8_t)g_finger_stage;" not in can_norm:
        can_norm = can_norm.replace(target_fb, replace_fb)
        print("  [OK] Patched can_app.c feedback")

    with open(can_path, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(can_norm)

    print(f"Finished patching {node_dir}.\n")

if __name__ == "__main__":
    patch_bend("low_finger_bend_1")
    patch_bend("low_finger_bend_2")
    patch_bend("low_finger_bend_3")
