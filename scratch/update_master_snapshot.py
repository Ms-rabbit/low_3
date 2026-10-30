import os

h_path = os.path.join("low_master", "Core", "Inc", "protocol.h")
with open(h_path, "r", encoding="utf-8") as f:
    h = f.read().replace("\r\n", "\n")

old_snapshot = """    uint8_t  ctrl_mode;     /* CTRL_MODE_POSITION / CTRL_MODE_COMPLIANT */
    int16_t  target_val[5]; /* 目标值（可能是角度0.01°或力矩mA，具体由控制模式/应用决定） */
} Cmd_Snapshot_t;"""

new_snapshot = """    uint8_t  ctrl_mode;     /* CTRL_MODE_POSITION / CTRL_MODE_COMPLIANT */
    int16_t  target_val[5]; /* 目标值（可能是角度0.01°或力矩mA，具体由控制模式/应用决定） */
    int16_t  target_mid[3]; /* 3个弯曲手指的第二阶段 (指中蜷缩) 目标角度 (单位: 0.01°) */
} Cmd_Snapshot_t;"""

if old_snapshot in h:
    h = h.replace(old_snapshot, new_snapshot)
    with open(h_path, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(h)
    print("Updated protocol.h Cmd_Snapshot_t")

c_path = os.path.join("low_master", "Core", "Src", "protocol.c")
with open(c_path, "r", encoding="utf-8") as f:
    c = f.read().replace("\r\n", "\n")

old_assign = """                    if (g_joint_enable[i]) {
                        g_cmd_buf[write_idx].target_val[i] = targets[i];
                    } else {
                        g_cmd_buf[write_idx].target_val[i] = g_fb_buf[g_fb_read_idx].cur_p[i];
                    }
                }"""

new_assign = """                    if (g_joint_enable[i]) {
                        g_cmd_buf[write_idx].target_val[i] = targets[i];
                    } else {
                        g_cmd_buf[write_idx].target_val[i] = g_fb_buf[g_fb_read_idx].cur_p[i];
                    }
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

if old_assign in c:
    c = c.replace(old_assign, new_assign)
    with open(c_path, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(c)
    print("Updated protocol.c target_mid assignment")
