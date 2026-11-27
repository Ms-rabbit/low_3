import sys
import os

files = [
    r'low_finger_bend_1/Core/Src/tmc_contrl.c',
    r'low_finger_bend_2/Core/Src/tmc_contrl.c',
    r'low_finger_bend_3/Core/Src/tmc_contrl.c'
]

old_pattern = """        if (g_finger_stage == FINGER_STAGE_BASE) {
            if (s_user_target_deg < -40.0f && (actual_joint_deg <= -36.0f || fabsf(s_filtered_joint_vel) < 3.0f)) {
                if (++s_slope_stall_cnt >= 6) {"""

new_pattern = """        if (g_finger_stage == FINGER_STAGE_BASE) {
            /* 严格防误切：必须实际角度已到达底座平台附近 (<= -37.5°) 且速度减缓贴平，才切入第二阶段 */
            if (s_user_target_deg < -40.0f && actual_joint_deg <= -37.5f && fabsf(s_filtered_joint_vel) < 6.0f) {
                if (++s_slope_stall_cnt >= 4) {"""

for f in files:
    with open(f, 'rb') as fp:
        c = fp.read().decode('utf-8')
    # normalize crlf
    c_norm = c.replace('\r\n', '\n')
    old_norm = old_pattern.replace('\r\n', '\n')
    new_norm = new_pattern.replace('\r\n', '\n')
    if old_norm in c_norm:
        c_norm = c_norm.replace(old_norm, new_norm)
        # restore CRLF
        c_out = c_norm.replace('\n', '\r\n')
        with open(f, 'wb') as fp:
            fp.write(c_out.encode('utf-8'))
        print('Updated:', f)
    else:
        print('Pattern not found in:', f)
