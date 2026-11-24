import sys

def patch_file(fpath):
    with open(fpath, 'rb') as f:
        data = f.read()

    # 1. Update deadband thresholds
    data = data.replace(b'deadband_enter   = 3.0f;', b'deadband_enter   = 0.8f;')
    data = data.replace(b'deadband_exit    = 5.0f;', b'deadband_exit    = 1.5f;')
    data = data.replace(b'deadband_deg     = 3.0f;', b'deadband_deg     = 0.8f;')

    # 2. Position mode limit: [-5.0f, 145.0f]
    old_lim = b'if (target_copy < -35.0f || target_copy > 75.0f)'
    new_lim = b'if (target_copy < -5.0f || target_copy > 145.0f)'
    data = data.replace(old_lim, new_lim)

    # 3. Streaming threshold dt_cmd <= 250U && abs_target_change < 15.00f
    old_stream = b'if (dt_cmd <= 150U && abs_target_change < 8.00f)'
    new_stream = b'if (dt_cmd <= 250U && abs_target_change < 15.00f)'
    data = data.replace(old_stream, new_stream)

    # 4. In TMC_OuterLoop_Process, remove stage 2 transitions
    # Disable stage 2 transition by making condition impossible or skipping stage 2
    # Find: if (g_finger_stage == FINGER_STAGE_BASE) {
    # Replace with: if (0) { // Disabled stage 2 transition, pure CAD full range tracking
    old_stage_trans = b'if (g_finger_stage == FINGER_STAGE_BASE) {'
    new_stage_trans = b'if (0) { /* Disabled stage 2 transition */'
    data = data.replace(old_stage_trans, new_stage_trans)

    # Find: if (g_finger_stage == FINGER_STAGE_MID) {
    # Replace with: if (0) { /* Disabled stage 2 mid curl execution */
    old_stage_mid = b'if (g_finger_stage == FINGER_STAGE_MID) {'
    new_stage_mid = b'if (0) { /* Disabled stage 2 mid curl execution */'
    data = data.replace(old_stage_mid, new_stage_mid)

    with open(fpath, 'wb') as f:
        f.write(data)
    print('Successfully patched', fpath)

patch_file(r'low_finger_bend_1/Core/Src/tmc_contrl.c')
patch_file(r'low_finger_bend_2/Core/Src/tmc_contrl.c')
patch_file(r'low_finger_bend_3/Core/Src/tmc_contrl.c')
