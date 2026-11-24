import sys

files = [
    r'low_finger_bend_1/Core/Src/tmc_contrl.c',
    r'low_finger_bend_2/Core/Src/tmc_contrl.c',
    r'low_finger_bend_3/Core/Src/tmc_contrl.c'
]

# We want to replace the streaming block inside `if (abs_target_change > 0.02f)`
# Original:
#   if (dt_cmd <= 250U && abs_target_change < 15.00f) {
#       ...
#   } else {
#       TMC_OuterLoop_Plan(g_hall_angle_deg, target_copy);
#   }
# New:
#   Direct S-curve planning on every target change, with smooth handoff:
#   float plan_from = sc->is_planning ? sc->current_ref_pos : g_hall_angle_deg;
#   TMC_OuterLoop_Plan(plan_from, target_copy);

old_block_part = b'''                    // \xe5\x88\xa4\xe6\x96\xad\xe6\x98\xaf\xe5\x90\xa6\xe4\xb8\xba\xe4\xb8\x8a\xe4\xbd\x8d\xe6\x9c\xba\xe9\xab\x98\xe9\xa2\x91\xe5\xaf\x86\xe9\x9b\x86\xe6\xb5\x81\xe5\xbc\x8f\xe6\x8f\x92\xe8\xa1\xa5 (\xe9\x97\xb4\xe9\x9a\x94 <= 70ms \xe4\xb8\x94\xe5\x8d\x95\xe6\xad\xa5\xe4\xbd\x8d\xe7\xa7\xbb < 5.0\xc2\xb0\xef\xbc\x8c\xe8\xa6\x86\xe7\x9b\x96 120\xc2\xb0/s @ 40Hz \xe7\xba\xa6 3.0\xc2\xb0 \xe6\xad\xa5\xe9\x95\xbf\xe5\xb9\xb6\xe5\xae\xb9\xe5\xbf\x8d Windows \xe8\xb0\x83\xe5\xba\xa6\xe6\x8a\x96\xe5\x8a\xa8)\r\n                    if (dt_cmd <= 250U && abs_target_change < 15.00f) {'''

for fpath in files:
    with open(fpath, 'rb') as f:
        content = f.read()

    # Find the target block
    # Start: if (abs_target_change > 0.02f) {
    # We locate `if (abs_target_change > 0.02f) {`
    idx_target = content.find(b'if (abs_target_change > 0.02f) {')
    if idx_target == -1:
        print(f"ERROR: not found in {fpath}")
        continue
    
    # Next find: `s_user_target_deg = target_copy;`
    idx_end = content.find(b's_user_target_deg = target_copy;', idx_target)
    if idx_end == -1:
        print(f"ERROR: end not found in {fpath}")
        continue

    # Construct clean new target handling block:
    # 1. Deadband check
    # 2. Smooth S-curve plan directly from current ref pos (if moving) or actual angle (if stopped)
    new_code = (
        b'if (abs_target_change > 0.02f) {\r\n'
        b'                    QuinticScurve_t *sc = &g_outer_ctrl.scurve;\r\n'
        b'                    /* \xe8\x8b\xa5\xe5\xb7\xb2\xe5\x9c\xa8\xe6\xad\xbb\xe5\x8c\xba\xe4\xb8\x94\xe6\x96\xb0\xe7\x9b\xae\xe6\xa0\x87\xe4\xb9\x9f\xe5\x9c\xa8\xe6\xad\xbb\xe5\x8c\xba\xe5\x86\x85\xef\xbc\x8c\xe4\xbb\x85\xe6\x9b\xb4\xe6\x96\xb0\xe7\x9b\xae\xe6\xa0\x87\xe5\x80\xbc\xe4\xb8\x8d\xe6\x89\x93\xe6\x96\xad\xe9\x9d\x99\xe6\xad\xa2 */\r\n'
        b'                    if (s_in_deadband && abs_diff_to_actual <= g_outer_ctrl.deadband_enter) {\r\n'
        b'                        sc->current_ref_pos = target_copy;\r\n'
        b'                        sc->target_pos      = target_copy;\r\n'
        b'                        sc->current_ref_vel = 0.0f;\r\n'
        b'                        sc->is_planning     = false;\r\n'
        b'                        s_user_target_deg   = target_copy;\r\n'
        b'                        s_target_update_tick = now;\r\n'
        b'                        break;\r\n'
        b'                    }\r\n'
        b'                    /* CAD \xe6\xa8\xa1\xe5\x9e\x8b\xe7\x9b\xb4\xe9\x80\x9a\xe4\xb8\x8b\xe5\x8f\x91\xef\xbc\x9a\xe5\xba\x95\xe5\xb1\x82\xe4\xba\x94\xe6\xac\xa1\xe5\xa4\x9a\xe9\xa1\xb9\xe5\xbc\x8f S \xe6\x9b\xb2\xe7\xba\xbf\xe7\x9b\xb4\xe6\x8e\xa5\xe9\x97\xad\xe7\x8e\xaf\xe8\xa7\x84\xe5\x88\x92\xe8\xb7\x9f\xe8\xb8\xaa */\r\n'
        b'                    float plan_start = sc->is_planning ? sc->current_ref_pos : g_hall_angle_deg;\r\n'
        b'                    TMC_OuterLoop_Plan(plan_start, target_copy);\r\n'
        b'                    '
    )

    new_content = content[:idx_target] + new_code + content[idx_end:]
    with open(fpath, 'wb') as f:
        f.write(new_content)
    print(f"Patched S-curve direct tracking in {fpath}")

