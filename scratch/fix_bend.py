import os

def fix_bend(node_dir):
    c_path = os.path.join(node_dir, "Core", "Src", "tmc_contrl.c")
    with open(c_path, "r", encoding="utf-8") as f:
        c = f.read()

    # 1. ensure #include <stdlib.h>
    if "#include <stdlib.h>" not in c:
        c = c.replace('#include "tmc_contrl.h"', '#include "tmc_contrl.h"\n#include <stdlib.h>')

    # 2. fix tmc6460_readField call: tmc6460_readField(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_ACTUAL_FIELD, &current_motor_pos)
    old_call = "tmc6460_readField(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_ACTUAL_FIELD, &current_motor_pos);"
    new_call = "tmc6460_readField(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_ACTUAL_FIELD, (uint32_t *)&current_motor_pos);"
    if old_call in c:
        c = c.replace(old_call, new_call)

    # 3. replace labs(pulse_err) with (pulse_err < 0 ? -pulse_err : pulse_err)
    c = c.replace("labs(pulse_err)", "(pulse_err < 0 ? -pulse_err : pulse_err)")

    with open(c_path, "w", encoding="utf-8", newline="\r\n") as f:
        f.write(c)
    print(f"Fixed {c_path}")

for d in ["low_finger_bend_1", "low_finger_bend_2", "low_finger_bend_3"]:
    fix_bend(d)
