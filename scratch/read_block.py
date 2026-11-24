with open(r'low_finger_bend_1\Core\Src\tmc_contrl.c', 'rb') as f:
    lines = f.readlines()

for i, l in enumerate(lines):
    if b'abs_target_change > 0.02f' in l:
        for j in range(i-2, i+60):
            print(f"{j+1}: {repr(lines[j])}")
        break
