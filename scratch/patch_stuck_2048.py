import os

bend_dirs = [
    r'd:\吴湘芮\灵巧手\低自由度灵巧手三指五自由度\低自由度灵巧手各模块\low_3\low_finger_bend_1',
    r'd:\吴湘芮\灵巧手\低自由度灵巧手三指五自由度\低自由度灵巧手各模块\low_3\low_finger_bend_2',
    r'd:\吴湘芮\灵巧手\低自由度灵巧手三指五自由度\低自由度灵巧手各模块\low_3\low_finger_bend_3',
]

for bdir in bend_dirs:
    # 1. Patch strains.h
    h_path = os.path.join(bdir, 'Core', 'Inc', 'strains.h')
    with open(h_path, 'r', encoding='utf-8') as f:
        hc = f.read()

    t_h = '''    uint16_t stuck_extreme_cnt;   // 极值卡死计数器 (用于断路/断线防抖)
    uint16_t saturate_cnt;        // 信号饱和计数器 (用于饱和防抖)'''

    r_h = '''    uint16_t stuck_extreme_cnt;   // 极值卡死计数器 (用于断路/断线防抖)
    uint16_t saturate_cnt;        // 信号饱和计数器 (用于饱和防抖)
    uint16_t stuck_mid_cnt;       // 2048 中轨死锁计数器 (用于断线假平衡防抖)'''

    if t_h in hc:
        hc = hc.replace(t_h, r_h, 1)
        with open(h_path, 'w', encoding='utf-8', newline='') as f:
            f.write(hc)
        print(f'Patched strains.h in {bdir}')
    else:
        print(f'strains.h already patched or target not found in {bdir}')

    # 2. Patch strains.c
    c_path = os.path.join(bdir, 'Core', 'Src', 'strains.c')
    with open(c_path, 'r', encoding='utf-8') as f:
        cc = f.read()

    # (a) Strains_Init
    t_init = '''    hs->fault_status = STRAIN_FAULT_NONE;
    hs->stuck_extreme_cnt = 0;
    hs->saturate_cnt = 0;'''
    r_init = '''    hs->fault_status = STRAIN_FAULT_NONE;
    hs->stuck_extreme_cnt = 0;
    hs->saturate_cnt = 0;
    hs->stuck_mid_cnt = 0;'''

    if t_init in cc:
        cc = cc.replace(t_init, r_init, 1)
        print(f'Patched Strains_Init in {bdir}')

    # (b) Threshold definitions
    t_th = '''#define STRAIN_FAULT_DEBOUNCE_CNT   15U     /* 连续 15 次 (15ms) 异常判定故障，消除瞬态尖峰 */'''
    r_th = '''#define STRAIN_FAULT_DEBOUNCE_CNT   15U     /* 连续 15 次 (15ms) 异常判定故障，消除瞬态尖峰 */
#define STRAIN_MID_DEBOUNCE_CNT     50U     /* 连续 50 次 (50ms) 卡死在 2048 判定断线假平衡故障 */'''

    if t_th in cc:
        cc = cc.replace(t_th, r_th, 1)
        print(f'Patched threshold in {bdir}')

    # (c) Strains_CheckFaults
    t_chk = '''    /* 1. 断路 / 开路 / 短路检测 (运放饱和轨边界检测，带防抖与自愈恢复) */
    if (adc_val <= STRAIN_ADC_OPEN_LOW_TH || adc_val >= STRAIN_ADC_OPEN_HIGH_TH) {
        if (hs->stuck_extreme_cnt < 255U) hs->stuck_extreme_cnt++;
        if (hs->stuck_extreme_cnt >= STRAIN_FAULT_DEBOUNCE_CNT) {
            current_fault |= STRAIN_FAULT_OPEN_CIRCUIT;
        }
    } else {
        if (hs->stuck_extreme_cnt > 0) hs->stuck_extreme_cnt--;
    }

    /* 2. 信号受力满量程溢出饱和检测 (带防抖与自愈恢复) */'''

    r_chk = '''    /* 1. 断路 / 开路 / 短路检测 (运放饱和轨边界检测，带防抖与自愈恢复) */
    if (adc_val <= STRAIN_ADC_OPEN_LOW_TH || adc_val >= STRAIN_ADC_OPEN_HIGH_TH) {
        if (hs->stuck_extreme_cnt < 255U) hs->stuck_extreme_cnt++;
        if (hs->stuck_extreme_cnt >= STRAIN_FAULT_DEBOUNCE_CNT) {
            current_fault |= STRAIN_FAULT_OPEN_CIRCUIT;
        }
    } else {
        if (hs->stuck_extreme_cnt > 0) hs->stuck_extreme_cnt--;
    }

    /* 2. 中轨 2048 死锁断线检测：
     * 正常物理应变片具有固有热噪声(σ≈5 counts)，绝不可能长时间完全静止死锁在 2048；
     * 当应变片断线时，运放输入开路虚浮或假平衡在 2048，连续 50ms 死锁判定为断线 */
    if (adc_val >= 2047U && adc_val <= 2049U) {
        if (hs->stuck_mid_cnt < 255U) hs->stuck_mid_cnt++;
        if (hs->stuck_mid_cnt >= STRAIN_MID_DEBOUNCE_CNT) {
            current_fault |= STRAIN_FAULT_OPEN_CIRCUIT;
        }
    } else {
        if (hs->stuck_mid_cnt > 0) hs->stuck_mid_cnt--;
    }

    /* 3. 信号受力满量程溢出饱和检测 (带防抖与自愈恢复) */'''

    if t_chk in cc:
        cc = cc.replace(t_chk, r_chk, 1)
        print(f'Patched Strains_CheckFaults in {bdir}')

    # (d) S1 in Strains_Hardware_Calibrate
    t_s1 = '''    /* 1. 自适应测试极性: 分别设置 DAC=1000 与 DAC=3000 并观察 ADC 响应 */
    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 1000);
    HAL_Delay(30);
    uint16_t adc1_v1 = strain1_val;

    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 3000);
    HAL_Delay(30);
    uint16_t adc1_v2 = strain1_val;'''

    r_s1 = '''    /* 1. 自适应测试极性与连通性: 分别设置 DAC=1000 与 DAC=3000 并观察 ADC 响应 */
    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 1000);
    HAL_Delay(30);
    uint16_t adc1_v1 = strain1_val;

    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 3000);
    HAL_Delay(30);
    uint16_t adc1_v2 = strain1_val;

    int16_t adc1_diff = (int16_t)adc1_v2 - (int16_t)adc1_v1;
    if (adc1_diff < 0) adc1_diff = -adc1_diff;

    if (adc1_diff < 15 && (adc1_v1 <= STRAIN_ADC_OPEN_LOW_TH || adc1_v1 >= STRAIN_ADC_OPEN_HIGH_TH ||
                           (adc1_v1 >= 2000 && adc1_v1 <= 2096)))
    {
        /* S1 断路/开路/未接入物理应变片/2048虚假平衡：标记断路故障 */
        hstrains1.fault_status |= (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL);
        hstrains1.stuck_extreme_cnt = STRAIN_FAULT_DEBOUNCE_CNT;
        hstrains1.stuck_mid_cnt = STRAIN_MID_DEBOUNCE_CNT;
        g_strain_fault_status |= (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL);
        g_strain_fault_just_triggered = 1U;
    }'''

    if t_s1 in cc:
        cc = cc.replace(t_s1, r_s1, 1)
        print(f'Patched S1 calibrate in {bdir}')

    # (e) S2 in Strains_Hardware_Calibrate
    t_s2 = '''    if (adc2_diff < 15 && (adc2_v1 <= STRAIN_ADC_OPEN_LOW_TH || adc2_v1 >= STRAIN_ADC_OPEN_HIGH_TH))
    {
        /* S2 断路/开路/未接入物理应变片：标记断路故障 */
        hstrains2_connected = 0;
        hstrains2.fault_status = (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL);
        hstrains2.stuck_extreme_cnt = STRAIN_FAULT_DEBOUNCE_CNT;
        g_strain_fault_status |= ((STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL) << 4);
        g_strain_fault_just_triggered = 1U;
        dac2_value = dac1_value;
        hstrains2.zero_offset = 0.0f;
    }'''

    r_s2 = '''    if (adc2_diff < 15 && (adc2_v1 <= STRAIN_ADC_OPEN_LOW_TH || adc2_v1 >= STRAIN_ADC_OPEN_HIGH_TH ||
                           (adc2_v1 >= 2000 && adc2_v1 <= 2096)))
    {
        /* S2 断路/开路/未接入物理应变片/2048虚假平衡：标记断路故障 */
        hstrains2_connected = 0;
        hstrains2.fault_status = (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL);
        hstrains2.stuck_extreme_cnt = STRAIN_FAULT_DEBOUNCE_CNT;
        hstrains2.stuck_mid_cnt = STRAIN_MID_DEBOUNCE_CNT;
        g_strain_fault_status |= ((STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL) << 4);
        g_strain_fault_just_triggered = 1U;
        dac2_value = dac1_value;
        hstrains2.zero_offset = 2048.0f;
    }'''

    if t_s2 in cc:
        cc = cc.replace(t_s2, r_s2, 1)
        print(f'Patched S2 calibrate in {bdir}')

    with open(c_path, 'w', encoding='utf-8', newline='') as f:
        f.write(cc)
    print(f'Saved strains.c in {bdir}')
