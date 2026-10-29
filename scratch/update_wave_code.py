import os
import re

def update_file(path, replacements):
    with open(path, 'r', encoding='utf-8') as f:
        content = f.read()
    
    # Normalize to CRLF internally for matching
    content = content.replace('\r\n', '\n')
    
    for target, repl in replacements:
        target_norm = target.replace('\r\n', '\n')
        repl_norm = repl.replace('\r\n', '\n')
        if target_norm not in content:
            t_sub = target[:80]
            print(f"[ERROR] Target not found in {path}: {t_sub}...")
            return False
        content = content.replace(target_norm, repl_norm, 1)
        
    # Re-apply CRLF
    content = content.replace('\n', '\r\n')
    with open(path, 'w', encoding='utf-8', newline='') as f:
        f.write(content)
    print(f"[OK] Updated {path}")
    return True

# 1. Update hall.c for wave_4 and wave_5
for wave_dir in ['low_finger_wave_4', 'low_finger_wave_5']:
    hall_path = os.path.join(wave_dir, 'Core', 'Src', 'hall.c')
    hall_replacements = [
        (
            '#include "hall.h"\n#include "motor.h"',
            '#include "hall.h"\n#include "motor.h"\n#include "temperature.h"'
        ),
        (
            'uint64_t double_word = (uint64_t)value;\n\t\tuint16_t kp_val = (uint16_t)(pos_pid.Kp * 100.0f);\n\t\tdouble_word |= ((uint64_t)kp_val << 16);\n\t\tHAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, FLASH_USER_START_ADDR, double_word);',
            'uint64_t double_word = (uint64_t)value;\n\t\tuint16_t kp_val = (uint16_t)(pos_pid.Kp * 100.0f);\n\t\tuint16_t q_val = (uint16_t)(tune_q * 1000.0f);\n\t\tuint16_t r_val = (uint16_t)(tune_r * 100.0f);\n\t\tdouble_word |= ((uint64_t)kp_val << 16) | ((uint64_t)q_val << 32) | ((uint64_t)r_val << 48);\n\t\tHAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, FLASH_USER_START_ADDR, double_word);'
        ),
        (
            '        uint16_t kp_val = (uint16_t)((data >> 16) & 0xFFFFU);\n        if (kp_val != 0xFFFFU && kp_val > 0) {\n            pos_pid.Kp = (float)kp_val / 100.0f;\n        }\n    } else {',
            '        uint16_t kp_val = (uint16_t)((data >> 16) & 0xFFFFU);\n        if (kp_val != 0xFFFFU && kp_val > 0) {\n            pos_pid.Kp = (float)kp_val / 100.0f;\n        }\n        uint16_t q_val = (uint16_t)((data >> 32) & 0xFFFFU);\n        if (q_val != 0xFFFFU && q_val > 0) {\n            tune_q = (float)q_val / 1000.0f;\n        }\n        uint16_t r_val = (uint16_t)((data >> 48) & 0xFFFFU);\n        if (r_val != 0xFFFFU && r_val > 0) {\n            tune_r = (float)r_val / 100.0f;\n        }\n    } else {'
        )
    ]
    update_file(hall_path, hall_replacements)

# 2. Update can_app.c for wave_4 and wave_5
for wave_dir in ['low_finger_wave_4', 'low_finger_wave_5']:
    can_path = os.path.join(wave_dir, 'Core', 'Src', 'can_app.c')
    can_replacements = [
        (
            '#include "can_app.h"\n#include "motor.h"\n#include "hall.h"\n#include <string.h>',
            '#include "can_app.h"\n#include "motor.h"\n#include "hall.h"\n#include "temperature.h"\n#include <string.h>'
        ),
        (
            'extern uint16_t temperature; // 从 main.c 获取的 ADC 变量',
            '/* 引入温敏电阻与卡尔曼滤波接口 */'
        ),
        (
            '    // 上电初始化完成后主动向主控推送一次本节点的硬件 UID、固件版本与真实零偏\n    CAN_Send_Version_Report();\n}',
            '    // 初始化温度 TinyEKF 滤波器\n    Temperature_Init();\n\n    // 上电初始化完成后主动向主控推送一次本节点的硬件 UID、固件版本与真实零偏\n    CAN_Send_Version_Report();\n}'
        ),
        (
            '    // 2. 反馈温敏电阻 ADC 值 (2 字节)\n    TxData[2] = (temperature >> 8) & 0xFF;\n    TxData[3] = temperature & 0xFF;',
            '    // 2. 反馈温敏电阻 ADC 经过 TinyEKF 滤波后的数值 (2 字节, 大端模式)\n    uint16_t temp_val = (uint16_t)Temperature_GetFiltered();\n    TxData[2] = (temp_val >> 8) & 0xFF;\n    TxData[3] = temp_val & 0xFF;'
        ),
        (
            'void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)\n{\n    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)\n    {\n        FDCAN_RxHeaderTypeDef RxHeader;\n        uint8_t RxData[8];\n\n        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)\n        {\n            if (RxHeader.IdType == FDCAN_STANDARD_ID)',
            'void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)\n{\n    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)\n    {\n        FDCAN_RxHeaderTypeDef RxHeader;\n        static uint8_t RxData[64];\n\n        while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0)\n        {\n            if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)\n            {\n                if (RxHeader.IdType == FDCAN_STANDARD_ID)'
        ),
        (
            '                        if (param_id == (0x40 + (CAN_DEVICE_ID - 1))) {\n                            hall_offset = (uint16_t)val;\n                        } else if (param_id == 0x25) {\n                            pos_pid.Kp = (float)val / 100.0f;\n                        }',
            '                        if (param_id == (0x40 + (CAN_DEVICE_ID - 1))) {\n                            hall_offset = (uint16_t)val;\n                        } else if (param_id == 0x25) {\n                            pos_pid.Kp = (float)val / 100.0f;\n                        } else if (param_id == 0x53) {\n                            tune_q = (float)val / 1000.0f;\n                        } else if (param_id == 0x54) {\n                            tune_r = (float)val / 100.0f;\n                        }'
        ),
        (
            '                    else if (subcmd == 0x03 || subcmd == 0x04) /* SUBCMD_SAVE_FLASH */\n                    {\n                        Write_Flash_Raw(hall_offset);\n                        CAN_Send_Version_Report();\n                    }\n                }\n                // ========== 4. 处理主控下发的故障码/错误码查询请求 ==========',
            '                    else if (subcmd == 0x03 || subcmd == 0x04) /* SUBCMD_SAVE_FLASH */\n                    {\n                        Write_Flash_Raw(hall_offset);\n                        CAN_Send_Version_Report();\n                    }\n                }\n                // ========== 4. 处理主控下发的故障码/错误码查询请求 =========='
        ),
        (
            '                else if (((RxHeader.Identifier >> 7) & 0x07U) == 5U)\n                {\n                    if (g_hall_fault_status != HALL_FAULT_NONE) {\n                        CAN_Send_Error_Code(0x0401U, 2U, g_hall_fault_status);\n                    } else if (g_hall_zero_offset_fault != 0U) {\n                        CAN_Send_Error_Code(0x0105U, 1U, HALL_FAULT_ZERO_OFFSET);\n                    } else {\n                        CAN_Send_Error_Code(0x0000U, 0U, 0U);\n                    }\n                }\n            }\n        }\n    }\n}',
            '                else if (((RxHeader.Identifier >> 7) & 0x07U) == 5U)\n                {\n                    if (g_hall_fault_status != HALL_FAULT_NONE) {\n                        CAN_Send_Error_Code(0x0401U, 2U, g_hall_fault_status);\n                    } else if (g_hall_zero_offset_fault != 0U) {\n                        CAN_Send_Error_Code(0x0105U, 1U, HALL_FAULT_ZERO_OFFSET);\n                    } else {\n                        CAN_Send_Error_Code(0x0000U, 0U, 0U);\n                    }\n                }\n            }\n        }\n        }\n    }\n}'
        ),
        (
            '    TxData[7] = (uint8_t)(temperature & 0xFFU);',
            '    TxData[7] = (uint8_t)((uint16_t)Temperature_GetFiltered() & 0xFFU);'
        )
    ]
    update_file(can_path, can_replacements)

# 3. Update main.c for wave_4 and wave_5
for wave_dir in ['low_finger_wave_4', 'low_finger_wave_5']:
    main_path = os.path.join(wave_dir, 'Core', 'Src', 'main.c')
    main_replacements = [
        (
            '#include "tim.h"',
            '#include "tim.h"\n#include "temperature.h"'
        ),
        (
            'uint16_t temperature;',
            'volatile uint16_t adc2_buf[1] = {0};'
        ),
        (
            'HAL_ADC_Start_DMA(&hadc2, (uint32_t*)&temperature, 1);',
            'HAL_ADC_Start_DMA(&hadc2, (uint32_t*)adc2_buf, 1);'
        ),
        (
            '          hall_angle = hall_read_angle();',
            '          hall_angle = hall_read_angle();\n          Temperature_Update(adc2_buf[0]);'
        )
    ]
    update_file(main_path, main_replacements)

# 4. Update uvprojx for wave_4 and wave_5 to include temperature.c
temp_file_xml = '''            <File>
              <FileName>temperature.c</FileName>
              <FileType>1</FileType>
              <FilePath>../Core/Src/temperature.c</FilePath>
            </File>
            <File>
              <FileName>hall.c</FileName>'''

for wave_dir in ['low_finger_wave_4', 'low_finger_wave_5']:
    proj_path = os.path.join(wave_dir, 'MDK-ARM', 'low_finger_wave.uvprojx')
    with open(proj_path, 'r', encoding='utf-8') as f:
        proj_content = f.read()
    if 'temperature.c' not in proj_content:
        proj_content = proj_content.replace('<File>\n              <FileName>hall.c</FileName>', temp_file_xml)
        with open(proj_path, 'w', encoding='utf-8', newline='') as f:
            f.write(proj_content)
        print(f"[OK] Added temperature.c to {proj_path}")
    else:
        print(f"[SKIP] temperature.c already in {proj_path}")

print("Batch update completed.")
