#include "TMC6460.h"
#include "main.h"  
#include "tmc_contrl.h"
extern SPI_HandleTypeDef hspi1; 
// 用于在 Debug 模式下（Live Expressions / Watch 窗口）观察变量值
volatile uint32_t test_tmc6460_chip_id = 0;
volatile int32_t  test_tmc6460_status = 0;
volatile float    debug_tmc_current_angle = 0.0f; // 实时显示当前角度 (度)
// ============================================================================
// 1. 总线类型选择
// ============================================================================
enum TMC6460BusType tmc6460_getBusType(uint16_t icID) {
    // 强制 TMC-API 使用 SPI 总线
    return TMC6460_BUS_SPI; 
}

/*** 从 c-close.c 搬过来的 Parameters **************************************/
#define MOTOR_TYPE   3  // BLDC
#define N_POLE_PAIRS 1
#define MAX_COUNT    1200

// ADC and CSA settings
#define USE_INTERNAL_R_REF 1
#define LS_RES_ON          0  // RES_200_MOHM
#define CSA_GAIN           0  // X1

// Limits
// PID_UQ_UD_LIMITS 是输出电压(占空比)限幅，最大值 32767 代表允许输出 100% 的电源电压。
// 之前是 13107 (约40%)，导致重载时电压上不去。现在放开到最大。
#define PID_UQ_UD_LIMITS   32767

// PID_TORQUE_LIMIT 是电机的相电流限幅 (mA RMS)。
// 之前是 500.1f (约 0.5A)。你可以根据你的电机额定电流把它改大，比如 1000~2000。
#define PID_FLUX_LIMIT     1000.0f // mA RMS (先放到 1A 试试)
#define PID_TORQUE_LIMIT   1000.0f // mA RMS (先放到 1A 试试)

// Current PI settings
#define CURRENT_NORM_P 1  // CUR_P_SHIFT_BY_8
#define CURRENT_NORM_I 1  // CUR_I_SHIFT_BY_8
#define FLUX_P         747
#define FLUX_I         61
#define TORQUE_P       747
#define TORQUE_I       61

// Primary feedback: SPI
#define SPIENC_INVERT_DIRECTION 1
#define SPIENC_CPR              63353
#define PHI_E_OFFSET            6500
#define SPIENC_DATA_MASK        0x001FFFFF
#define SPIENC_SEND_DATA        0x30030000
#define SPIENC_FREQUENCY_CONFIG 29  // 1 MHz
#define SPIENC_BITS             32
#define SPIENC_SWAP_CSN_MOSI    0
#define SPIENC_IDLE_TIME        255
#define SPIENC_BUS_MODE         3  // CPOL=1, CPHA=1

// Motion settings
#define PID_TORQUE_TARGET 50.39277609747657  // mA RMS
#define VELOCITY_SRC 0  // LOOKUP_A
#define POSITION_SRC 1  // LOOKUP_B

// 添加速度环 PI 参数
#define VELOCITY_P       50
#define VELOCITY_I       5
// 设定一个目标速度 (仅做默认参考，实际下发指令指定)
#define PID_VELOCITY_TARGET 200

// 添加位置环 PI 参数 (待实际调节)
#define POSITION_P       5
#define POSITION_I       0

static int32_t current_RMS_mA_to_internal(double rms_mA) {
    static const double mA_SCALING_FACTOR = 27.5944109731;
    return (int32_t)(rms_mA * mA_SCALING_FACTOR);
}

static int32_t velocity_RPM_to_internal(double rpm) {
    static const double RPM_SCALING_FACTOR = 10078.8517819733;
    return (int32_t)(rpm * RPM_SCALING_FACTOR);
}

static int32_t position_float_to_internal(double pos) {
    // 用户下发的位置单位为角度 (度)
    // 根据 TMC6460 设定，1 机械圈 = 360 度 = SPIENC_CPR (即 63353) 个内部编码器计数值
    return (int32_t)(pos * (63353.0 / 360.0));
}

// ============================================================================
// 2. SPI 收发底层实现 (核心)
// ============================================================================
// 增加一个全局变量，方便你在 Debug 窗口观察真实的 SPI 底层状态
volatile HAL_StatusTypeDef spi_real_status = HAL_OK;
void tmc6460_readWriteSPI(uint16_t icID, uint8_t *data, size_t dataLength) {
    
    // a. 拉低 CS 片选信号，选中 TMC6460 芯片
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_RESET); 
    
    // b. 使用 SPI2 句柄进行数据的同时收发 (原代码注释写着SPI2，实际是hspi1)
    HAL_SPI_TransmitReceive(&hspi1, data, data, dataLength, 100);
    
    // c. 拉高 CS 片选信号，结束本次通讯
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_SET); 
    
}
// ============================================================================
// 3. UART 底层实现 (弃用)
// ============================================================================
bool tmc6460_readWriteUART(uint16_t icID, uint8_t *data, size_t writeLength, size_t readLength) {
    // 因为我们只用 SPI，所以这里直接返回 false，把 UART 接口“堵死”
    return false; 
	
}
void TMC_Control_Init(void) {
	// 强制把 kth7823 的 CS 拉高，防止占用 SPI
    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
    // 切换 SPI 极性为 TMC 模式 (CPOL=LOW)
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    HAL_SPI_Init(&hspi1);
    // 1. 确保 SPI 片选初始状态为高电平（不选中）
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_SET);

    // 2. 初始状态关闭驱动输出，确保上电时的安全
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET); 
    
    // 3. 延时一小会儿，等待 TMC6460 芯片自身上电初始化稳定
    HAL_Delay(20); 

    // +++ 从 c-close.c 迁移过来的初始化配置 +++
    uint16_t icID = MOTOR_IC_ID;
    uint32_t value = 0;

    // Ensure system is off before applying settings
    tmc6460_writeField(icID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 1); // PWM_ON

    // Motor setup
    tmc6460_readRegister(icID, TMC6460_MCC_CONFIG_MOTOR_MOTION, &value);
    value = tmc6460_updateField(value, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTOR_TYPE_FIELD, MOTOR_TYPE); // BLDC
    value = tmc6460_updateField(value, TMC6460_MCC_CONFIG_MOTOR_MOTION_N_POLE_PAIRS_FIELD, N_POLE_PAIRS);
    tmc6460_writeRegister(icID, TMC6460_MCC_CONFIG_MOTOR_MOTION, value);

    // PWM setup
    tmc6460_writeField(icID, TMC6460_MCC_CONFIG_PWM_PERIOD_MAX_COUNT_FIELD, MAX_COUNT);
    tmc6460_writeField(icID, TMC6460_MCC_CONFIG_PWM_SV_MODE_FIELD, 1); // HARMONIC

    // ADC and CSA setup
    tmc6460_readRegister(icID, TMC6460_MCC_CONFIG_GDRV, &value);
    value = tmc6460_updateField(value, TMC6460_MCC_CONFIG_GDRV_USE_INTERNAL_R_REF_FIELD, USE_INTERNAL_R_REF);
    value = tmc6460_updateField(value, TMC6460_MCC_CONFIG_GDRV_LS_RES_ON_FIELD, LS_RES_ON); // RES_200_MOHM
    value = tmc6460_updateField(value, TMC6460_MCC_CONFIG_GDRV_SLEW_RATE_FIELD, 1); // SR_200_V_PER_US
    tmc6460_writeRegister(icID, TMC6460_MCC_CONFIG_GDRV, value);
    tmc6460_writeField(icID, TMC6460_MCC_ADC_CSA_GAIN_CSA_GAIN_FIELD, CSA_GAIN);
    tmc6460_writeField(icID, TMC6460_MCC_CONFIG_PWM_PERIOD_AUTO_KIRCHOFF_LIM_FIELD, 53084);

    // Limits
    tmc6460_writeField(icID, TMC6460_FOC_PID_UQ_UD_LIMITS_FIELD, PID_UQ_UD_LIMITS);
    tmc6460_writeField(icID, TMC6460_FOC_PID_VELOCITY_LIMIT_FIELD, 2147483647);
    value = tmc6460_updateField(0, TMC6460_FOC_PID_TORQUE_FLUX_LIMITS_FLUX_FIELD, current_RMS_mA_to_internal(PID_FLUX_LIMIT));
    value = tmc6460_updateField(value, TMC6460_FOC_PID_TORQUE_FLUX_LIMITS_TORQUE_FIELD, current_RMS_mA_to_internal(PID_TORQUE_LIMIT));
    tmc6460_writeRegister(icID, TMC6460_FOC_PID_TORQUE_FLUX_LIMITS, value);

    // Torque and flux PI
    tmc6460_readRegister(icID, TMC6460_FOC_PID_CONFIG, &value);
    value = tmc6460_updateField(value, TMC6460_FOC_PID_CONFIG_CURRENT_NORM_P_FIELD, CURRENT_NORM_P); // CUR_P_SHIFT_BY_8
    value = tmc6460_updateField(value, TMC6460_FOC_PID_CONFIG_CURRENT_NORM_I_FIELD, CURRENT_NORM_I); // CUR_I_SHIFT_BY_8
    tmc6460_writeRegister(icID, TMC6460_FOC_PID_CONFIG, value);

    value = tmc6460_updateField(0, TMC6460_FOC_PID_FLUX_COEFF_FLUX_P_FIELD, FLUX_P);
    value = tmc6460_updateField(value, TMC6460_FOC_PID_FLUX_COEFF_FLUX_I_FIELD, FLUX_I);
    tmc6460_writeRegister(icID, TMC6460_FOC_PID_FLUX_COEFF, value);

    value = tmc6460_updateField(0, TMC6460_FOC_PID_TORQUE_COEFF_TORQUE_P_FIELD, TORQUE_P);
    value = tmc6460_updateField(value, TMC6460_FOC_PID_TORQUE_COEFF_TORQUE_I_FIELD, TORQUE_I);
    tmc6460_writeRegister(icID, TMC6460_FOC_PID_TORQUE_COEFF, value);

    // 写入速度环 PI 系数
    value = tmc6460_updateField(0, TMC6460_FOC_PID_VELOCITY_COEFF_VELOCITY_P_FIELD, VELOCITY_P);
    value = tmc6460_updateField(value, TMC6460_FOC_PID_VELOCITY_COEFF_VELOCITY_I_FIELD, VELOCITY_I);
    tmc6460_writeRegister(icID, TMC6460_FOC_PID_VELOCITY_COEFF, value);

    // 写入位置环 PI 系数
    value = tmc6460_updateField(0, TMC6460_FOC_PID_POSITION_COEFF_POSITION_P_FIELD, POSITION_P);
    value = tmc6460_updateField(value, TMC6460_FOC_PID_POSITION_COEFF_POSITION_I_FIELD, POSITION_I);
    tmc6460_writeRegister(icID, TMC6460_FOC_PID_POSITION_COEFF, value);

    // IO controller configuration
    // Feedback engine - SPI angle feedback via channel A
    tmc6460_writeField(icID, TMC6460_FEEDBACK_CONF_CH_A_SRC_SEL_A_FIELD, 7); // PHI_EXT_A
    uint32_t cpr_inv = ((1 << 24) / SPIENC_CPR);
    if (SPIENC_INVERT_DIRECTION)
        cpr_inv = (1 << 24) - cpr_inv;
    tmc6460_writeField(icID, TMC6460_FEEDBACK_CONF_CH_A_CPR_INV_A_FIELD, cpr_inv);
    tmc6460_writeField(icID, TMC6460_FEEDBACK_PHI_E_OFFSET_FIELD, PHI_E_OFFSET);
    tmc6460_writeField(icID, TMC6460_FEEDBACK_LUT_LOOKUP_A_EN_FIELD, 0);
    tmc6460_readRegister(icID, TMC6460_FEEDBACK_OUTPUT_CONF, &value);
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_OUTPUT_CONF_PHI_E_SRC_FIELD, 0); // LOOKUP_A
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_OUTPUT_CONF_PHI_E_MUL_FACTOR_FIELD, N_POLE_PAIRS);
    tmc6460_writeRegister(icID, TMC6460_FEEDBACK_OUTPUT_CONF, value);

    // Ensure the ramper does not override the feedback engine's PHI_E
    tmc6460_writeField(icID, TMC6460_MCC_CONFIG_MOTOR_MOTION_RAMP_USE_PHI_E_FIELD, 0);

    // Feedback engine - SPI velocity feedback via channel B
    value = tmc6460_updateField(0, TMC6460_FEEDBACK_CONF_CH_B_SRC_SEL_B_FIELD, 7); // PHI_EXT_A
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_CONF_CH_B_CPR_INV_B_FIELD, 256);
    tmc6460_writeRegister(icID, TMC6460_FEEDBACK_CONF_CH_B, value);
    tmc6460_writeField(icID, TMC6460_FEEDBACK_LUT_LOOKUP_B_EN_FIELD, 0);

    // Ensure the IO controller is off before using it
    tmc6460_writeField(icID, TMC6460_IO_CONTROLLER_COMMAND_FIELD, 0);
    tmc6460_writeField(icID, TMC6460_IO_CONTROLLER_RESPONSE_0_FIELD, 0);
    HAL_Delay(100);

    // IOMatrix setup
    tmc6460_readRegister(icID, TMC6460_CHIP_IO_MATRIX, &value);
    value = tmc6460_updateField(value, TMC6460_CHIP_IO_MATRIX_PIN_ENC_B_FIELD, 3); // DIRECT_IN0
    value = tmc6460_updateField(value, TMC6460_CHIP_IO_MATRIX_PIN_ENC_N_FIELD, 3); // DIRECT_IN1_OUT1
    value = tmc6460_updateField(value, TMC6460_CHIP_IO_MATRIX_PIN_ENC_A_FIELD, 3); // DIRECT_OUT0
    value = tmc6460_updateField(value, TMC6460_CHIP_IO_MATRIX_PIN_HALL_W_FIELD, 3); // DIRECT_OUT2
    tmc6460_writeRegister(icID, TMC6460_CHIP_IO_MATRIX, value);

    // IO controller SPI encoder mode
    tmc6460_writeField(icID, TMC6460_IO_CONTROLLER_RESPONSE_2_FIELD, SPIENC_DATA_MASK);
    tmc6460_writeField(icID, TMC6460_IO_CONTROLLER_RESPONSE_1_FIELD, SPIENC_SEND_DATA);

    // IO controller setup for SPI operation
    int32_t operation = 2; // Poll repeatedly and store in FEEDBACK.PHI_EXT_A
    int32_t command  = 0xF0000000;                                // IO controller command: SPI encoder
    command |= (SPIENC_FREQUENCY_CONFIG)           & 0x000000FF; // SPI frequency
    command |= ((SPIENC_BITS-1) << 8)              & 0x00001F00; // SPI bits to send
    command |= ((int)(SPIENC_SWAP_CSN_MOSI) << 15) & 0x00008000; // Whether to swap CSN and MOSI pinout
    command |= ((SPIENC_IDLE_TIME) << 16)          & 0x00FF0000; // Idle time between datagram pairs
    command |= ((operation) << 24)                 & 0x03000000; // Configue SPI operation
    command |= ((SPIENC_BUS_MODE) << 26)           & 0x0C000000; // SPI bus mode to use
    
    // Starting IOController
    tmc6460_writeField(icID, TMC6460_IO_CONTROLLER_COMMAND_FIELD, command);

    // Configure fast velocity meter
    value = tmc6460_updateField(0, TMC6460_FEEDBACK_VELOCITY_FRQ_CONF_VELOCITY_SYNC_SRC_FIELD, 0); // PWM_Z
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_VELOCITY_FRQ_CONF_VELOCITY_SAMPLING_FIELD, 0);
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_VELOCITY_FRQ_CONF_VELOCITY_SCALING_FIELD, 6991);
    tmc6460_writeRegister(icID, TMC6460_FEEDBACK_VELOCITY_FRQ_CONF, value);

    // Configure slow velocity meter
    value = tmc6460_updateField(0, TMC6460_FEEDBACK_VELOCITY_PER_CONF_POS_DEV_MIN_FIELD, 1);
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_VELOCITY_PER_CONF_POS_DEV_TIMER_FIELD, 65520);
    tmc6460_writeRegister(icID, TMC6460_FEEDBACK_VELOCITY_PER_CONF, value);
    tmc6460_writeField(icID, TMC6460_FEEDBACK_VELOCITY_PER_FILTER_FILTER_WIDTH_FIELD, 3);

    // Select velocity & position source
    tmc6460_readRegister(icID, TMC6460_FEEDBACK_OUTPUT_CONF, &value);
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_OUTPUT_CONF_VELOCITY_SRC_FIELD, VELOCITY_SRC); // LOOKUP_A
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_OUTPUT_CONF_POSITION_SRC_FIELD, POSITION_SRC); // LOOKUP_B
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_OUTPUT_CONF_VELOCITY_SELECTION_FIELD, 1); // VELOCITY_PER
    tmc6460_writeRegister(icID, TMC6460_FEEDBACK_OUTPUT_CONF, value);

    // +++ 初始化配置完毕，准备接收控制指令 +++
    // 恢复 SPI 极性为 KTH7823 模式 (CPOL=HIGH)
    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
    HAL_SPI_Init(&hspi1);
}

/* ==================================================================== */
/* TMC6460 电机控制逻辑执行                                             */
/* ==================================================================== */

// ====================================================================
// 使用无锁环形队列 (Lock-Free Ring Buffer) 来传递指令，避免关闭中断
// ====================================================================
#define CMD_QUEUE_SIZE 4

typedef struct {
    MotorControlMode_t mode;
    float target_val;
} MotorCmd_t;

volatile MotorCmd_t cmd_queue[CMD_QUEUE_SIZE];
volatile uint8_t cmd_head = 0; // ISR 写入位置
volatile uint8_t cmd_tail = 0; // Main 读取位置

void TMC_Set_Motor_Cmd(MotorControlMode_t mode, float target_val) {
    // 计算下一个写入位置
    uint8_t next_head = (cmd_head + 1) % CMD_QUEUE_SIZE;
    
    // 如果队列满了，我们选择直接覆盖旧指令，因为电机控制通常只关心最新状态
    // 所以这里不判断满，直接写
    cmd_queue[cmd_head].mode = mode;
    cmd_queue[cmd_head].target_val = target_val;
    
    // 最后更新 head 指针 (单字节写入是原子的)
    cmd_head = next_head;
}

void TMC_Motor_Execute_1ms(void) {
    // 如果头尾相等，说明没有新指令
    if (cmd_head == cmd_tail) {
        return; 
    }

    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
    // 切换 SPI 极性为 TMC 模式 (CPOL=LOW)
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    HAL_SPI_Init(&hspi1);

    MotorControlMode_t mode_copy;
    float target_copy;
    
    // 队列可能在 1ms 内积压了多个指令，我们把它们全读出来，只执行最新的那个
    while (cmd_head != cmd_tail) {
        mode_copy = cmd_queue[cmd_tail].mode;
        target_copy = cmd_queue[cmd_tail].target_val;
        
        // 更新 tail 指针 (单字节写入是原子的)
        cmd_tail = (cmd_tail + 1) % CMD_QUEUE_SIZE;
    }
    
    // 后续逻辑全部使用局部的 mode_copy 和 target_copy
    switch(mode_copy) {
        case MOTOR_MODE_STOP:
            // 目标力矩直接清零
            tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_TORQUE_FLUX_TARGET, 0);
            // 切回 PWM_ON (1) 待机状态，挂起 FOC 控制
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 1);
            break;
            
        case MOTOR_MODE_TORQUE: {
            // 直接将 target_copy 视为目标电流 (单位: mA RMS)，与官方 example 保持一致
            int32_t torque_internal = current_RMS_mA_to_internal(target_copy);
            
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_FIELD, 1);
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_PWM_CHOP_FIELD, 7); 
            tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_TORQUE_FLUX_TARGET, 0);
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 2); // Torque 模式
            
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_FOC_PID_TORQUE_FLUX_TARGET_TORQUE_FIELD, torque_internal);
            break;
        }
        
        case MOTOR_MODE_VELOCITY: {
            int32_t velocity_internal = velocity_RPM_to_internal(target_copy);
            
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_FIELD, 1);
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_PWM_CHOP_FIELD, 7); // CENTERED
            
            // 先把目标速度清零，保证安全
            tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET, 0); 
            
            // 将运动模式改为 3：VELOCITY (速度模式)
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 3); 
            
            // 下发目标速度
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET_FIELD, velocity_internal);
            break;
        }
        
        case MOTOR_MODE_POSITION: {
            int32_t position_internal = position_float_to_internal(target_copy);
            
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_FIELD, 1);
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_PWM_CHOP_FIELD, 7); // CENTERED
            
            // 先把目标速度清零，防止速度环干扰
            tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET, 0); 
            
            // 将运动模式改为 4：POSITION (位置模式)
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 4); 
            
            // 下发目标位置
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_TARGET_FIELD, position_internal);
            break;
        }
        
        default:
            break;
    }
    // 恢复 SPI 极性为 KTH7823 模式 (CPOL=HIGH)
    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
    HAL_SPI_Init(&hspi1);
}

/* ==================================================================== */
/* 读取电机反馈状态 (带有安全的 SPI 极性切换)                           */
/* ==================================================================== */
void TMC_Get_Motor_State(int32_t *pos, int32_t *vel, int32_t *tqe) {
    // 强制把 kth7823 的 CS 拉高，防止占用 SPI
    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
    // 切换 SPI 极性为 TMC 模式 (CPOL=LOW)
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    HAL_SPI_Init(&hspi1);

    if (pos) {
        tmc6460_readRegister(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_ACTUAL, (uint32_t*)pos);
        debug_tmc_current_angle = (*pos) * (360.0f / 63353.0f); // 实时更新角度，方便 Debug 观察
    }
    if (vel) tmc6460_readRegister(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_ACTUAL, (uint32_t*)vel);
    if (tqe) tmc6460_readRegister(MOTOR_IC_ID, TMC6460_FOC_PID_TORQUE_FLUX_ACTUAL, (uint32_t*)tqe);

    // 恢复 SPI 极性为 KTH7823 模式 (CPOL=HIGH)
    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
    HAL_SPI_Init(&hspi1);
}

/* ==================================================================== */
/* TMC6460 SPI 通讯单项测试函数                                         */
/* ==================================================================== */




