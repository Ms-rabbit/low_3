#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#include "main.h"
#include "kth7823.h"
#include "tmc_contrl.h"
#include "sensor_conversion.h"

/* ============================================================================
 * Mock Hardware Layer (STM32G4 Flash + SPI1 + TMC6460 + Finger Physics)
 * ============================================================================ */
static SPI_TypeDef s_mock_spi1_regs = {0};
SPI_HandleTypeDef hspi1 = { .Instance = &s_mock_spi1_regs, .Init = { .CLKPolarity = SPI_POLARITY_HIGH } };

uint64_t g_mock_flash_page63    = 0xFFFFFFFFFFFFFFFFULL;
uint32_t g_mock_flash_sr_errors = 0U;
uint32_t g_mock_flash_erase_cnt = 0U;
uint32_t g_mock_flash_prog_cnt  = 0U;
uint32_t g_mock_spi_abort_cnt   = 0U;
uint32_t g_mock_tick_ms         = 100U;
GPIO_PinState g_mock_drv_en     = GPIO_PIN_RESET;

/* Master filter config mocks */
uint16_t g_filter_alpha_wave   = 35U;
uint16_t g_filter_alpha_kth    = 30U;
uint16_t g_filter_alpha_temp   = 15U;
uint16_t g_strain_scale_factor = 1078U;

/* Mock TMC6460 registers (0x000..0x2FF covers CHIP, MCC, FOC, RAMPER, FEEDBACK) */
static uint32_t s_tmc_regs[0x300] = {0};
static uint32_t s_tmc_pos_write_cnt = 0U;
static int32_t  s_tmc_last_vel_cmd_internal = 0;

/* Virtual BLDC + SPI Encoder model for PHI_E_OFFSET auto-calibration test */
static bool     s_sim_elec_en         = false;
static uint16_t s_sim_elec_true_off   = 32000U; /* True mechanical-to-electrical offset */
static int8_t   s_sim_elec_enc_sign   = 1;      /* +1: matches SPIENC_INVERT_DIRECTION; -1: inverted */
static int16_t  s_sim_elec_friction   = 240;    /* Static friction hysteresis (counts) */
static uint16_t s_sim_elec_rotor_phi  = 0U;     /* Physical rotor electrical angle (0..65535) */
static bool     s_sim_elec_jammed     = false;
static bool     s_sim_elec_short_trip = false;

static void sim_elec_update_feedback(void) {
    if (!s_sim_elec_en) return;
    /* Check if CPR_INV_A is inverted (two's complement negative in 24-bit: bit 23 == 1) */
    uint32_t cpr_inv = (s_tmc_regs[TMC6460_FEEDBACK_CONF_CH_A] & TMC6460_FEEDBACK_CONF_CH_A_CPR_INV_A_MASK)
                       >> TMC6460_FEEDBACK_CONF_CH_A_CPR_INV_A_SHIFT;
    int8_t cfg_inv_sign = (cpr_inv & 0x00800000U) ? -1 : 1;
    /* Default SPIENC_INVERT_DIRECTION=1 => cfg_inv_sign == -1; match when enc_sign * (-cfg_inv_sign) == +1 */
    int8_t eff_sign = (int8_t)(s_sim_elec_enc_sign * (-cfg_inv_sign));

    int32_t raw_angle;
    if (eff_sign >= 0) {
        raw_angle = (int32_t)s_sim_elec_rotor_phi - (int32_t)s_sim_elec_true_off;
    } else {
        raw_angle = -(int32_t)s_sim_elec_rotor_phi - (int32_t)s_sim_elec_true_off;
    }
    uint16_t lookup_a = (uint16_t)(raw_angle & 0xFFFF);
    s_tmc_regs[TMC6460_FEEDBACK_CH_A] = (s_tmc_regs[TMC6460_FEEDBACK_CH_A] & ~0xFFFFU) | lookup_a;

    uint16_t phi_off = (uint16_t)(s_tmc_regs[TMC6460_FEEDBACK_PHI_E_OFFSET] & 0xFFFFU);
    uint16_t phi_foc = (uint16_t)((lookup_a + phi_off) & 0xFFFFU);
    s_tmc_regs[TMC6460_FEEDBACK_PHI_E] = (s_tmc_regs[TMC6460_FEEDBACK_PHI_E] & ~0xFFFFU) | phi_foc;
}

static void sim_elec_step_rotor(void) {
    if (!s_sim_elec_en) return;
    uint32_t mm = (s_tmc_regs[TMC6460_MCC_CONFIG_MOTOR_MOTION] & TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_MASK)
                  >> TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_SHIFT;
    uint32_t use_ramp = (s_tmc_regs[TMC6460_MCC_CONFIG_MOTOR_MOTION] & TMC6460_MCC_CONFIG_MOTOR_MOTION_RAMP_USE_PHI_E_MASK)
                        >> TMC6460_MCC_CONFIG_MOTOR_MOTION_RAMP_USE_PHI_E_SHIFT;
    uint32_t gdrv_en = (s_tmc_regs[TMC6460_MCC_CONFIG_GDRV] & TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_MASK)
                       >> TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_SHIFT;
    int16_t flux_cmd = (int16_t)(s_tmc_regs[TMC6460_FOC_PID_TORQUE_FLUX_TARGET] & 0xFFFFU);

    if (g_mock_drv_en == GPIO_PIN_SET && gdrv_en && mm == 2U && use_ramp && flux_cmd > 1000) {
        if (s_sim_elec_short_trip) {
            s_tmc_regs[TMC6460_CHIP_EVENTS] |= (1UL << 12); /* Bit12: SHRT_FAIL */
            return;
        }
        if (!s_sim_elec_jammed) {
            uint16_t cmd_phi = (uint16_t)((s_tmc_regs[TMC6460_RAMPER_PHI_E] >> 16) & 0xFFFFU);
            int16_t err = (int16_t)(cmd_phi - s_sim_elec_rotor_phi);
            if (err > s_sim_elec_friction) {
                s_sim_elec_rotor_phi = (uint16_t)(cmd_phi - s_sim_elec_friction);
            } else if (err < -s_sim_elec_friction) {
                s_sim_elec_rotor_phi = (uint16_t)(cmd_phi + s_sim_elec_friction);
            }
        }
    }
    sim_elec_update_feedback();
}

/* Mock SPI injection controls */
static uint16_t s_sim_kth_raw = 0U;
static HAL_StatusTypeDef s_inject_kth_spi_status = HAL_OK;
static HAL_StatusTypeDef s_inject_tmc_spi_status = HAL_OK;
static bool s_kth_cs_low = false;
static bool s_tmc_cs_low = false;

/* Physical Finger Model */
typedef struct {
    double base_deg;           /* Physical proximal angle (-38° hard stop to +30° open, 0° = straight) */
    double mid_curl_deg;       /* Physical Stage-2 curl (0° to 50°) */
    double motor_pos_pulses;   /* TMC6460 internal motor position pulses (40:1 => 206461 pulses/deg) */
    double motor_rpm;          /* Current motor RPM */
    uint16_t magnet_mount_raw; /* KTH7823 raw count when physical base_deg == 0° */
} FingerPhysics_t;

static FingerPhysics_t g_phys;
static const double SIM_PULSES_PER_DEG = 206461.0;
static const double SIM_RPM_SCALE      = 10078.8517819733;
static const double SIM_BASE_HARD_STOP = -38.0;
static const double SIM_BASE_OPEN_STOP =  30.0;

static uint16_t phys_get_kth_raw(const FingerPhysics_t *p) {
    double counts = (double)p->magnet_mount_raw + (p->base_deg / 360.0) * 65536.0;
    long c = (long)llround(counts);
    return (uint16_t)(c & 0xFFFF);
}

static void phys_step_1ms(FingerPhysics_t *p) {
    if (g_mock_drv_en == GPIO_PIN_RESET) {
        p->motor_rpm = 0.0;
        return;
    }
    uint32_t mm = 0U;
    tmc6460_readField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, &mm);
    if (mm == 0U) {
        p->motor_rpm = 0.0;
        return;
    }
    if (mm == 3U) {
        int32_t vel_int = 0;
        tmc6460_readField(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET_FIELD, (uint32_t *)&vel_int);
        p->motor_rpm = (double)vel_int / SIM_RPM_SCALE;
    }
    /* Joint deg/s = motor_rpm * 6 / 40 = motor_rpm * 0.15 */
    double d_joint_deg = (p->motor_rpm * 0.15) * 0.001;
    p->motor_pos_pulses += d_joint_deg * SIM_PULSES_PER_DEG;
    s_tmc_regs[TMC6460_FOC_PID_POSITION_ACTUAL] = (uint32_t)(int32_t)llround(p->motor_pos_pulses);

    if (d_joint_deg < 0.0) {
        /* Bending inward */
        if (p->base_deg > SIM_BASE_HARD_STOP) {
            p->base_deg += d_joint_deg;
            if (p->base_deg < SIM_BASE_HARD_STOP) {
                double rem = SIM_BASE_HARD_STOP - p->base_deg;
                p->base_deg = SIM_BASE_HARD_STOP;
                p->mid_curl_deg += rem;
            }
        } else {
            p->mid_curl_deg += (-d_joint_deg);
            if (p->mid_curl_deg > 55.0) p->mid_curl_deg = 55.0;
        }
    } else if (d_joint_deg > 0.0) {
        /* Opening outward */
        if (p->mid_curl_deg > 0.0) {
            p->mid_curl_deg -= d_joint_deg;
            if (p->mid_curl_deg < 0.0) {
                double rem = -p->mid_curl_deg;
                p->mid_curl_deg = 0.0;
                p->base_deg += rem;
            }
        } else {
            p->base_deg += d_joint_deg;
            if (p->base_deg > SIM_BASE_OPEN_STOP) p->base_deg = SIM_BASE_OPEN_STOP;
        }
    }
}

void HAL_GPIO_WritePin(void *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState) {
    if (GPIOx == SPI1_CS_GPIO_Port && GPIO_Pin == SPI1_CS_Pin) s_kth_cs_low = (PinState == GPIO_PIN_RESET);
    if (GPIOx == TMC_CS_GPIO_Port && GPIO_Pin == TMC_CS_Pin)   s_tmc_cs_low = (PinState == GPIO_PIN_RESET);
    if (GPIOx == DRV_EN_GPIO_Port && GPIO_Pin == DRV_EN_Pin)   g_mock_drv_en = PinState;
}
uint32_t HAL_GetTick(void) { return g_mock_tick_ms; }
void HAL_Delay(uint32_t Delay) { g_mock_tick_ms += Delay; }

HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *hspi) {
    (void)hspi;
    g_mock_spi_abort_cnt++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, uint8_t *pTxData, uint8_t *pRxData, uint16_t Size, uint32_t Timeout) {
    (void)hspi; (void)pTxData; (void)Timeout;
    if (s_kth_cs_low && Size == 2U) {
        if (s_inject_kth_spi_status != HAL_OK) return s_inject_kth_spi_status;
        pRxData[0] = (uint8_t)((s_sim_kth_raw >> 8) & 0xFFU);
        pRxData[1] = (uint8_t)(s_sim_kth_raw & 0xFFU);
        return HAL_OK;
    }
    if (s_tmc_cs_low) {
        if (s_inject_tmc_spi_status != HAL_OK) return s_inject_tmc_spi_status;
        return HAL_OK;
    }
    return HAL_OK;
}

/* Mock TMC6460 register API (directly hooks into our virtual TMC6460 chip) */
int32_t tmc6460_readRegister(uint16_t icID, uint16_t address, uint32_t *readValue) {
    (void)icID;
    if (s_sim_elec_en && (address == TMC6460_FEEDBACK_CH_A || address == TMC6460_FEEDBACK_PHI_E)) {
        sim_elec_step_rotor();
    }
    if (address < 0x300U) *readValue = s_tmc_regs[address];
    else *readValue = 0U;
    return 0;
}
int32_t tmc6460_writeRegister(uint16_t icID, uint16_t address, uint32_t writeValue) {
    (void)icID;
    if (address < 0x300U) {
        if (address == TMC6460_CHIP_EVENTS) {
            /* W1C: write 1 to clear event bits */
            s_tmc_regs[address] &= ~writeValue;
            return 0;
        }
        s_tmc_regs[address] = writeValue;
        if (address == TMC6460_FOC_PID_POSITION_ACTUAL) {
            s_tmc_pos_write_cnt++;
            g_phys.motor_pos_pulses = (double)(int32_t)writeValue;
        }
        if (address == TMC6460_FOC_PID_VELOCITY_TARGET) {
            s_tmc_last_vel_cmd_internal = (int32_t)writeValue;
        }
        if (s_sim_elec_en && (address == TMC6460_RAMPER_PHI_E ||
                              address == TMC6460_FOC_PID_TORQUE_FLUX_TARGET ||
                              address == TMC6460_FEEDBACK_CONF_CH_A ||
                              address == TMC6460_FEEDBACK_PHI_E_OFFSET)) {
            sim_elec_step_rotor();
        }
    }
    return 0;
}

/* Flash mocks modeling exact STM32G4 behavior: fails Erase if SR error flag wasn't cleared! */
static bool s_flash_unlocked = false;
HAL_StatusTypeDef HAL_FLASH_Unlock(void) { s_flash_unlocked = true; return HAL_OK; }
HAL_StatusTypeDef HAL_FLASH_Lock(void)   { s_flash_unlocked = false; return HAL_OK; }
void __HAL_FLASH_CLEAR_FLAG(uint32_t flags) { g_mock_flash_sr_errors &= ~flags; }

HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *pEraseInit, uint32_t *PageError) {
    (void)pEraseInit;
    if (!s_flash_unlocked || g_mock_flash_sr_errors != 0U) {
        if (PageError) *PageError = 63U;
        return HAL_ERROR;
    }
    g_mock_flash_page63 = 0xFFFFFFFFFFFFFFFFULL;
    g_mock_flash_erase_cnt++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FLASH_Program(uint32_t TypeProgram, uint32_t Address, uint64_t Data) {
    (void)TypeProgram; (void)Address;
    if (!s_flash_unlocked || g_mock_flash_sr_errors != 0U) return HAL_ERROR;
    g_mock_flash_page63 = Data;
    g_mock_flash_prog_cnt++;
    return HAL_OK;
}

/* ============================================================================
 * Master + Slave Simulation State (mirrors low_master app_freertos.c exactly)
 * ============================================================================ */
typedef struct {
    uint16_t angle_raw_diff;
    uint32_t last_update_tick;
    uint32_t zero_guard_tick;
    int16_t  cur_p_001deg;
    uint8_t  enabled;
    float    last_sent_cmd;
} MasterBendSim_t;

static MasterBendSim_t g_master;

static void master_reset_sim(void) {
    memset(&g_master, 0, sizeof(g_master));
    SensorConv_Init();
}

static uint16_t slave_pack_can_angle_diff(void) {
    int32_t diff = (int32_t)g_hall_angle - (int32_t)g_kth7823_offset;
    while (diff > 32767) diff -= 65536;
    while (diff < -32768) diff += 65536;
    return (uint16_t)(int16_t)diff;
}

static void master_5ms_router_step(uint32_t tick) {
    float real_angle = 0.0f;
    if (g_master.last_update_tick != 0U) {
        if (g_master.zero_guard_tick != 0U) {
            uint32_t guard_elapsed = tick - g_master.zero_guard_tick;
            float raw_deg = ((float)g_master.angle_raw_diff / KTH7823_COUNTS_PER_REV) * 360.0f;
            if (raw_deg > 180.0f) raw_deg -= 360.0f;
            if (guard_elapsed < 35U || (guard_elapsed < 80U && fabsf(raw_deg) > 10.0f)) {
                SensorConv_ResetBendFilter(0U);
                real_angle = 0.0f;
            } else {
                g_master.zero_guard_tick = 0U;
                real_angle = SensorConv_BendKth7823ToDeg(g_master.angle_raw_diff, 0U);
            }
        } else {
            real_angle = SensorConv_BendKth7823ToDeg(g_master.angle_raw_diff, 0U);
        }
    }
    g_master.cur_p_001deg = (int16_t)(real_angle * 100.0f);
}

static void master_trigger_zero(uint32_t tick) {
    g_master.angle_raw_diff = 0U;
    SensorConv_ResetBendFilter(0U);
    g_master.zero_guard_tick = (tick != 0U) ? tick : 1U;
    g_master.cur_p_001deg = 0;
    g_master.last_sent_cmd = 0.0f;
}

static float master_trigger_enable(void) {
    float cur_ang = (float)g_master.cur_p_001deg / 100.0f;
    if (cur_ang < -90.0f) cur_ang = -90.0f;
    if (cur_ang >  30.0f) cur_ang =  30.0f;
    g_master.last_sent_cmd = cur_ang;
    g_master.enabled = 1U;
    TMC_Set_DualStage_Target(cur_ang, 0.0f);
    return cur_ang;
}

/* ============================================================================
 * Test Framework Macros
 * ============================================================================ */
static int g_pass_cnt = 0;
static int g_fail_cnt = 0;

#define EXPECT_TRUE(cond, msg) do { \
    if (!(cond)) { \
        printf("  [FAIL] %s (line %d)\n", msg, __LINE__); \
        g_fail_cnt++; \
    } else { \
        g_pass_cnt++; \
    } \
} while (0)

#define EXPECT_NEAR(val, target, tol, msg) do { \
    double _v = (double)(val), _t = (double)(target), _tol = (double)(tol); \
    if (fabs(_v - _t) > _tol) { \
        printf("  [FAIL] %s: got %.3f, expected %.3f +/- %.3f (line %d)\n", msg, _v, _t, _tol, __LINE__); \
        g_fail_cnt++; \
    } else { \
        g_pass_cnt++; \
    } \
} while (0)

static void reset_all(uint16_t old_flash_offset, uint16_t new_magnet_mount_raw, double init_base_deg) {
    memset(s_tmc_regs, 0, sizeof(s_tmc_regs));
    s_tmc_pos_write_cnt = 0U;
    s_tmc_last_vel_cmd_internal = 0;
    s_inject_kth_spi_status = HAL_OK;
    s_inject_tmc_spi_status = HAL_OK;
    g_mock_flash_sr_errors = 0U;
    g_mock_flash_page63 = (uint64_t)old_flash_offset;
    g_mock_spi_abort_cnt = 0U;
    g_mock_tick_ms = 100U;
    g_mock_drv_en = GPIO_PIN_RESET;

    g_phys.base_deg = init_base_deg;
    g_phys.mid_curl_deg = 0.0;
    g_phys.motor_pos_pulses = 0.0;
    g_phys.motor_rpm = 0.0;
    g_phys.magnet_mount_raw = new_magnet_mount_raw;
    s_sim_kth_raw = phys_get_kth_raw(&g_phys);

    kth7823_init();
    g_hall_angle = kth7823_read();
    TMC_OuterLoop_Init();
    TMC_Set_Motor_Cmd(MOTOR_MODE_STOP, 0.0f);
    TMC_Motor_Execute_1ms();
    master_reset_sim();
}

/* ============================================================================
 * TEST 1: STM32G4 Flash SR Error Flag + Reboot Persistence
 * ============================================================================ */
static void test_1_flash_error_flag_and_persistence(void) {
    printf("[Test 1] STM32G4 Flash SR error flag clearing & persistence...\n");
    reset_all(1000U, 28000U, 0.0);
    g_mock_flash_sr_errors = 0x000000A0U; /* Simulated pre-existing PGSERR | PGAERR */

    uint8_t ok = kth7823_apply_zero_calib();
    EXPECT_TRUE(ok == 1U, "kth7823_apply_zero_calib succeeds even with stale FLASH_SR errors");
    EXPECT_TRUE(g_mock_flash_sr_errors == 0U, "FLASH_SR errors were cleared before erase");
    EXPECT_TRUE((uint16_t)(g_mock_flash_page63 & 0xFFFFU) == 28000U, "New zero offset persisted to Flash");
    EXPECT_NEAR(g_hall_angle_deg, 0.0, 0.01, "g_hall_angle_deg immediately reset to 0.0 deg");
    EXPECT_TRUE(g_hall_data_valid == 1U, "g_hall_data_valid stays 1 after apply_zero_calib");

    /* Simulate power cycle reboot */
    kth7823_init();
    EXPECT_TRUE(g_kth7823_offset == 28000U, "After reboot, offset reloaded from Flash == 28000");
    g_hall_angle = kth7823_read();
    EXPECT_NEAR(g_hall_angle_deg, 0.0, 0.01, "After reboot, physical angle reads 0.0 deg");
}

/* ============================================================================
 * TEST 2: Reassembly (+140° / -135° / +179°) -> Zeroing -> Immediate Enable Race
 * ============================================================================ */
static void test_2_reassembly_zero_immediate_enable_race(void) {
    printf("[Test 2] Reassembly large offset -> Zero -> Immediate Enable (with 22ms Flash erase + in-flight stale CAN)...\n");
    const double offsets_deg[] = { 140.0, -135.0, 179.0, -179.0, 80.0, -85.0 };
    const uint32_t enable_delays_ms[] = { 5U, 25U, 50U, 100U };

    for (size_t oi = 0; oi < sizeof(offsets_deg)/sizeof(offsets_deg[0]); oi++) {
        for (size_t di = 0; di < sizeof(enable_delays_ms)/sizeof(enable_delays_ms[0]); di++) {
            uint16_t old_off = 10000U;
            uint16_t new_mount = (uint16_t)((old_off + (int32_t)llround(offsets_deg[oi] / 360.0 * 65536.0)) & 0xFFFF);
            reset_all(old_off, new_mount, 0.0);

            /* Run 300ms pre-zeroing so master EMA is fully saturated at offsets_deg[oi] */
            for (int t = 0; t < 300; t++) {
                g_mock_tick_ms++;
                s_sim_kth_raw = phys_get_kth_raw(&g_phys);
                if (t % 2 == 0) g_hall_angle = kth7823_read();
                if (t % 10 == 0) {
                    g_master.angle_raw_diff = slave_pack_can_angle_diff();
                    g_master.last_update_tick = g_mock_tick_ms;
                }
                if (t % 5 == 0) master_5ms_router_step(g_mock_tick_ms);
            }

            /* Save a stale pre-zeroing CAN frame that is "in flight" */
            uint16_t stale_can_frame = slave_pack_can_angle_diff();

            /* T=0: Master triggers zeroing */
            uint32_t t0 = g_mock_tick_ms;
            master_trigger_zero(t0);

            bool slave_zeroed = false;
            bool enabled_sent = false;
            double max_abs_base = 0.0;
            double max_abs_mid  = 0.0;
            double max_abs_rpm  = 0.0;

            for (uint32_t dt = 1; dt <= 1000; dt++) {
                g_mock_tick_ms = t0 + dt;

                /* At dt=3ms: stale in-flight CAN frame arrives at Master BEFORE slave finishes 22ms Flash erase! */
                if (dt == 3U) {
                    g_master.angle_raw_diff = stale_can_frame;
                    g_master.last_update_tick = g_mock_tick_ms;
                }

                /* At dt=22ms: slave finishes main-loop zeroing + Flash erase + immediately sends fresh CAN FB */
                if (dt == 22U) {
                    s_sim_kth_raw = phys_get_kth_raw(&g_phys);
                    uint8_t ok = kth7823_apply_zero_calib();
                    EXPECT_TRUE(ok == 1U, "Slave main-loop zeroing succeeded");
                    TMC_Zeroing_Execute_Now();
                    g_master.angle_raw_diff = slave_pack_can_angle_diff();
                    g_master.last_update_tick = g_mock_tick_ms;
                    slave_zeroed = true;
                }

                /* Trigger Enable at test delay */
                if (!enabled_sent && dt == enable_delays_ms[di]) {
                    float sent = master_trigger_enable();
                    EXPECT_NEAR(sent, 0.0, 0.5, "Enable target sent by master stays ~0 deg");
                    enabled_sent = true;
                }

                /* Slave 1ms & 2ms loop (after Flash erase) */
                if (slave_zeroed) {
                    TMC_Motor_Execute_1ms();
                    if (dt % 2 == 0) {
                        s_sim_kth_raw = phys_get_kth_raw(&g_phys);
                        g_hall_angle = kth7823_read();
                        TMC_OuterLoop_Process(g_hall_angle_deg, g_mock_tick_ms);
                    }
                    if (dt % 10 == 0) {
                        g_master.angle_raw_diff = slave_pack_can_angle_diff();
                        g_master.last_update_tick = g_mock_tick_ms;
                    }
                }

                if (dt % 5 == 0) master_5ms_router_step(g_mock_tick_ms);
                phys_step_1ms(&g_phys);

                if (fabs(g_phys.base_deg) > max_abs_base) max_abs_base = fabs(g_phys.base_deg);
                if (fabs(g_phys.mid_curl_deg) > max_abs_mid) max_abs_mid = fabs(g_phys.mid_curl_deg);
                if (fabs(g_phys.motor_rpm) > max_abs_rpm) max_abs_rpm = fabs(g_phys.motor_rpm);
            }

            EXPECT_TRUE(max_abs_base < 0.5, "Finger did not move/runaway after zero+enable");
            EXPECT_TRUE(max_abs_mid < 0.1, "Stage-2 curl stayed 0 (no 80-deg lockup)");
            EXPECT_TRUE(max_abs_rpm < 1.0, "Motor RPM stayed 0 after zero+enable");
            EXPECT_TRUE(g_finger_stage == FINGER_STAGE_BASE, "Remained in FINGER_STAGE_BASE");
        }
    }
}

/* ============================================================================
 * TEST 3: Command Queue Race (ZEROING followed by STOP in same 1ms)
 * ============================================================================ */
static void test_3_cmd_queue_zeroing_not_swallowed(void) {
    printf("[Test 3] Command queue race: ZEROING + STOP in same 1ms...\n");
    reset_all(5000U, 5000U, 0.0);
    s_tmc_regs[TMC6460_FOC_PID_POSITION_ACTUAL] = 12345678U;
    s_tmc_regs[TMC6460_FOC_PID_POSITION_TARGET] = 12345678U;
    g_finger_stage = FINGER_STAGE_MID;
    g_motor_stage2_zero = -5000000;
    g_mid_actual_deg = 42.0f;

    TMC_Set_Motor_Cmd(MOTOR_MODE_ZEROING, 0.0f);
    TMC_Set_Motor_Cmd(MOTOR_MODE_STOP, 0.0f);
    TMC_Motor_Execute_1ms();

    EXPECT_TRUE(s_tmc_regs[TMC6460_FOC_PID_POSITION_ACTUAL] == 0U, "PID_POSITION_ACTUAL zeroed despite same-1ms STOP");
    EXPECT_TRUE(s_tmc_regs[TMC6460_FOC_PID_POSITION_TARGET] == 0U, "PID_POSITION_TARGET zeroed despite same-1ms STOP");
    EXPECT_TRUE(g_finger_stage == FINGER_STAGE_BASE, "g_finger_stage reset to BASE");
    EXPECT_TRUE(g_motor_stage2_zero == 0, "g_motor_stage2_zero reset to 0");
    EXPECT_NEAR(g_mid_actual_deg, 0.0, 0.001, "g_mid_actual_deg reset to 0");
    EXPECT_TRUE(g_mock_drv_en == GPIO_PIN_RESET, "DRV_EN properly disabled by STOP");
}

/* ============================================================================
 * TEST 4: Stage-2 Curled -> Disable -> Reassemble -> Zero -> Re-enable
 * ============================================================================ */
static void test_4_stage2_to_reassemble_zero_reenable(void) {
    printf("[Test 4] Stage-2 full curl -> Disable -> Reassemble -> Zero -> Enable...\n");
    reset_all(20000U, 20000U, 0.0);

    /* Enable and command -80° to enter Stage 2 */
    TMC_Set_DualStage_Target(-80.0f, 0.0f);
    for (int t = 0; t < 2500; t++) {
        g_mock_tick_ms++;
        TMC_Motor_Execute_1ms();
        if (t % 2 == 0) {
            s_sim_kth_raw = phys_get_kth_raw(&g_phys);
            g_hall_angle = kth7823_read();
            TMC_OuterLoop_Process(g_hall_angle_deg, g_mock_tick_ms);
        }
        phys_step_1ms(&g_phys);
    }
    EXPECT_TRUE(g_finger_stage == FINGER_STAGE_MID, "Entered Stage-2 during -80 deg curl");
    EXPECT_TRUE(g_mid_actual_deg > 35.0f, "Stage-2 mid curl achieved (~42 deg)");

    /* Now disable, physically reassemble finger straight at 0° with completely new magnet mount (+115°) */
    TMC_Set_Motor_Cmd(MOTOR_MODE_STOP, 0.0f);
    TMC_Motor_Execute_1ms();
    EXPECT_TRUE(g_finger_stage == FINGER_STAGE_BASE, "STOP immediately cleared Stage-2");

    g_phys.base_deg = 0.0;
    g_phys.mid_curl_deg = 0.0;
    g_phys.magnet_mount_raw = (uint16_t)((20000 + (int32_t)(115.0 / 360.0 * 65536.0)) & 0xFFFF);
    s_sim_kth_raw = phys_get_kth_raw(&g_phys);

    /* Zeroing */
    uint8_t ok = kth7823_apply_zero_calib();
    TMC_Zeroing_Execute_Now();
    EXPECT_TRUE(ok == 1U, "Zeroing after reassembly succeeded");
    EXPECT_NEAR(g_hall_angle_deg, 0.0, 0.01, "Hall angle is 0.0 deg");
    EXPECT_TRUE(s_tmc_regs[TMC6460_FOC_PID_POSITION_ACTUAL] == 0U, "TMC position actual is 0");

    /* Enable at 0° and run 1000ms */
    TMC_Set_DualStage_Target(0.0f, 0.0f);
    double max_move = 0.0;
    for (int t = 0; t < 1000; t++) {
        g_mock_tick_ms++;
        TMC_Motor_Execute_1ms();
        if (t % 2 == 0) {
            s_sim_kth_raw = phys_get_kth_raw(&g_phys);
            g_hall_angle = kth7823_read();
            TMC_OuterLoop_Process(g_hall_angle_deg, g_mock_tick_ms);
        }
        phys_step_1ms(&g_phys);
        if (fabs(g_phys.base_deg) > max_move) max_move = fabs(g_phys.base_deg);
    }
    EXPECT_TRUE(max_move < 0.2, "Re-enabled finger held steady at 0 deg with zero runaway");
    EXPECT_TRUE(g_finger_stage == FINGER_STAGE_BASE, "Stayed in Stage-1 BASE");
}

/* ============================================================================
 * TEST 5: Valid 0x0000 Angle + 0xFFFF True Disconnect + Self-Healing Recovery
 * ============================================================================ */
static void test_5_kth_0x0000_and_self_heal(void) {
    printf("[Test 5] KTH7823 valid 0x0000 angle, true 0xFFFF disconnect, and self-healing...\n");
    reset_all(0U, 0U, 0.0);
    s_sim_kth_raw = 0x0000U;

    for (int i = 0; i < 60; i++) {
        g_hall_angle = kth7823_read();
    }
    EXPECT_TRUE(g_hall_fault_status == HALL_FAULT_NONE, "0x0000 does NOT trigger false disconnect");
    EXPECT_TRUE(g_hall_data_valid == 1U, "g_hall_data_valid == 1 at 0x0000");

    /* Simulate true disconnect (MISO pulled high -> 0xFFFF) */
    s_sim_kth_raw = 0xFFFFU;
    for (int i = 0; i < 15; i++) {
        g_hall_angle = kth7823_read();
    }
    EXPECT_TRUE((g_hall_fault_status & HALL_FAULT_DISCONNECT) != 0U, "0xFFFF triggers HALL_FAULT_DISCONNECT");
    EXPECT_TRUE(g_hall_data_valid == 0U, "g_hall_data_valid == 0 during disconnect");

    /* Reconnect sensor and run HALL_RECOVERY_HEALTHY_CNT (50) healthy samples */
    s_sim_kth_raw = 0x0000U;
    for (int i = 0; i < 55; i++) {
        g_hall_angle = kth7823_read();
    }
    EXPECT_TRUE(g_hall_fault_status == HALL_FAULT_NONE, "Self-healed after 50 healthy samples");
    EXPECT_TRUE(g_hall_data_valid == 1U, "g_hall_data_valid restored to 1 after self-heal");
}

/* ============================================================================
 * TEST 6: SPI1 Timeout Abort/Recovery
 * ============================================================================ */
static void test_6_spi_timeout_recovery(void) {
    printf("[Test 6] SPI1 timeout abort & recovery...\n");
    reset_all(12345U, 12345U, 0.0);
    uint32_t before = g_mock_spi_abort_cnt;
    s_inject_kth_spi_status = HAL_TIMEOUT;
    (void)kth7823_read();
    EXPECT_TRUE(g_mock_spi_abort_cnt == before + 1U, "kth7823_read called HAL_SPI_Abort on timeout");

    s_inject_kth_spi_status = HAL_OK;
    s_sim_kth_raw = 12345U;
    uint16_t r = kth7823_read();
    EXPECT_TRUE(r == 12345U && g_hall_data_valid == 1U, "kth7823_read recovered cleanly on next sample");
}

/* ============================================================================
 * TEST 7: Full Normal Motion Regression (0 -> +20 -> -30 -> -80 -> 0)
 * ============================================================================ */
static void test_7_full_motion_regression(void) {
    printf("[Test 7] Full motion regression (0 -> +20 -> -30 -> -80 -> 0)...\n");
    reset_all(30000U, 30000U, 0.0);
    (void)kth7823_apply_zero_calib();
    TMC_Zeroing_Execute_Now();

    double targets[] = { 20.0, -30.0, -80.0, 0.0 };
    for (int s = 0; s < 4; s++) {
        TMC_Set_DualStage_Target((float)targets[s], 0.0f);
        for (int t = 0; t < 2500; t++) {
            g_mock_tick_ms++;
            TMC_Motor_Execute_1ms();
            if (t % 2 == 0) {
                s_sim_kth_raw = phys_get_kth_raw(&g_phys);
                g_hall_angle = kth7823_read();
                TMC_OuterLoop_Process(g_hall_angle_deg, g_mock_tick_ms);
            }
            phys_step_1ms(&g_phys);
        }
        if (s == 0) {
            EXPECT_NEAR(g_phys.base_deg, 20.0, 2.0, "Reached +20 deg open");
            EXPECT_TRUE(g_finger_stage == FINGER_STAGE_BASE, "Stage-1 at +20 deg");
        } else if (s == 1) {
            EXPECT_NEAR(g_phys.base_deg, -30.0, 2.0, "Reached -30 deg bend");
            EXPECT_TRUE(g_finger_stage == FINGER_STAGE_BASE, "Stage-1 at -30 deg");
        } else if (s == 2) {
            EXPECT_TRUE(g_finger_stage == FINGER_STAGE_MID, "Entered Stage-2 at -80 deg");
            EXPECT_NEAR(g_phys.base_deg - g_phys.mid_curl_deg, -80.0, 3.0, "Total bend reached ~-80 deg");
        } else if (s == 3) {
            EXPECT_TRUE(g_finger_stage == FINGER_STAGE_BASE, "Exited Stage-2 back to Stage-1 at 0 deg");
            EXPECT_NEAR(g_phys.base_deg, 0.0, 2.0, "Returned smoothly to 0 deg");
            EXPECT_NEAR(g_phys.mid_curl_deg, 0.0, 1.0, "Mid curl fully retracted to 0 deg");
        }
    }
}

/* ============================================================================
 * TEST 8: 100-Iteration Random Reassembly Monte Carlo Stress Test
 * ============================================================================ */
static void test_8_monte_carlo_100_reassemblies(void) {
    printf("[Test 8] 100-iteration random reassembly Monte Carlo stress test...\n");
    srand(20261227U);
    int mc_pass = 0;

    for (int iter = 0; iter < 100; iter++) {
        uint16_t old_off = (uint16_t)(rand() & 0xFFFF);
        uint16_t new_mount = (iter == 0) ? 0x0000U :
                             (iter == 1) ? 0x7FFFU :
                             (iter == 2) ? 0x8000U :
                             (iter == 3) ? 0xFFFEU : (uint16_t)(rand() & 0xFFFE);
        reset_all(old_off, new_mount, 0.0);

        /* Randomly pre-pollute Stage-2 and Flash SR error flags */
        if (iter % 3 == 0) {
            g_finger_stage = FINGER_STAGE_MID;
            g_motor_stage2_zero = -6000000 + (rand() % 1000000);
            g_base_lock_deg = -36.5f;
            g_mid_actual_deg = 40.0f;
        }
        if (iter % 2 == 0) {
            g_mock_flash_sr_errors = 0x000000E0U;
        }

        /* Saturate Master EMA at random pre-zeroing angle */
        for (int t = 0; t < 150; t++) {
            g_mock_tick_ms++;
            s_sim_kth_raw = phys_get_kth_raw(&g_phys);
            if (t % 2 == 0) g_hall_angle = kth7823_read();
            if (t % 10 == 0) {
                g_master.angle_raw_diff = slave_pack_can_angle_diff();
                g_master.last_update_tick = g_mock_tick_ms;
            }
            if (t % 5 == 0) master_5ms_router_step(g_mock_tick_ms);
        }

        uint16_t stale_frame = slave_pack_can_angle_diff();
        uint32_t t0 = g_mock_tick_ms;
        uint32_t enable_delay = (uint32_t)(1 + (rand() % 100));
        master_trigger_zero(t0);

        bool slave_zeroed = false;
        bool enabled = false;
        double max_drift = 0.0;

        for (uint32_t dt = 1; dt <= 400; dt++) {
            g_mock_tick_ms = t0 + dt;
            if (dt == 4U) {
                g_master.angle_raw_diff = stale_frame;
                g_master.last_update_tick = g_mock_tick_ms;
            }
            if (dt == 22U) {
                s_sim_kth_raw = phys_get_kth_raw(&g_phys);
                (void)kth7823_apply_zero_calib();
                TMC_Zeroing_Execute_Now();
                g_master.angle_raw_diff = slave_pack_can_angle_diff();
                g_master.last_update_tick = g_mock_tick_ms;
                slave_zeroed = true;
            }
            if (!enabled && dt == enable_delay) {
                (void)master_trigger_enable();
                enabled = true;
            }
            if (slave_zeroed) {
                TMC_Motor_Execute_1ms();
                if (dt % 2 == 0) {
                    s_sim_kth_raw = phys_get_kth_raw(&g_phys);
                    g_hall_angle = kth7823_read();
                    TMC_OuterLoop_Process(g_hall_angle_deg, g_mock_tick_ms);
                }
                if (dt % 10 == 0) {
                    g_master.angle_raw_diff = slave_pack_can_angle_diff();
                    g_master.last_update_tick = g_mock_tick_ms;
                }
            }
            if (dt % 5 == 0) master_5ms_router_step(g_mock_tick_ms);
            phys_step_1ms(&g_phys);

            double drift = fabs(g_phys.base_deg) + fabs(g_phys.mid_curl_deg);
            if (drift > max_drift) max_drift = drift;
        }

        if (max_drift < 0.5 && g_finger_stage == FINGER_STAGE_BASE && (uint16_t)(g_mock_flash_page63 & 0xFFFFU) == new_mount) {
            mc_pass++;
        } else {
            printf("  [FAIL] MC iter %d (old=%u, new=%u, delay=%u): max_drift=%.3f, stage=%d, flash=%u\n",
                   iter, old_off, new_mount, enable_delay, max_drift, (int)g_finger_stage, (unsigned)(g_mock_flash_page63 & 0xFFFFU));
            g_fail_cnt++;
        }
    }
    EXPECT_TRUE(mc_pass == 100, "All 100 random reassembly scenarios passed with zero runaway");
}

/* ============================================================================
 * TEST 9: TMC6460 Auto PHI_E_OFFSET Calibration (Normal, Inverted, Friction, Fault)
 * ============================================================================ */
static void test_9_auto_phi_e_offset_calibration(void) {
    printf("[Test 9] TMC6460 auto PHI_E_OFFSET calibration (normal, inverted, friction, fault)...\n");
    const uint16_t test_offsets[5] = { 0U, 12345U, 32000U, 51234U, 65200U };

    s_sim_elec_en = true;
    for (int i = 0; i < 5; i++) {
        memset(s_tmc_regs, 0, sizeof(s_tmc_regs));
        s_tmc_regs[TMC6460_CHIP_STATUS_FLAGS] = TMC6460_CHIP_STATUS_FLAGS_SYS_READY_STATE_MASK;
        /* Initialize CPR_INV_A matching SPIENC_INVERT_DIRECTION = 1 */
        uint32_t cpr_inv = (1UL << 24) - ((1UL << 24) / 63353U);
        tmc6460_writeField(MOTOR_IC_ID, TMC6460_FEEDBACK_CONF_CH_A_CPR_INV_A_FIELD, cpr_inv);

        s_sim_elec_true_off   = test_offsets[i];
        s_sim_elec_enc_sign   = 1;
        s_sim_elec_friction   = 240;
        s_sim_elec_rotor_phi  = 11111U;
        s_sim_elec_jammed     = false;
        s_sim_elec_short_trip = false;

        uint16_t measured = TMC_AutoCalib_PhiE_Offset();
        int16_t err = (int16_t)(measured - test_offsets[i]);
        EXPECT_TRUE(g_phi_e_calib_done == 1U, "Normal calib completed (done==1)");
        EXPECT_TRUE(g_calibrated_spienc_dir_ok == 1, "Encoder direction confirmed (+1)");
        EXPECT_TRUE(abs((int)err) <= 50, "Recovered PHI_E_OFFSET within +/-50 counts (<0.3 deg) despite +/-240 friction");
        EXPECT_TRUE((s_tmc_regs[TMC6460_FEEDBACK_PHI_E_OFFSET] & 0xFFFFU) == measured, "PHI_E_OFFSET written to TMC6460");
        EXPECT_TRUE(g_mock_drv_en == GPIO_PIN_RESET, "DRV_EN safely disabled after calib");
        uint32_t use_ramp = 1U;
        tmc6460_readField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_RAMP_USE_PHI_E_FIELD, &use_ramp);
        EXPECT_TRUE(use_ramp == 0U, "RAMP_USE_PHI_E restored to 0");
    }

    /* Inverted encoder direction: should auto-flip CPR_INV_A and still recover exact offset */
    memset(s_tmc_regs, 0, sizeof(s_tmc_regs));
    s_tmc_regs[TMC6460_CHIP_STATUS_FLAGS] = TMC6460_CHIP_STATUS_FLAGS_SYS_READY_STATE_MASK;
    uint32_t cpr_inv = (1UL << 24) - ((1UL << 24) / 63353U);
    tmc6460_writeField(MOTOR_IC_ID, TMC6460_FEEDBACK_CONF_CH_A_CPR_INV_A_FIELD, cpr_inv);
    s_sim_elec_true_off   = 27890U;
    s_sim_elec_enc_sign   = -1;
    s_sim_elec_friction   = 200;
    s_sim_elec_rotor_phi  = 4000U;
    s_sim_elec_jammed     = false;
    s_sim_elec_short_trip = false;

    uint16_t inv_measured = TMC_AutoCalib_PhiE_Offset();
    int16_t inv_err = (int16_t)(inv_measured - 27890U);
    EXPECT_TRUE(g_phi_e_calib_done == 1U, "Inverted-dir calib completed (done==1)");
    EXPECT_TRUE(g_calibrated_spienc_dir_ok == -1, "Detected inverted encoder and auto-flipped (-1)");
    EXPECT_TRUE(abs((int)inv_err) <= 50, "Recovered exact PHI_E_OFFSET after auto-flipping direction");

    /* Jammed rotor: should safely abort with done==3 and DRV_EN=RESET */
    memset(s_tmc_regs, 0, sizeof(s_tmc_regs));
    s_tmc_regs[TMC6460_CHIP_STATUS_FLAGS] = TMC6460_CHIP_STATUS_FLAGS_SYS_READY_STATE_MASK;
    tmc6460_writeField(MOTOR_IC_ID, TMC6460_FEEDBACK_CONF_CH_A_CPR_INV_A_FIELD, cpr_inv);
    s_sim_elec_enc_sign   = 1;
    s_sim_elec_jammed     = true;
    s_sim_elec_short_trip = false;
    (void)TMC_AutoCalib_PhiE_Offset();
    EXPECT_TRUE(g_phi_e_calib_done == 3U, "Jammed rotor safely aborted (done==3)");
    EXPECT_TRUE(g_mock_drv_en == GPIO_PIN_RESET, "DRV_EN safely disabled on jammed rotor");

    /* SHRT_FAIL during ramp: should immediately abort with done==2 and DRV_EN=RESET */
    memset(s_tmc_regs, 0, sizeof(s_tmc_regs));
    s_tmc_regs[TMC6460_CHIP_STATUS_FLAGS] = TMC6460_CHIP_STATUS_FLAGS_SYS_READY_STATE_MASK;
    tmc6460_writeField(MOTOR_IC_ID, TMC6460_FEEDBACK_CONF_CH_A_CPR_INV_A_FIELD, cpr_inv);
    s_sim_elec_jammed     = false;
    s_sim_elec_short_trip = true;
    (void)TMC_AutoCalib_PhiE_Offset();
    EXPECT_TRUE(g_phi_e_calib_done == 2U, "SHRT_FAIL safely aborted (done==2)");
    EXPECT_TRUE(g_mock_drv_en == GPIO_PIN_RESET, "DRV_EN safely disabled on SHRT_FAIL");

    s_sim_elec_en = false;
}

/* ============================================================================
 * TEST 10: Flash PHI_E_OFFSET Coexistence + Cold-Boot Init + Motor Internal Mode (1 rev = 9.0 deg)
 * ============================================================================ */
static void test_10_flash_phi_e_and_motor_internal_mode(void) {
    printf("[Test 10] Flash PHI_E_OFFSET persistence, cold-boot init & 1rev=9deg internal mode...\n");
    reset_all(12345U, 12345U, 0.0);

    /* 1. Save PHI_E_OFFSET and verify Hall zero offset is preserved */
    uint8_t ok1 = kth7823_save_phi_e_to_flash(18037U, 1U);
    EXPECT_TRUE(ok1 == 1U, "kth7823_save_phi_e_to_flash succeeded");
    g_kth7823_offset = 0U;
    g_flash_phi_e_valid = 0U;
    g_flash_phi_e_offset = 0U;
    kth7823_read_flash_offset();
    EXPECT_TRUE(g_kth7823_offset == 12345U, "Hall zero preserved after PHI_E Flash save");
    EXPECT_TRUE(g_flash_phi_e_valid == 1U && g_flash_phi_e_offset == 18037U && g_flash_spienc_invert == 1U,
                "PHI_E_OFFSET & invert loaded from Flash Page 63");

    /* 2. Save new Hall zero and verify PHI_E_OFFSET is preserved */
    uint8_t ok2 = kth7823_save_zero_to_flash(23456U);
    EXPECT_TRUE(ok2 == 1U, "kth7823_save_zero_to_flash succeeded");
    g_flash_phi_e_valid = 0U;
    g_flash_phi_e_offset = 0U;
    kth7823_read_flash_offset();
    EXPECT_TRUE(g_kth7823_offset == 23456U, "Updated Hall zero loaded from Flash");
    EXPECT_TRUE(g_flash_phi_e_valid == 1U && g_flash_phi_e_offset == 18037U,
                "PHI_E_OFFSET preserved across Hall zero Flash save");

    /* 3. Cold-boot TMC_Control_Init loads Flash PHI_E_OFFSET and marks g_tmc_hw_init_ok == 1 */
    memset(s_tmc_regs, 0, sizeof(s_tmc_regs));
    s_tmc_regs[TMC6460_CHIP_STATUS_FLAGS] = TMC6460_CHIP_STATUS_FLAGS_SYS_READY_STATE_MASK;
    TMC_Control_Init();
    EXPECT_TRUE(g_tmc_hw_init_ok == 1U, "TMC_Control_Init verified hardware ready & PWM readback");
    EXPECT_TRUE((s_tmc_regs[TMC6460_FEEDBACK_PHI_E_OFFSET] & 0xFFFFU) == 18037U,
                "TMC_Control_Init applied Flash PHI_E_OFFSET=18037");

    /* 4. Motor internal mode: 1 motor rev = 1858149 pulses = 9.0 deg finger (40:1 ratio) */
    TMC_Set_MotorInternalMode(1U);
    TMC_Set_Motor_Cmd(MOTOR_MODE_POSITION, 9.0f);
    TMC_Motor_Execute_1ms();
    uint32_t mm = 0U, ramp_en = 0U, coulomb_en = 0U, vel_ff = 0U;
    tmc6460_readField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, &mm);
    tmc6460_readField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_RAMP_EN_FIELD, &ramp_en);
    tmc6460_readField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_TORQUE_FF_COULOMB_FRICTION_EN_FIELD, &coulomb_en);
    tmc6460_readField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_VELOCITY_FF_EN_FIELD, &vel_ff);
    int32_t target_pulses = (int32_t)s_tmc_regs[TMC6460_FOC_PID_POSITION_TARGET];
    EXPECT_TRUE(mm == 4U && ramp_en == 1U, "Internal mode uses TMC6460 hardware position mode (MOTION_MODE=4, RAMP_EN=1)");
    EXPECT_TRUE(coulomb_en == 0U && vel_ff == 0U && s_tmc_regs[0x1CE] == 250000U,
                "Internal mode uses gentle spike-free Ramper (V_MAX=250000, FF=0)");
    EXPECT_TRUE(abs(target_pulses - 1858149) <= 2, "9.0 deg finger maps to exactly 1858149 pulses (1 motor rev)");

    /* Restore normal mode: must restore MOTION_MODE=3, RAMP_EN=0, GDRV_EN=1 */
    TMC_Set_MotorInternalMode(0U);
    tmc6460_readField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, &mm);
    tmc6460_readField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_RAMP_EN_FIELD, &ramp_en);
    EXPECT_TRUE(mm == 3U && ramp_en == 0U, "Exiting internal mode cleanly restores Hall outer-loop (MOTION_MODE=3, RAMP_EN=0)");
    TMC_Set_Motor_Cmd(MOTOR_MODE_STOP, 0.0f);
    TMC_Motor_Execute_1ms();
}

int main(void) {
    printf("============================================================\n");
    printf(" low_3 Zeroing / SPI / OuterLoop / Master EMA Closed-Loop Sim\n");
    printf("============================================================\n");

    test_1_flash_error_flag_and_persistence();
    test_2_reassembly_zero_immediate_enable_race();
    test_3_cmd_queue_zeroing_not_swallowed();
    test_4_stage2_to_reassemble_zero_reenable();
    test_5_kth_0x0000_and_self_heal();
    test_6_spi_timeout_recovery();
    test_7_full_motion_regression();
    test_8_monte_carlo_100_reassemblies();
    test_9_auto_phi_e_offset_calibration();
    test_10_flash_phi_e_and_motor_internal_mode();

    printf("============================================================\n");
    printf(" SUMMARY: PASS = %d, FAIL = %d\n", g_pass_cnt, g_fail_cnt);
    printf("============================================================\n");
    return (g_fail_cnt == 0) ? 0 : 1;
}
