#include "kth7823.h"
#include "strains.h"

#define KTH7823_FULL_SCALE_COUNTS 65536.0f
#define KTH7823_FULL_SCALE_DEG    360.0f

uint16_t g_hall_angle = 0;
uint16_t g_kth7823_offset = 0U;

volatile uint8_t  g_flash_phi_e_valid   = 0U;
volatile uint16_t g_flash_phi_e_offset  = 0U;
volatile uint8_t  g_flash_spienc_invert = 1U;

/* 供 STM32CubeMonitor 实时观测波形的全局角度变量 (单位: 度 °) */
volatile float g_hall_angle_deg = 0.0f;
volatile float g_bend_angle = 0.0f;

/* 霍尔传感器故障检测状态变量 */
volatile uint8_t  g_hall_fault_status         = HALL_FAULT_NONE;
volatile uint8_t  g_hall_fault_just_triggered = 0U;
volatile uint8_t  g_hall_data_valid           = 1U;
volatile uint32_t g_hall_err_cnt              = 0U;

static uint8_t  s_sensor_online     = 0U;
static uint8_t  s_no_fb_cnt         = 0U;
static uint8_t  s_disc_cnt          = 0U;
static uint8_t  s_jump_cnt          = 0U;
static uint8_t  s_healthy_cnt       = 0U;
static uint8_t  s_first_sample_done = 0U;
static uint16_t s_last_valid_raw    = 0U;
static uint16_t s_prev_raw          = 0U;

void kth7823_read_flash_offset(void)
{
	uint64_t data = *(uint64_t *)FLASH_USER_START_ADDR;
	uint16_t raw_offset = (uint16_t)(data & 0xFFFFU);
	if (raw_offset != 0xFFFFU) {
		g_kth7823_offset = raw_offset;
	} else {
		g_kth7823_offset = 0U;
	}

	uint64_t magic = (data >> 40) & 0xFFFFFFULL;
	if (magic == FLASH_PHI_E_MAGIC) {
		g_flash_phi_e_offset  = (uint16_t)((data >> 16) & 0xFFFFU);
		g_flash_spienc_invert = (uint8_t)((data >> 32) & 0x01U);
		g_flash_phi_e_valid   = 1U;
	} else {
		g_flash_phi_e_valid   = 0U;
	}
}

static uint8_t kth7823_program_page63_doubleword(uint64_t double_word)
{
	HAL_FLASH_Unlock();
	/* 关键修复：STM32G4 擦写前必须清除历史 Flash 错误标志，否则 HAL_FLASHEx_Erase 会直接报错静默失败 */
	__HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

	FLASH_EraseInitTypeDef EraseInitStruct;
	uint32_t PageError = 0U;

	EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;
	EraseInitStruct.Banks = FLASH_BANK_1;
	EraseInitStruct.Page = FLASH_USER_PAGE;
	EraseInitStruct.NbPages = 1;

	if (HAL_FLASHEx_Erase(&EraseInitStruct, &PageError) != HAL_OK) {
		HAL_FLASH_Lock();
		return 0U;
	}

	HAL_StatusTypeDef prog_status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, FLASH_USER_START_ADDR, double_word);

	HAL_FLASH_Lock();
	return (prog_status == HAL_OK) ? 1U : 0U;
}

uint8_t kth7823_save_zero_to_flash(uint16_t offset)
{
	g_kth7823_offset = offset;
	uint64_t double_word = (uint64_t)offset;
	if (g_flash_phi_e_valid) {
		double_word |= ((uint64_t)g_flash_phi_e_offset << 16);
		double_word |= ((uint64_t)(g_flash_spienc_invert & 0x01U) << 32);
		double_word |= (FLASH_PHI_E_MAGIC << 40);
	}
	return kth7823_program_page63_doubleword(double_word);
}

uint8_t kth7823_save_phi_e_to_flash(uint16_t phi_e_offset, uint8_t invert_dir)
{
	g_flash_phi_e_offset  = phi_e_offset;
	g_flash_spienc_invert = (uint8_t)(invert_dir ? 1U : 0U);
	g_flash_phi_e_valid   = 1U;

	uint64_t double_word = (uint64_t)g_kth7823_offset;
	double_word |= ((uint64_t)g_flash_phi_e_offset << 16);
	double_word |= ((uint64_t)g_flash_spienc_invert << 32);
	double_word |= (FLASH_PHI_E_MAGIC << 40);
	return kth7823_program_page63_doubleword(double_word);
}

static void kth7823_short_delay(volatile uint32_t loops)
{
	while (loops-- > 0U) {
		__NOP();
	}
}

static void kth7823_flush_rx_fifo(void)
{
	while ((hspi1.Instance->SR & SPI_SR_FRLVL) != 0U) {
		(void)*(__IO uint8_t *)&hspi1.Instance->DR;
	}
	if ((hspi1.Instance->SR & SPI_SR_OVR) != 0U) {
		(void)hspi1.Instance->DR;
		(void)hspi1.Instance->SR;
	}
}

void kth7823_init(void)
{
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
	g_hall_fault_status         = HALL_FAULT_NONE;
	g_hall_fault_just_triggered = 0U;
	g_hall_data_valid           = 0U; /* 须至少完成一次有效非断线采样后才置位有效 */
	s_sensor_online             = 0U;
	s_no_fb_cnt                 = 0U;
	s_disc_cnt                  = 0U;
	s_jump_cnt                  = 0U;
	s_healthy_cnt               = 0U;
	s_first_sample_done         = 0U;
	s_last_valid_raw            = 0U;
	s_prev_raw                  = 0U;

	/* 上电读取 Flash 存储的标零偏置参数 */
	kth7823_read_flash_offset();
}

/**
 * @brief 将 SPI 采样的原始数据转换为实际角度 (0.0° ~ 360.0°，含零点标定偏置扣除与环形跳变处理)
 * @param raw_data 16位 SPI 采样原始数据 (0 ~ 65535)
 * @return float 转换后的角度值
 */
float kth7823_raw_to_angle(uint16_t raw_data)
{
	int32_t diff = (int32_t)raw_data - (int32_t)g_kth7823_offset;
	while (diff > 32767) diff -= 65536;
	while (diff < -32768) diff += 65536;
	g_hall_angle_deg = ((float)diff * KTH7823_FULL_SCALE_DEG) / KTH7823_FULL_SCALE_COUNTS;
	g_bend_angle = g_hall_angle_deg;
	return g_hall_angle_deg;
}

/**
 * @brief SPI 采样数据到角度转化函数 (别名)
 * @param raw_data 16位 SPI 采样原始数据 (0 ~ 65535)
 * @return float 转换后的角度值 (0.0° ~ 360.0°)
 */
float spi_data_to_angle(uint16_t raw_data)
{
	return kth7823_raw_to_angle(raw_data);
}

uint16_t kth7823_read(void)
{
	uint8_t tx[2] = {0x00, 0x00};
	uint8_t rx[2] = {0x00, 0x00};
	HAL_StatusTypeDef status;
	uint16_t raw_angle = 0U;
	uint8_t  new_fault = HALL_FAULT_NONE;
	uint8_t  sample_ok = 1U;
	
	/* 保证 SPI1 处于 KTH7823 模式 (CPOL=HIGH, CPHA=2EDGE) 并锁死 TMC 片选 */
	HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_SET);
	while (hspi1.Instance->SR & SPI_SR_BSY);
	CLEAR_BIT(hspi1.Instance->CR1, SPI_CR1_SPE);
	SET_BIT(hspi1.Instance->CR1, SPI_CR1_CPOL | SPI_CR1_CPHA);
	SET_BIT(hspi1.Instance->CR1, SPI_CR1_SPE);
	hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
	/* 等待 SCK 空闲高电平在长线束上稳定并清空残留 RX FIFO，防止首 bit 移位与错字节 */
	kth7823_short_delay(120U);
	kth7823_flush_rx_fifo();

	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET);
	kth7823_short_delay(60U); /* 片选建立时间 (t_CS_setup >= 1us) */
	status = HAL_SPI_TransmitReceive(&hspi1, tx, rx, sizeof(rx), 5);
	kth7823_short_delay(20U);
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
	
	/* 1. 检测霍尔传感器无反馈 (SPI 通信超时/失败) */
	if (status != HAL_OK)
	{
		(void)HAL_SPI_Abort(&hspi1);
		kth7823_flush_rx_fifo();
		sample_ok = 0U;
		s_healthy_cnt = 0U;
		g_hall_err_cnt++;
		if (s_no_fb_cnt < 255U) {
			s_no_fb_cnt++;
		}
		if (s_no_fb_cnt >= HALL_SPI_ERR_THRESHOLD) {
			new_fault |= HALL_FAULT_NO_FEEDBACK;
		}
	}
	else
	{
		s_no_fb_cnt = 0U;
		raw_angle = ((uint16_t)rx[0] << 8) | rx[1];

		/* 2. 断线检测: MISO 已配置内部上拉，真正断线读回 0xFFFF；0x0000 为合法 0° 物理角度，严禁误判断线 */
		if (raw_angle == 0xFFFFU)
		{
			sample_ok = 0U;
			s_healthy_cnt = 0U;
			g_hall_err_cnt++;
			if (s_disc_cnt < 255U) {
				s_disc_cnt++;
			}
			if (s_disc_cnt >= HALL_STUCK_ERR_THRESHOLD) {
				new_fault |= HALL_FAULT_DISCONNECT;
			}
		}
		else if (!s_sensor_online)
		{
			s_sensor_online = 1U;
			s_disc_cnt = 0U;
			s_prev_raw = raw_angle;
		}
		else
		{
			s_disc_cnt = 0U;

			/* 3. 检测霍尔传感器数据异常 (2ms 内单步物理不可能的突变 > 45°) */
			if (s_first_sample_done)
			{
				int16_t diff = (int16_t)(raw_angle - s_last_valid_raw);
				uint16_t abs_diff = (diff >= 0) ? (uint16_t)diff : (uint16_t)(-diff);
				if (abs_diff > HALL_JUMP_COUNT_THRESHOLD)
				{
					int16_t step_diff = (int16_t)(raw_angle - s_prev_raw);
					uint16_t abs_step = (step_diff >= 0) ? (uint16_t)step_diff : (uint16_t)(-step_diff);
					if (abs_step <= HALL_JUMP_COUNT_THRESHOLD)
					{
						s_jump_cnt = 0U;
					}
					else
					{
						sample_ok = 0U;
						g_hall_err_cnt++;
						if (s_jump_cnt < 255U) {
							s_jump_cnt++;
						}
						if (s_jump_cnt >= HALL_JUMP_ERR_THRESHOLD) {
							new_fault |= HALL_FAULT_DATA_ABNORMAL;
						}
					}
				}
				else
				{
					s_jump_cnt = 0U;
				}
			}
			s_prev_raw = raw_angle;
		}
	}

	/* 4. 更新故障锁存状态与数据有效性标志 (遵循 BRGL026: 拦截无效数据，保持最后有效角度) */
	if (new_fault != HALL_FAULT_NONE)
	{
		if ((g_hall_fault_status & new_fault) != new_fault) {
			g_hall_fault_just_triggered = 1U;
		}
		g_hall_fault_status |= new_fault;
		g_hall_data_valid = 0U;
	}
	else if (sample_ok)
	{
		s_last_valid_raw = raw_angle;
		s_first_sample_done = 1U;
		if (g_hall_fault_status == HALL_FAULT_NONE) {
			g_hall_data_valid = 1U;
			s_healthy_cnt = 0U;
		} else {
			/* 连续 HALL_RECOVERY_HEALTHY_CNT 次健康采样后允许自愈恢复 */
			if (s_healthy_cnt < 255U) {
				s_healthy_cnt++;
			}
			if (s_healthy_cnt >= HALL_RECOVERY_HEALTHY_CNT) {
				g_hall_fault_status = HALL_FAULT_NONE;
				g_hall_fault_just_triggered = 0U;
				g_hall_data_valid = 1U;
				s_healthy_cnt = 0U;
			}
		}
	}

	/* 仅在至少获得过一次有效采样后才换算物理角度，避免上电断线时用 0 减去 Flash 零偏算出假角度 */
	if (s_first_sample_done)
	{
		kth7823_raw_to_angle(s_last_valid_raw);
	}

	return s_last_valid_raw;
}

/**
 * @brief 零点标定/人工复位时校验霍尔传感器是否已恢复正常并清除故障 (遵循 BR-GL-063)
 */
void kth7823_clear_fault(void)
{
	s_no_fb_cnt = 0U;
	s_disc_cnt  = 0U;
	s_jump_cnt  = 0U;
	s_healthy_cnt = 0U;
	s_sensor_online = 0U;
	s_first_sample_done = 0U;
	g_hall_fault_status = HALL_FAULT_NONE;
	g_hall_fault_just_triggered = 0U;
	g_hall_data_valid = 0U; /* 复位后等待下一次有效采样再置位有效，防止断线状态被误放行 */
}

/**
 * @brief 在主循环上下文安全执行 KTH7823 零点标定 (带实时采样校验、Flash 落盘与立即归零)
 * @return 1U: 标定成功; 0U: 传感器无有效采样或 Flash 写入失败
 */
uint8_t kth7823_apply_zero_calib(void)
{
	kth7823_clear_fault();

	/* 最多尝试 3 次新鲜 SPI 采样，确保零偏来源于当前真实物理姿态 */
	uint8_t got_valid = 0U;
	for (uint8_t retry = 0U; retry < 3U; retry++) {
		g_hall_angle = kth7823_read();
		if (g_hall_data_valid && g_hall_fault_status == HALL_FAULT_NONE && g_hall_angle != 0xFFFFU) {
			got_valid = 1U;
			break;
		}
	}
	if (!got_valid) {
		return 0U;
	}

	uint8_t flash_ok = kth7823_save_zero_to_flash(g_hall_angle);
	/* 立即重算物理角度，确保 g_hall_angle_deg / g_bend_angle 立刻归 0.0f，绝不残留标零前的大偏移角 */
	s_last_valid_raw    = g_hall_angle;
	s_prev_raw          = g_hall_angle;
	s_sensor_online     = 1U;
	s_first_sample_done = 1U;
	g_hall_data_valid   = 1U;
	kth7823_raw_to_angle(g_hall_angle);
	return flash_ok;
}

/**
 * @brief 读取 SPI 原始数据并直接返回转换后的实际角度 (0.0° ~ 360.0°)
 * @return float 当前实际物理角度值 (单位: 度 °)
 */
float kth7823_read_angle(void)
{
	uint16_t raw = kth7823_read();
	return kth7823_raw_to_angle(raw);
}
