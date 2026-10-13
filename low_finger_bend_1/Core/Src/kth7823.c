#include "kth7823.h"

#define KTH7823_FULL_SCALE_COUNTS 65536.0f
#define KTH7823_FULL_SCALE_DEG    360.0f

uint16_t g_hall_angle = 0;

/* 供 STM32CubeMonitor 实时观测波形的全局角度变量 (单位: 度 °) */
volatile float g_hall_angle_deg = 0.0f;
volatile float g_bend_angle = 0.0f;

void kth7823_init(void)
{
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
}

/**
 * @brief 将 SPI 采样的原始数据转换为实际角度 (0.0° ~ 360.0°)
 * @param raw_data 16位 SPI 采样原始数据 (0 ~ 65535)
 * @return float 转换后的角度值 (0.0° ~ 360.0°)
 */
float kth7823_raw_to_angle(uint16_t raw_data)
{
	g_hall_angle_deg = ((float)raw_data * KTH7823_FULL_SCALE_DEG) / KTH7823_FULL_SCALE_COUNTS;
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
	uint16_t angle=0;
	
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET);
	status = HAL_SPI_TransmitReceive(&hspi2, tx, rx, sizeof(rx), 2);
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
	
	if (status == HAL_OK)
	{
			angle = ((uint16_t)rx[0] << 8) | rx[1];
	}

	/* 自动转换为实际物理角度并更新全局变量，供 Monitor 实时观测波形 */
	kth7823_raw_to_angle(angle);

	return angle;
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