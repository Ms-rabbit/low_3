#include "kth7823.h"

#define KTH7823_FULL_SCALE_COUNTS 65536.0f
#define KTH7823_FULL_SCALE_DEG    360.0f

uint16_t g_hall_angle;

void kth7823_init(void)
{
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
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
	return angle;
}