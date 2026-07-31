#ifndef __HALL_H_
#define __HALL_H_

#include "spi.h"
#include "main.h"

#define FLASH_USER_START_ADDR   0x0801F800   // ?????????
#define FLASH_USER_PAGE         63           // ? 63 ?

extern uint16_t hall_angle;
extern uint8_t hall_calibrate_flag;
extern uint16_t hall_offset;

void hall_init(void);
uint16_t hall_read_angle(void);
void Write_Flash_Raw(uint16_t value);
void Read_Flash_Offset(void);


#endif
