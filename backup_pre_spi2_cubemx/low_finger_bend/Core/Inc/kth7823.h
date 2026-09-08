#ifndef _KTH7823_H_
#define _KTH7823_H_

#include "main.h"
#include "spi.h"

extern uint16_t g_hall_angle;

void kth7823_init(void);
uint16_t kth7823_read(void);

#endif