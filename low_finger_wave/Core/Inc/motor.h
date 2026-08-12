#ifndef _MOTOR_H_
#define _MOTOR_H_

#include "main.h"
#include <stdint.h>
#include "PID.h"

typedef struct {
    uint16_t last_angle;
    int32_t speed;
} MotorSpeed_t;

extern volatile float motor_real_rpm;

extern volatile uint8_t motor_target_enable;
extern volatile uint8_t motor_target_dir;
extern volatile uint8_t motor_target_value;

extern PIDController motor_pid;

void motor_pid_control(void);

void motor_enable(void);
void motor_disable(void);
void motor_set_pwm(uint16_t pwm);
void motor_set_dir(uint8_t dir);
int32_t motor_calc_speed(MotorSpeed_t *m, uint16_t current_angle, float dt);
void motor_check_timeout(void);

#endif

