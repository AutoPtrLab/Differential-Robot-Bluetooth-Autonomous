// this file controls the motors via the orders of the navegation

// the order that the navegation can send
#ifndef CONTROL_H
#define CONTROL_H

#include "math_helper.h"
#include <stdbool.h>
#include <stdint.h>

// global variable defining the task timer

// receives the apprixmate PWM value
void update_control(int16_t linear_vel, int16_t ang_vel, int16_t left_enc, int16_t right_enc);

#endif // CONTROL_H
