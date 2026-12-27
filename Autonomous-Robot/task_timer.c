#include "task_timer.h"
#include "config.h"
#include "distance_sensor.h"
#include "msp430f5529.h"
#include "odometry.h"
#include "stdbool.h"

volatile bool debug_main_loop = false;

void config_task_timer() {
    TB0CTL = TBCLR | MC_2 | TBSSEL_1 | ID_0; // continous mode, 32 768 Hz,

    // activating the interruptions of the compare blocks

    // TB0CCTL0 |= CCIE;
    TB0CCTL1 |= CCIE;
    TB0CCTL2 |= CCIE;
    TB0CCTL3 |= CCIE;
    TB0CCTL4 |= CCIE;
    TB0CCTL5 |= CCIE;
    //  TB0CCTL6 |= CCIE;

    // cleaning the flags
    TB0CCTL0 &= ~CCIFG;
    TB0CCTL1 &= ~CCIFG;
    TB0CCTL2 &= ~CCIFG;
    TB0CCTL3 &= ~CCIFG;
    TB0CCTL4 &= ~CCIFG;
    TB0CCTL5 &= ~CCIFG;
    TB0CCTL6 &= ~CCIFG;
    //  settings of the frequency of the task

    // front sensor
    TB0CCR1 = FRONT_DS_CYCLES;
    // left right sensors
    TB0CCR2 = LEFT_RIGHT_DS_CYCLES;
    // position update
    TB0CCR3 = POSITION_UPDATE_CYCLES;
    // control update
    TB0CCR4 = CONTROL_UPDATE_CYCLES;
    // bt update
    TB0CCR5 = BT_UPDATE_CYCLES;
}

volatile bool _is_update_pos_ready = false;
volatile bool _is_update_control_ready = false;
volatile bool _is_update_bt_ready = false;
// ISR for the TB0CCR0
#pragma vector = TIMER0_B0_VECTOR
__interrupt void ISR(void) {}

// ISR for the rest of the Control registers
#pragma vector = TIMER0_B1_VECTOR
__interrupt void TIMER0_B1_ISR(void) {
    switch (__even_in_range(TB0IV, 14)) {
    case 2:
        TB0CCR1 += FRONT_DS_CYCLES;
        ds_trig_front();
        break;

    case 4:
        TB0CCR2 += LEFT_RIGHT_DS_CYCLES;
        ds_trig_left();
        ds_trig_right();
        break;

    case 6:
        TB0CCR3 += POSITION_UPDATE_CYCLES;
        debug_main_loop = true;
        _is_update_pos_ready = true;
        break;

    case 8:
        TB0CCR4 += CONTROL_UPDATE_CYCLES;
        _is_update_control_ready = true;
        break;

    case 10:
        TB0CCR5 += BT_UPDATE_CYCLES;
        _is_update_bt_ready = true;
        break;

    default:
        break;
    }
}
