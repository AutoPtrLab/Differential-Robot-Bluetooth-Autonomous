#include "odometry.h"
#include "I2C_helper.h"
#include "config.h"

#include "math_helper.h"
#include "motor.h"
#include "msp430f5529.h"
#include "occupancy_grid.h"
#include "robot_info.h"
#include "trigonometry_helper.h"

#include <stdint.h>
//
// Left encoder 2.7
// Right encoder 1.6
//
//

volatile bool stop_robot = true;

// encoders

volatile int16_t _enc_left_cont = 0;
volatile int16_t _enc_right_cont = 0;

volatile int8_t enc_left_dir = 0;
volatile int8_t enc_right_dir = 0;
// gyroscope

q16_t _gyro_z_offset = 0;

q16_t debug_gyro = 0;

q16_t dist_debug = 0;
void config_odometry(void) {
    P1DIR &= ~(BIT6 | BIT1);

    P2DIR &= ~BIT7;
    P2REN |= BIT7;
    P2OUT |= BIT7;  // Pull up res
    P2SEL &= ~BIT7; //

    P1REN |= BIT6 | BIT1;    //
    P1OUT |= BIT6 | BIT1;    // Pull up res
    P1SEL &= ~(BIT6 | BIT1); // GPIO
    // clean int flags
    P1IFG &= ~(BIT6 | BIT1);
    P2IFG &= ~BIT7;

    P1IES |= BIT6 | BIT1;
    P2IES |= BIT7;

    // activate the interrupts
    P2IE |= BIT7;
    P1IE |= BIT6 | BIT1;

    // the configutration for the debug button

    config_I2C(); // configures the connection with the IMU

    // // we enable the MPU
    I2C_write_data(PWR_MGMT_1, 0); // we set the sleep to zero
    __delay_cycles(1000000);
    I2C_write_data(0x1B, 0x10);            // GYRO_CONFIG: ±1000°/s
    I2C_write_data(CONFIG_DIRECTION, 0x5); // setting the low-pass filter at the 10 Hz value

    _gyro_z_offset = set_gyro_offset(120);
}

// private function to filtrate the IMU signal(is giving peaks) using a median filter
q16_t get_filtered_gyro(void) {
    // static q16_t gyro_data[4] = {0, 0, 0, 0}; // array of past values
    // static uint8_t gyro_id = 0;               // index of the gyro data
    // // we get the raw data
    q16_t raw = get_gyro_z();
    raw = raw - _gyro_z_offset;

    // gyro_data[gyro_id] = raw;
    // gyro_id = (gyro_id + 1) & 3; // & 3 == % 4

    // temp array to make the modifications and not touching the original array
    // q16_t temp[4];
    // for (unsigned int i = 0; i < 4; i++) {
    // temp[i] = gyro_data[i];
    // }
    // bubble sort
    // for (unsigned int i = 0; i < 3; i++) {
    // for (unsigned int j = 0; j < 3 - i; j++) {
    // if (temp[j] > temp[j + 1]) {
    // q16_t aux = temp[j];
    // temp[j] = temp[j + 1];
    // temp[j + 1] = aux;
    // }
    // }
    // }
    // median of the array
    // q16_t filtered_val = (temp[1] + temp[2]) >> 1;
    q16_t filtered_val = raw;
    // dead zone to prevent small noise
    if (filtered_val < 200 && filtered_val > -200) {
        filtered_val = 0;
    }

    return filtered_val;
}
void update_odometry(RobotInfo *info, int16_t enc_left, int16_t enc_right) {

    static uint16_t prev_time = 0;
    static q16_t prev_ang_vel = 0;

    // calculate the delta time
    uint16_t current_time1, current_time2;
    do {
        current_time1 = TB0R;
        current_time2 = TB0R;
    } while (current_time1 != current_time2);

    uint16_t dt = current_time1 - prev_time; // delta time is in 1/32728 seconds
    prev_time = current_time1;

    q16_t ang_vel_q16 = get_filtered_gyro(); // filter the IMU signal

    info->ang_vel = ang_vel_q16; // we inform the robot info about the current velocity
    // trapezoidal integration
    q16_t avg_ang_vel = (prev_ang_vel + ang_vel_q16) >> 1;
    prev_ang_vel = ang_vel_q16;
    // DISTANCE CALCULATION

    // dx = enc_cont * mm_per_pulse
    // D = (dl+dr)/2
    q16_t dist_left = enc_left * Q16_PER_PULSE;   // distance the left wheel travels
    q16_t dist_right = enc_right * Q16_PER_PULSE; // distance the right wheel travels
    q16_t dist = (dist_left + dist_right) >>
                 1; // Distance in Q16 meters taking in reference to the rotation center

    // ANGULAR CALCULATION
    // rad = (dl - dr)/ (2*wheel_rot_center == wheel_wheel_dist)

    q16_t delta_theta_q16 = Q16_div(dist_right - dist_left, WHEEL_WHEEL_DIST_Q16);

    // since we want to pass from the Q16 rad to the bam representation (which is a normalization of
    // a circle between the values of a uint16_t ) we should first mulitply by 65536 and then divide
    // by 2PI (since is in radians) but since we are using q16 rads (65536 * rad) we only need to
    // divide by 2PI
    //
    // the 683565276 is the simplification of (1/2PI * 2^32) since we dont want to lose precision in
    // the division
    ang_unit delta_theta = (ang_unit)(((int64_t)delta_theta_q16 * INV_2PI_X2_32) >> 32);
    // calculation of the angle ( the + 16384 is to aporximate instead of truncate the values)
    q16_t gyro_delta_q16 = ((q16_t)(((int64_t)avg_ang_vel * (int64_t)dt) + 16384) >>
                            15); // divide by 2^15 since the time is scaled
    // q16_t gyro_delta_q16 = (q16_t)((int64_t)((int64_t)ang_vel_q16 * POSITION_UPDATE_MS) / 1000);
    ang_unit gyro_delta =
        (ang_unit)((((int64_t)gyro_delta_q16 * INV_2PI_X2_32) + (1LL << 31)) >> 32);
    // cast to int  so we can have negative numbers back and ca
    int16_t delta_gyr = (int16_t)gyro_delta;
    int16_t delta_enc = (int16_t)delta_theta;
    // complementary filter normalize for dividing by 1024
    int32_t mixed_delta = ((int32_t)delta_gyr * 1024) + ((int32_t)delta_enc * 0);

    // division by 1024
    int16_t fused_delta = (int16_t)((mixed_delta + 512) >> 10);
    // mid point aproximation of the angle
    ang_unit mid_angle = (ang_unit)(info->pose.ang + (fused_delta >> 1));
    // we calculate the new position before assigning the new angle
    info->pose.pos.x += Q16_mult(dist, Q16_cos(mid_angle));
    info->pose.pos.y += Q16_mult(dist, Q16_sin(mid_angle));
    // we sum the angle
    info->pose.ang = info->pose.ang + (ang_unit)fused_delta;
}
q16_t set_gyro_offset(uint8_t samples) {
    int64_t total = 0;
    for (uint8_t i = 0; i < samples; i++) {
        int32_t raw = get_gyro_z();
        if (raw > 30000 || raw < -30000) {
            i--;
            continue;
        }

        total += raw;
        __delay_cycles(6000);
    }
    return (q16_t)(total / samples);
}

//===========\
// ---ISR----
// ==========

#pragma vector = PORT1_VECTOR
__interrupt void port1_ISR(void) {

    if (P1IFG & BIT6) {
        _enc_right_cont += (int16_t)enc_right_dir;
        P1IES ^= BIT6;  // we toggle the flank selection so it detecs the rise and
                        // fall of the pulse
        P1IFG &= ~BIT6; // clean the int flag
    }
    if (P1IFG & BIT1) { // debug stop
        P1IFG &= ~BIT1;

        static uint16_t last_ticks = 0;
        uint16_t now = TB0R;
        if ((uint16_t)(now - last_ticks) > 7000) {
            stop_robot = !stop_robot;
            last_ticks = now;
        }
    }
}

#pragma vector = PORT2_VECTOR
__interrupt void port2_ISR(void) {
    if (P2IFG & BIT7) {

        _enc_left_cont += (int16_t)enc_left_dir;
        P2IES ^= BIT7;  // we toggle the flank selection so it detecs the rise and
                        // fall of the pulse
        P2IFG &= ~BIT7; // clean the int flag
    }
}

// #pragma vector = USCI_B0_VECTOR
// __interrupt void I2C_ISR() {
//     if (UCB0IFG & UCRXIFG) {
//     }
// }
