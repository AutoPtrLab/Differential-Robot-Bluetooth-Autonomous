#include "control.h"
// this distance is the maximum dist we want the obstacle to be able to interfere with the robot
#include "navigation.h"
#include "occupancy_grid.h"
#include "odometry.h"

#include "bluetooth.h"
#include "distance_sensor.h"

#include "robot_info.h"
#include "task_timer.h"

#include "motor.h"
#include "msp430f5529.h"
#include <stdint.h>

// foreground - background
// maybe add low power modes to optimize
void config_ports(void);
void init_variables(void);
//------------------------------------------------
// global variables that live the entire program
// ------------------------------------------------
static RobotInfo robot_info = {0};
static VelData desired_vel = {0, 0};
static Pose2D desired_pos = {{0, 0}, 0};
SensorDistances d;

void init_variables(void) {
    robot_info = default_robot_info();
    desired_vel = (VelData){0, 0};
    desired_pos = (Pose2D){(Vec2){0, 0}, 0};
    init_grid();
}

int main(void) {

    WDTCTL = WDTPW | WDTHOLD; // stop watchdog timer

    P1DIR |= BIT0;
    // P1OUT |= BIT0;
    P4DIR |= BIT7;
    P4OUT &= ~BIT7;
    config_ports();

    // Variables that live the entire program
    init_variables();
    // activate the global interruptions
    __bis_SR_register(GIE);
    // superLoop
    TB0CTL |= TBCLR;
    // variables that hold all the ticks
    // while (true) {
    mt_left_stop();
    //     mt_right_forward();
    // }
    while (true) {
        if (stop_robot) {
            robot_info.nav_state = NAV_STOP;
        }
        // configuration of the debug pin
        if (bt_has_message()) {
            bt_clear_flag();
            update_mt_with_bt(bt_get_data());
        }

        if (is_pos_update_ready_n_clean()) {
            static uint8_t global_planner_tick = 0;
            // variables that hold the prev value;
            static int16_t prev_left_encoder = 0;
            static int16_t prev_right_encoder = 0;
            // atomic read
            __disable_interrupt();
            int16_t left_encoder = enc_get_left();
            int16_t right_encoder = enc_get_right();
            __enable_interrupt();
            update_odometry(&robot_info, left_encoder - prev_left_encoder,
                            right_encoder - prev_right_encoder);

            prev_left_encoder = left_encoder;
            prev_right_encoder = right_encoder;

            fill_occupancy_grid(&robot_info, ds_get_dist());

            if (global_planner_tick == 0) {
                desired_pos = global_planer(&robot_info);
                global_planner_tick = 10;
            }
            // planning the next step
            desired_vel = local_planer(&robot_info, desired_pos);

            global_planner_tick--;
            debug_main_loop = false;
        }
        // navegation and control
        if (is_control_update_ready_n_clean() && robot_info.nav_state != NAV_GUIDED) {
            // variables that hold  the prev value;
            static int16_t prev_left_encoder = 0;
            static int16_t prev_right_encoder = 0;
            // atomic read
            __disable_interrupt();
            int16_t left_encoder = enc_get_left();
            int16_t right_encoder = enc_get_right();
            __enable_interrupt();

            update_control(desired_vel.linear_vel, desired_vel.ang_vel,
                           left_encoder - prev_left_encoder, right_encoder - prev_right_encoder);

            prev_left_encoder = left_encoder;
            prev_right_encoder = right_encoder;
        }
        if (is_bt_update_ready_n_clean()) {
            // sending the bluetooth data
            // d = ds_get_dist();
            // bt_send_data(&d, 12, START_BYTE_DISTANCES);
            bt_send_data(&robot_info.pose, 10, START_BYTE_ODOMETRY);
        }
    }
    return 0;
}

void config_ports(void) {
    config_mt();
    config_bt();
    config_ds();
    config_odometry();
    config_task_timer();
    P6DIR &= ~(BIT1 | BIT3);
    P6REN |= BIT1 | BIT3;
    P6OUT |= BIT1 | BIT3;
    P7DIR &= ~(BIT4);
    P7REN |= BIT4;
    P7OUT |= BIT4;
}
