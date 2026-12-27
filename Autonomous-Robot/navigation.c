
#include "navigation.h"
#include "distance_sensor.h"
#include "motor.h"
#include "msp430f5529.h"
#include "occupancy_grid.h"
#include "search_helper.h"

#include "math_helper.h"
#include "robot_info.h"
#include "trigonometry_helper.h"
#include <stdbool.h>
#include <stdint.h>
// this is a potencial_field_planner  (since we only have 3 sensors and the HC-SR04 cannot give the
// distance in a rect angle, it detects in a cone ,we asume the possible obstacle is perpedicular to
// de sensor)

q16_t linear_vel;
q16_t ang_vel;
q16_t ang;

// maximum value of the goal dist
#define MAX_GOAL_DIST FLOAT_TO_Q16(0.5)

// variable that activates when the BFS or the JPS fails and we need to generate our own destiny
#define PATROL_LIMIT 50
static bool force_patrol = false;

// function definition
static uint16_t find_patrol_goal(uint8_t curr_x, uint8_t curr_y);
static inline void nav_stop_routine(RobotInfo *info);
static inline void nav_stop_routine(RobotInfo *info);
static inline void nav_waypoint_routine(RobotInfo *info, Pose2D *desired_pose,
                                        const uint16_t *waypoints, uint8_t num_waypoints,
                                        uint8_t *curr_waypoint);
static inline void nav_exploring_routine(RobotInfo *info, Pose2D *desired_pose, uint16_t *waypoints,
                                         uint8_t *num_waypoints, uint8_t *curr_waypoint);
static inline void nav_home_routine(RobotInfo *info, Pose2D *desired_pose, uint16_t *waypoints,
                                    uint8_t *num_waypoints, uint8_t *curr_waypoint);
static inline void nav_guided_routine(RobotInfo *info);
// to check if the robot has not reached the waypoint in the adecuate
VelData local_planer(RobotInfo *info, Pose2D desired_position) {

    // desired_position.pos.x = INT_TO_Q16(-2);
    // desired_position.pos.y = INT_TO_Q16(0);

    // front bumber
    if ((P6IN & BIT1) == 0) {
        P1OUT ^= BIT0;
        Vec2 obstacle_vec =
            (Vec2){info->pose.pos.x + Q16_mult(Q16_cos(info->pose.ang), FLOAT_TO_Q16(0.08)),

                   info->pose.pos.y + Q16_mult(Q16_sin(info->pose.ang), FLOAT_TO_Q16(0.08))};

        obstacle_update(&info->pose.pos, &obstacle_vec);

        info->nav_state = NAV_EXPLORING;
        return (VelData){-25, 0};
    }
    // left bumper
    if ((P6IN & BIT3) == 0) {
        P1OUT ^= BIT0;
        return (VelData){0, -20};
    }
    // right bumbper
    if ((P7IN & BIT4) == 0) {
        P1OUT ^= BIT0;
        return (VelData){0, 20};
    }

    SensorDistances dists = ds_get_dist();

    if (dists.front_dist < FLOAT_TO_Q16(0.2)) {

        Vec2 obstacle_vec =
            (Vec2){info->pose.pos.x + Q16_mult(Q16_cos(info->pose.ang), FLOAT_TO_Q16(0.2)),

                   info->pose.pos.y + Q16_mult(Q16_sin(info->pose.ang), FLOAT_TO_Q16(0.2))};

        obstacle_update(&info->pose.pos, &obstacle_vec);

        info->nav_state = NAV_EXPLORING;
        return (VelData){0, (dists.left_dist > dists.right_dist) ? 25 : -25};
    }

    Vec2 total_force = VEC_ZERO();
    Vec2 goal_vec = VEC_sub(&desired_position.pos, &info->pose.pos);
    if (goal_vec.x > MAX_GOAL_DIST)
        goal_vec.x = MAX_GOAL_DIST;
    if (goal_vec.x < -MAX_GOAL_DIST)
        goal_vec.x = -MAX_GOAL_DIST;
    if (goal_vec.y > MAX_GOAL_DIST)
        goal_vec.y = MAX_GOAL_DIST;
    if (goal_vec.y < -MAX_GOAL_DIST)
        goal_vec.y = -MAX_GOAL_DIST;

    // if we have already reached the desired position in a certain range
    if (VEC_length_sq(&goal_vec) < 42949672) {

        info->reached_waypoint = true;
        return (VelData){0, 0};
    }
    Vec2 atractive_force = VEC_scalar_Q16_mut(&goal_vec, KATRACTIVE);
    total_force = VEC_sum(&total_force, &atractive_force);

    // we change the global vectors to local coordinates of the robot

    // Repulsive force in the laterals so the robot is not to close to the obstacles
    if (dists.left_dist < FLOAT_TO_Q16(0.08)) {

        Vec2 obstacle_vec = (Vec2){Q16_mult(Q16_cos(info->pose.ang + _90_DEG), FLOAT_TO_Q16(0.08)),
                                   Q16_mult(Q16_sin(info->pose.ang + _90_DEG), FLOAT_TO_Q16(0.08))};
        Vec2 repulsive_vec = VEC_scalar_Q16_mut(&obstacle_vec, INT_TO_Q16(-2));
        total_force = VEC_sum(&total_force, &repulsive_vec);
    }
    if (dists.right_dist < FLOAT_TO_Q16(0.08)) {

        Vec2 obstacle_vec = (Vec2){Q16_mult(Q16_cos(info->pose.ang - _90_DEG), FLOAT_TO_Q16(0.08)),
                                   Q16_mult(Q16_sin(info->pose.ang - _90_DEG), FLOAT_TO_Q16(0.08))};
        Vec2 repulsive_vec = VEC_scalar_Q16_mut(&obstacle_vec, INT_TO_Q16(-2));
        total_force = VEC_sum(&total_force, &repulsive_vec);
    }

    // change of the reference of global to local
    total_force = (Vec2){.x = Q16_mult(total_force.x, Q16_cos(info->pose.ang)) +
                              Q16_mult(total_force.y, Q16_sin(info->pose.ang)),
                         .y = Q16_mult(total_force.x, -Q16_sin(info->pose.ang)) +
                              Q16_mult(total_force.y, Q16_cos(info->pose.ang))};
    VelData data;
    q16_t lx = total_force.x, ly = total_force.y;
    if (lx <= 0) {
        data.linear_vel = 0;
        data.ang_vel = (ly < 0) ? -25 : 25;
    } else {
        data.linear_vel = lx >> 15;
        data.ang_vel = ly >> 15;
        if (data.linear_vel < 20)
            data.linear_vel = 20;
        if (data.linear_vel > 35)
            data.linear_vel = 35;
        if (data.ang_vel > 15)
            data.ang_vel = 15;
        if (data.ang_vel < -15)
            data.ang_vel = -15;
    }
    return data;
}

Pose2D global_planer(RobotInfo *info) {
    static uint16_t waypoints[MAX_WAYPOINTS];
    static uint8_t num_waypoints = 0;
    static uint8_t curr_waypoint = 0;
    // checks if the robot is stucked or cannot reached the current waypoint, in which case the
    // robot recalculates the route
    static uint8_t security_counter = 0;
    static uint8_t stuck_counter = 0;

    static int16_t last_cx = 0;
    static int16_t last_cy = 0;
    int16_t cx = (int16_t)(info->pose.pos.x >> 14);
    int16_t cy = (int16_t)(info->pose.pos.y >> 14);
    bool autonomous = (info->nav_state == NAV_WAYPOINT) || (info->nav_state == NAV_EXPLORING);
    if (!autonomous || cx != last_cx || cy != last_cy) { // ha avanzado
        last_cx = cx;
        last_cy = cy;
        stuck_counter = 0;
    } else if (++stuck_counter >= PATROL_LIMIT) {
        stuck_counter = 0;
        force_patrol = true;
        info->nav_state = NAV_EXPLORING;
    }

    Pose2D desired_pose = info->pose;

    switch (info->nav_state) {
    case NAV_WAYPOINT:

        if (++security_counter >= WAYPOINT_TIMEOUT) {
            info->nav_state = NAV_EXPLORING;
            break;
        }

        // if this is true we go to explore one againg since the current path apears to be
        // obstructed
        nav_waypoint_routine(info, &desired_pose, waypoints, num_waypoints, &curr_waypoint);
        break;

    case NAV_EXPLORING:
        security_counter = 0;
        mt_stop();
        nav_exploring_routine(info, &desired_pose, waypoints, &num_waypoints, &curr_waypoint);
        break;

    case NAV_HOME:
        nav_home_routine(info, &desired_pose, waypoints, &num_waypoints, &curr_waypoint);
        break;

    case NAV_GUIDED:
        nav_guided_routine(info);
        break;

    case NAV_STOP:
        nav_stop_routine(info);
        break;
    }

    return desired_pose;
}
static inline void nav_stop_routine(RobotInfo *info) {

    mt_stop();

    P2DIR &= ~BIT1;
    P2REN |= BIT1;
    // pullup
    P2OUT |= BIT1;

    // green led
    P4DIR |= BIT7;
    P4OUT |= BIT7;

    while (stop_robot) {
        if ((P2IN & BIT1) == 0) {
            __delay_cycles(20000);
            if ((P2IN & BIT1) == 0) {
                send_mapgrid(&info->pose);
                while ((P2IN & BIT1) == 0 && stop_robot) {
                }
                __delay_cycles(20000);
            }
        }
    }
    P4OUT &= ~BIT7;
    info->nav_state = NAV_EXPLORING;
}
static uint16_t next_random(void) {
    static uint16_t r = 0xACE1;
    r ^= r << 7;
    r ^= r >> 9;
    r ^= r << 8;
    return r;
}
static uint16_t find_patrol_goal(uint8_t curr_x, uint8_t curr_y) {
    for (uint8_t i = 0; i < 100; i++) {
        uint8_t x = 1 + next_random() % (GRID_SIZE - 2);
        uint8_t y = 1 + next_random() % (GRID_SIZE - 2);
        uint16_t cell = _grid[y][x];
        int16_t dx = (int16_t)x - curr_x;
        int16_t dy = (int16_t)y - curr_y;

        if ((cell & 0x8888) != 0x8888 && cell != 0x7777 && dx * dx + dy * dy > 16) {
            return ((uint16_t)x << 8) | y;
        }
    }
    return 0xFFFF;
}
static inline void nav_waypoint_routine(RobotInfo *info, Pose2D *desired_pose,
                                        const uint16_t *waypoints, uint8_t num_waypoints,
                                        uint8_t *curr_waypoint) {
    if (info->reached_waypoint) {
        info->reached_waypoint = false;
        (*curr_waypoint)++;

        if (*curr_waypoint >= num_waypoints) {
            info->nav_state = NAV_EXPLORING;
            return;
        }
    }

    desired_pose->pos.x =
        (((q16_t)(uint8_t)(waypoints[*curr_waypoint] >> 8) - (GRID_SIZE / 2)) << 14) +
        ((q16_t)1 << 13);
    desired_pose->pos.y =
        (((q16_t)(uint8_t)(waypoints[*curr_waypoint]) - (GRID_SIZE / 2)) << 14) + ((q16_t)1 << 13);
}

static inline void nav_exploring_routine(RobotInfo *info, Pose2D *desired_pose, uint16_t *waypoints,
                                         uint8_t *num_waypoints, uint8_t *curr_waypoint) {
    if (info->going_home) {
        stop_robot = true;
        info->going_home = false;
        return;
    }

    *curr_waypoint = 0;
    *num_waypoints = 0;

    int16_t raw_gx = (int16_t)(info->pose.pos.x >> 14) + (GRID_SIZE / 2);
    int16_t raw_gy = (int16_t)(info->pose.pos.y >> 14) + (GRID_SIZE / 2);

    if (raw_gx < 0)
        raw_gx = 0;
    else if (raw_gx >= GRID_SIZE)
        raw_gx = GRID_SIZE - 1;

    if (raw_gy < 0)
        raw_gy = 0;
    else if (raw_gy >= GRID_SIZE)
        raw_gy = GRID_SIZE - 1;

    uint8_t grid_pos_x = (uint8_t)raw_gx;
    uint8_t grid_pos_y = (uint8_t)raw_gy;
    uint16_t dst_pos = BFS_frontier_search(_grid, grid_pos_x, grid_pos_y);

    // if there was no frontier to look at
    if (dst_pos == 0xFFFF || force_patrol) {
        dst_pos = find_patrol_goal(grid_pos_x, grid_pos_y);
        force_patrol = false;
    }
    uint8_t dst_x = (uint8_t)(dst_pos >> 8);
    uint8_t dst_y = (uint8_t)(dst_pos);
    if (dst_pos != 0xFFFF) {
        *num_waypoints = JPS_find_path(_grid, grid_pos_x, grid_pos_y, dst_x, dst_y, waypoints);
    }

    if (*num_waypoints == 0) {
        uint16_t r = next_random();
        int16_t x = grid_pos_x + ((r & 1) ? 2 : -2);
        int16_t y = grid_pos_y + ((r & 2) ? 2 : -2);
        if (x < 1 || x > GRID_SIZE - 2)
            x = GRID_SIZE / 2;
        if (y < 1 || y > GRID_SIZE - 2)
            y = GRID_SIZE / 2;
        waypoints[0] = ((uint16_t)x << 8) | (uint16_t)y;
        *num_waypoints = 1;
    }

    info->reached_waypoint = false;
    info->nav_state = NAV_WAYPOINT;
    *curr_waypoint = (*num_waypoints > 1) ? 1 : 0;

    desired_pose->pos.x =
        (((q16_t)(uint8_t)(waypoints[*curr_waypoint] >> 8) - (GRID_SIZE / 2)) << 14) +
        ((q16_t)1 << 13);
    desired_pose->pos.y =
        (((q16_t)(uint8_t)(waypoints[*curr_waypoint]) - (GRID_SIZE / 2)) << 14) + ((q16_t)1 << 13);
}

static inline void nav_home_routine(RobotInfo *info, Pose2D *desired_pose, uint16_t *waypoints,
                                    uint8_t *num_waypoints, uint8_t *curr_waypoint) {
    int16_t raw_gx = (int16_t)(info->pose.pos.x >> 14) + (GRID_SIZE / 2);
    int16_t raw_gy = (int16_t)(info->pose.pos.y >> 14) + (GRID_SIZE / 2);

    if (raw_gx < 0)
        raw_gx = 0;
    else if (raw_gx >= GRID_SIZE)
        raw_gx = GRID_SIZE - 1;

    if (raw_gy < 0)
        raw_gy = 0;
    else if (raw_gy >= GRID_SIZE)
        raw_gy = GRID_SIZE - 1;

    uint8_t grid_pos_x = (uint8_t)raw_gx;
    uint8_t grid_pos_y = (uint8_t)raw_gy;

    *num_waypoints =
        JPS_find_path(_grid, grid_pos_x, grid_pos_y, GRID_SIZE / 2, GRID_SIZE / 2, waypoints);

    if (*num_waypoints == 0) {
        return;
    }

    info->reached_waypoint = false;
    info->nav_state = NAV_WAYPOINT;
    *curr_waypoint = (*num_waypoints > 1) ? 1 : 0;

    desired_pose->pos.x =
        (((q16_t)(uint8_t)(waypoints[*curr_waypoint] >> 8) - (GRID_SIZE / 2)) << 14) +
        ((q16_t)1 << 13);
    desired_pose->pos.y =
        (((q16_t)(uint8_t)(waypoints[*curr_waypoint]) - (GRID_SIZE / 2)) << 14) + ((q16_t)1 << 13);

    info->going_home = true;
}

static inline void nav_guided_routine(RobotInfo *info) {
    P2DIR &= ~BIT1;
    P2REN |= BIT1;
    P2OUT |= BIT1;

    if ((P2IN & BIT1) == 0) {
        info->nav_state = NAV_HOME;
    }
}
