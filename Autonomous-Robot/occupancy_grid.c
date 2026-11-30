#include "occupancy_grid.h"
#include "bluetooth.h"
#include "config.h"
#include "distance_sensor.h"
#include "robot_info.h"
#include <stdint.h>

uint16_t _grid[GRID_SIZE][GRID_SIZE];
const uint16_t NIBBLE_MASK[4] = {0x000F, 0x00F0, 0x0F00, 0xF000};
const uint8_t NIBBLE_SHIFT[4] = {0, 4, 8, 12};

void send_mapgrid(const Pose2D *last_position) {

    while (!bt_tx_is_ready())
        ;

    bt_send_data(last_position, 10, START_BYTE_ODOMETRY);
    static uint8_t map_buffer[DATA_COUNT];
    // since the map despite being an array is continous in memory we can access
    // like a normal array , we only need to cast the pointer to the prper type
    const uint16_t *flat_grid = (const uint16_t *)_grid;

    const uint16_t total_elements = GRID_SIZE * GRID_SIZE; // 56 * 56
    const uint16_t elems_per_chunk =
        DATA_COUNT / 2; // since each position in the matrix is 16 bits, and we send 8bits

    for (uint16_t i = 0; i < total_elements; i += elems_per_chunk) {
        for (uint16_t j = 0; j < elems_per_chunk; j++) {
            uint16_t value = flat_grid[i + j];

            // little endian
            map_buffer[j * 2] = (uint8_t)(value);
            map_buffer[j * 2 + 1] = (uint8_t)(value >> 8);

            // waiting for the transmission flag
        }
        while (!bt_tx_is_ready())
            ;
        bt_send_data(map_buffer, DATA_COUNT, START_MAP_BYTE);
    }
}
void fill_occupancy_grid(const RobotInfo *info, const SensorDistances distances) {

    // if the robot is going to fast we dont calculate anything
    if (info->ang_vel >= MAX_ANG_VEL || info->ang_vel <= -MAX_ANG_VEL) {
        return;
    } // Firstly lets calculate the position in global coordinates of the obstacles, since the
    // distance sensors
    //  are position in the front {1,0} , the left { 0,1 } and the right { 0 , -1} in local
    //  coord of the robot we have to change the reference of the obstacles from local to global

    ang_unit robot_ang = info->pose.ang;
    Vec2 robot_vec = info->pose.pos;
    int16_t x = (int16_t)(robot_vec.x >> 13) + HALF_SIZE;
    int16_t y = (int16_t)(robot_vec.y >> 13) + HALF_SIZE;

    _update_cell(x, y, -15);

    if (distances.front_dist > MIN_DIST && distances.front_dist < MAX_DIST) {
        Vec2 front_obstacle =
            VEC_sum(&robot_vec,
                    &(Vec2){Q16_mult(distances.front_dist + FRONT_SENSOR_OFF, Q16_cos(robot_ang)),
                            Q16_mult(distances.front_dist + FRONT_SENSOR_OFF, Q16_sin(robot_ang))});
        obstacle_update(&robot_vec, &front_obstacle);
    } else if (distances.front_dist >= MAX_DIST) {

        Vec2 front_obstacle = VEC_sum(&robot_vec, &(Vec2){Q16_mult(MAX_DIST, Q16_cos(robot_ang)),
                                                          Q16_mult(MAX_DIST, Q16_sin(robot_ang))});
        no_obstacle_update(&robot_vec, &front_obstacle);
    }
    if (distances.left_dist < MAX_DIST && distances.left_dist > MIN_DIST) {
        Vec2 left_obstacle =
            VEC_sum(&robot_vec,
                    &(Vec2){Q16_mult(distances.left_dist + SIDE_SENSOR_OFF, -Q16_sin(robot_ang)),
                            Q16_mult(distances.left_dist + SIDE_SENSOR_OFF, Q16_cos(robot_ang))});
        obstacle_update(&robot_vec, &left_obstacle);
    } else if (distances.left_dist >= MAX_DIST) {

        Vec2 left_obstacle = VEC_sum(&robot_vec, &(Vec2){Q16_mult(MAX_DIST, -Q16_sin(robot_ang)),
                                                         Q16_mult(MAX_DIST, Q16_cos(robot_ang))});
        no_obstacle_update(&robot_vec, &left_obstacle);
    }
    if (distances.right_dist < MAX_DIST && distances.right_dist > MIN_DIST) {
        Vec2 right_obstacle = VEC_sum(
            &robot_vec,
            &(Vec2){Q16_mult(distances.right_dist + SIDE_SENSOR_OFF, Q16_sin(robot_ang)),
                    Q16_mult(-(distances.right_dist + SIDE_SENSOR_OFF), Q16_cos(robot_ang))});
        obstacle_update(&robot_vec, &right_obstacle);
    } else if (distances.right_dist >= MAX_DIST) {
        Vec2 right_obstacle = VEC_sum(&robot_vec, &(Vec2){Q16_mult(MAX_DIST, Q16_sin(robot_ang)),
                                                          Q16_mult(-MAX_DIST, Q16_cos(robot_ang))});
        no_obstacle_update(&robot_vec, &right_obstacle);
    }
}
