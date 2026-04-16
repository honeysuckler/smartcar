#ifndef MAZE_SENSOR_H
#define MAZE_SENSOR_H

#include "maze_types.h"

typedef struct {
    uint16_t wall_threshold_mm;
    uint16_t open_threshold_mm;
    uint16_t emergency_front_mm;
    uint16_t side_safe_min_mm;
} MazeSensorConfig;

typedef struct {
    uint16_t left_mm;
    uint16_t left_front_mm;
    uint16_t front_mm;
    uint16_t front_right_mm;
    uint16_t right_mm;
    uint8_t left_exit;
    uint8_t front_exit;
    uint8_t right_exit;
    uint8_t valid;
} MazeSensorRawFrame;

typedef struct {
    uint8_t (*sample)(MazeSensorRawFrame *frame);
} MazeSensorDriver;

void maze_sensor_bind_driver(const MazeSensorDriver *driver);
void maze_sensor_set_config(const MazeSensorConfig *config);
void maze_sensor_update(void);
uint8_t maze_sensor_get_observation(MazeCellObservation *obs);
uint8_t maze_sensor_front_emergency(void);

#endif
