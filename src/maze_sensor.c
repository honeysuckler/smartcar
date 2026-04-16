#include "maze_sensor.h"

#include <string.h>

typedef struct {
    MazeSensorConfig config;
    MazeSensorDriver driver;
    MazeCellObservation latest;
} MazeSensorState;

static MazeSensorState g_maze_sensor;

static uint8_t maze_sensor_classify_wall(uint16_t mm, uint8_t previous_wall) {
    uint16_t wall_threshold = g_maze_sensor.config.wall_threshold_mm;
    uint16_t open_threshold = g_maze_sensor.config.open_threshold_mm;

    if (mm == 0u) {
        return previous_wall;
    }

    if (wall_threshold != 0u && open_threshold != 0u && open_threshold <= wall_threshold) {
        return (uint8_t)(mm <= wall_threshold);
    }

    if (wall_threshold != 0u && mm <= wall_threshold) {
        return 1u;
    }
    if (open_threshold != 0u && mm >= open_threshold) {
        return 0u;
    }

    return previous_wall;
}

static void maze_sensor_build_observation(
    const MazeSensorRawFrame *raw,
    MazeCellObservation *obs
) {
    obs->left_mm = raw->left_mm;
    obs->left_front_mm = raw->left_front_mm;
    obs->front_mm = raw->front_mm;
    obs->front_right_mm = raw->front_right_mm;
    obs->right_mm = raw->right_mm;

    obs->left_wall = maze_sensor_classify_wall(raw->left_mm, obs->left_wall);
    obs->front_wall = maze_sensor_classify_wall(raw->front_mm, obs->front_wall);
    obs->right_wall = maze_sensor_classify_wall(raw->right_mm, obs->right_wall);

    obs->left_exit = (uint8_t)(raw->left_exit && !obs->left_wall);
    obs->front_exit = (uint8_t)(raw->front_exit && !obs->front_wall);
    obs->right_exit = (uint8_t)(raw->right_exit && !obs->right_wall);
    obs->valid = raw->valid;
}

void maze_sensor_bind_driver(const MazeSensorDriver *driver) {
    memset(&g_maze_sensor.driver, 0, sizeof(g_maze_sensor.driver));
    if (driver != NULL) {
        g_maze_sensor.driver = *driver;
    }
}

void maze_sensor_set_config(const MazeSensorConfig *config) {
    memset(&g_maze_sensor.config, 0, sizeof(g_maze_sensor.config));
    if (config != NULL) {
        g_maze_sensor.config = *config;
    }
}

void maze_sensor_update(void) {
    MazeSensorRawFrame raw;

    memset(&raw, 0, sizeof(raw));
    if (g_maze_sensor.driver.sample == NULL || !g_maze_sensor.driver.sample(&raw) || !raw.valid) {
        g_maze_sensor.latest.valid = 0;
        return;
    }

    maze_sensor_build_observation(&raw, &g_maze_sensor.latest);
}

uint8_t maze_sensor_get_observation(MazeCellObservation *obs) {
    if (obs == NULL || !g_maze_sensor.latest.valid) {
        return 0;
    }

    *obs = g_maze_sensor.latest;
    return 1;
}

uint8_t maze_sensor_front_emergency(void) {
    if (!g_maze_sensor.latest.valid || g_maze_sensor.config.emergency_front_mm == 0u) {
        return 0;
    }

    if (g_maze_sensor.latest.front_mm == 0u) {
        return 0;
    }

    return (uint8_t)(g_maze_sensor.latest.front_mm <= g_maze_sensor.config.emergency_front_mm);
}
