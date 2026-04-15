#ifndef MAZE_APP_H
#define MAZE_APP_H

#include "maze_explorer.h"
#include "maze_map.h"
#include "maze_motion.h"
#include "maze_planner.h"
#include "maze_sensor.h"

typedef struct {
    MazeAppState state;
    MazeMap map;
    MazeExplorer explorer;
    MazePath shortest_path;
    MazePath pruned_path;
    MazeCellObservation last_observation;
    MazeMotionCommand active_command;
    MazeMotionCommand final_commands[MAZE_MAX_PATH_LEN * 2];
    uint16_t final_command_count;
    uint16_t final_command_index;
    uint8_t start_requested;
    uint8_t motion_started;
    uint8_t use_pruned_path;
} MazeApp;

void maze_app_init(
    MazeApp *app,
    uint8_t width,
    uint8_t height,
    MazePoint start,
    MazeDirection start_heading,
    MazeHandRule hand_rule
);

void maze_app_start(MazeApp *app);
void maze_app_step(MazeApp *app);
MazeAppState maze_app_get_state(const MazeApp *app);

#endif
