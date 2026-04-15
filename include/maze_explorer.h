#ifndef MAZE_EXPLORER_H
#define MAZE_EXPLORER_H

#include "maze_types.h"

typedef struct {
    MazeHandRule hand_rule;
    MazeLogicalPose pose;
    MazePoint stack[MAZE_MAX_PATH_LEN];
    uint16_t stack_depth;
    MazePoint pending_target;
    MazeDirection pending_dir;
    uint8_t has_pending_target;
    uint8_t pending_is_backtrack;
    uint8_t exit_found;
} MazeExplorer;

void maze_explorer_init(
    MazeExplorer *explorer,
    MazeMap *map,
    MazePoint start,
    MazeDirection start_heading,
    MazeHandRule hand_rule
);

void maze_explorer_update_map(
    MazeExplorer *explorer,
    MazeMap *map,
    const MazeCellObservation *obs
);

MazeMotionCommand maze_explorer_decide_next(
    MazeExplorer *explorer,
    MazeMap *map
);

void maze_explorer_commit_command(
    MazeExplorer *explorer,
    MazeMotionCommand cmd
);

uint8_t maze_explorer_is_finished(
    const MazeExplorer *explorer,
    const MazeMap *map
);

#endif
