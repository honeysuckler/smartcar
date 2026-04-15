#ifndef MAZE_PLANNER_H
#define MAZE_PLANNER_H

#include "maze_types.h"

uint8_t maze_planner_bfs_shortest_path(
    const MazeMap *map,
    MazePoint start,
    MazePoint goal,
    MazePath *path
);

uint8_t maze_planner_deadend_fill(
    const MazeMap *map,
    MazePoint start,
    MazePoint goal,
    MazePath *path
);

uint16_t maze_planner_compress_to_commands(
    const MazePath *path,
    MazeDirection start_heading,
    MazeMotionCommand *commands,
    uint16_t command_capacity
);

#endif
