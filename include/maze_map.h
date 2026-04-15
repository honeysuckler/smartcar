#ifndef MAZE_MAP_H
#define MAZE_MAP_H

#include "maze_types.h"

void maze_map_init(MazeMap *map, uint8_t width, uint8_t height, MazePoint start);
uint8_t maze_map_in_bounds(const MazeMap *map, MazePoint p);
MazePoint maze_map_neighbor(MazePoint p, MazeDirection dir);
MazeDirection maze_turn_left(MazeDirection dir);
MazeDirection maze_turn_right(MazeDirection dir);
MazeDirection maze_turn_back(MazeDirection dir);
void maze_map_set_wall(MazeMap *map, MazePoint cell, MazeDirection dir, MazeWallState state);
MazeWallState maze_map_get_wall(const MazeMap *map, MazePoint cell, MazeDirection dir);
void maze_map_mark_visited(MazeMap *map, MazePoint cell);
void maze_map_mark_dead_end(MazeMap *map, MazePoint cell, uint8_t is_dead_end);
uint8_t maze_map_is_fully_known(const MazeMap *map, MazePoint cell);
uint8_t maze_map_unexplored_open_count(const MazeMap *map, MazePoint cell);

#endif
