#include "maze_map.h"

#include <string.h>

static MazeDirection maze_opposite_dir(MazeDirection dir) {
    return (MazeDirection)((dir + 2) % 4);
}

void maze_map_init(MazeMap *map, uint8_t width, uint8_t height, MazePoint start) {
    memset(map, 0, sizeof(*map));
    map->width = width;
    map->height = height;
    map->start = start;
    map->exit_cell.x = -1;
    map->exit_cell.y = -1;
    map->exit_dir = MAZE_DIR_NORTH;
    map->has_exit = 0;
}

uint8_t maze_map_in_bounds(const MazeMap *map, MazePoint p) {
    return p.x >= 0 && p.x < map->width && p.y >= 0 && p.y < map->height;
}

MazePoint maze_map_neighbor(MazePoint p, MazeDirection dir) {
    switch (dir) {
        case MAZE_DIR_NORTH:
            --p.y;
            break;
        case MAZE_DIR_EAST:
            ++p.x;
            break;
        case MAZE_DIR_SOUTH:
            ++p.y;
            break;
        case MAZE_DIR_WEST:
            --p.x;
            break;
        default:
            break;
    }
    return p;
}

MazeDirection maze_turn_left(MazeDirection dir) {
    return (MazeDirection)((dir + 3) % 4);
}

MazeDirection maze_turn_right(MazeDirection dir) {
    return (MazeDirection)((dir + 1) % 4);
}

MazeDirection maze_turn_back(MazeDirection dir) {
    return (MazeDirection)((dir + 2) % 4);
}

void maze_map_set_wall(MazeMap *map, MazePoint cell, MazeDirection dir, MazeWallState state) {
    MazePoint neighbor;

    if (!maze_map_in_bounds(map, cell)) {
        return;
    }

    map->cells[cell.y][cell.x].walls[dir] = state;
    neighbor = maze_map_neighbor(cell, dir);
    if (maze_map_in_bounds(map, neighbor)) {
        map->cells[neighbor.y][neighbor.x].walls[maze_opposite_dir(dir)] = state;
    }
}

MazeWallState maze_map_get_wall(const MazeMap *map, MazePoint cell, MazeDirection dir) {
    if (!maze_map_in_bounds(map, cell)) {
        return MAZE_WALL_BLOCKED;
    }
    return map->cells[cell.y][cell.x].walls[dir];
}

void maze_map_mark_visited(MazeMap *map, MazePoint cell) {
    MazeCell *maze_cell;

    if (!maze_map_in_bounds(map, cell)) {
        return;
    }

    maze_cell = &map->cells[cell.y][cell.x];
    maze_cell->visited = 1;
    if (maze_cell->visit_count < 255) {
        ++maze_cell->visit_count;
    }
}

void maze_map_mark_dead_end(MazeMap *map, MazePoint cell, uint8_t is_dead_end) {
    if (!maze_map_in_bounds(map, cell)) {
        return;
    }
    map->cells[cell.y][cell.x].dead_end = is_dead_end ? 1u : 0u;
}

uint8_t maze_map_is_fully_known(const MazeMap *map, MazePoint cell) {
    int dir;

    if (!maze_map_in_bounds(map, cell)) {
        return 0;
    }

    for (dir = 0; dir < 4; ++dir) {
        if (map->cells[cell.y][cell.x].walls[dir] == MAZE_WALL_UNKNOWN) {
            return 0;
        }
    }

    return 1;
}

uint8_t maze_map_unexplored_open_count(const MazeMap *map, MazePoint cell) {
    uint8_t count = 0;
    int dir;

    if (!maze_map_in_bounds(map, cell)) {
        return 0;
    }

    for (dir = 0; dir < 4; ++dir) {
        MazePoint neighbor;

        if (maze_map_get_wall(map, cell, (MazeDirection)dir) != MAZE_WALL_OPEN) {
            continue;
        }

        neighbor = maze_map_neighbor(cell, (MazeDirection)dir);
        if (!maze_map_in_bounds(map, neighbor)) {
            continue;
        }

        if (!map->cells[neighbor.y][neighbor.x].visited) {
            ++count;
        }
    }

    return count;
}
