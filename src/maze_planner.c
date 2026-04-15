#include "maze_planner.h"

#include "maze_map.h"

#include <string.h>

static int maze_point_equal(MazePoint a, MazePoint b) {
    return a.x == b.x && a.y == b.y;
}

static MazeDirection maze_direction_between(MazePoint from, MazePoint to) {
    int dir;

    for (dir = 0; dir < 4; ++dir) {
        if (maze_point_equal(maze_map_neighbor(from, (MazeDirection)dir), to)) {
            return (MazeDirection)dir;
        }
    }

    return MAZE_DIR_NORTH;
}

static uint8_t maze_bfs_with_mask(
    const MazeMap *map,
    MazePoint start,
    MazePoint goal,
    const uint8_t allowed[MAZE_MAX_H][MAZE_MAX_W],
    MazePath *path
) {
    MazePoint queue[MAZE_MAX_PATH_LEN];
    MazePoint prev[MAZE_MAX_H][MAZE_MAX_W];
    uint8_t visited[MAZE_MAX_H][MAZE_MAX_W];
    uint16_t head = 0;
    uint16_t tail = 0;
    int x;
    int y;

    path->length = 0;
    if (!maze_map_in_bounds(map, start) || !maze_map_in_bounds(map, goal)) {
        return 0;
    }

    if (allowed != NULL && (!allowed[start.y][start.x] || !allowed[goal.y][goal.x])) {
        return 0;
    }

    memset(visited, 0, sizeof(visited));
    for (y = 0; y < MAZE_MAX_H; ++y) {
        for (x = 0; x < MAZE_MAX_W; ++x) {
            prev[y][x].x = -1;
            prev[y][x].y = -1;
        }
    }

    queue[tail++] = start;
    visited[start.y][start.x] = 1;

    while (head < tail) {
        MazePoint cur = queue[head++];
        int dir;

        if (maze_point_equal(cur, goal)) {
            break;
        }

        for (dir = 0; dir < 4; ++dir) {
            MazePoint next;

            if (maze_map_get_wall(map, cur, (MazeDirection)dir) != MAZE_WALL_OPEN) {
                continue;
            }

            next = maze_map_neighbor(cur, (MazeDirection)dir);
            if (!maze_map_in_bounds(map, next) || visited[next.y][next.x]) {
                continue;
            }

            if (allowed != NULL && !allowed[next.y][next.x]) {
                continue;
            }

            visited[next.y][next.x] = 1;
            prev[next.y][next.x] = cur;
            queue[tail++] = next;
        }
    }

    if (!visited[goal.y][goal.x]) {
        return 0;
    }

    {
        MazePoint reverse_path[MAZE_MAX_PATH_LEN];
        uint16_t len = 0;
        MazePoint cur = goal;

        while (!maze_point_equal(cur, start) && len < MAZE_MAX_PATH_LEN) {
            reverse_path[len++] = cur;
            cur = prev[cur.y][cur.x];
        }
        reverse_path[len++] = start;

        while (len > 0) {
            path->points[path->length++] = reverse_path[--len];
        }
    }

    return 1;
}

uint8_t maze_planner_bfs_shortest_path(
    const MazeMap *map,
    MazePoint start,
    MazePoint goal,
    MazePath *path
) {
    return maze_bfs_with_mask(map, start, goal, NULL, path);
}

uint8_t maze_planner_deadend_fill(
    const MazeMap *map,
    MazePoint start,
    MazePoint goal,
    MazePath *path
) {
    uint8_t active[MAZE_MAX_H][MAZE_MAX_W];
    int x;
    int y;

    memset(active, 0, sizeof(active));
    for (y = 0; y < map->height; ++y) {
        for (x = 0; x < map->width; ++x) {
            active[y][x] = 1;
        }
    }

    while (1) {
        MazePoint round_cells[MAZE_MAX_PATH_LEN];
        uint16_t round_size = 0;

        for (y = 0; y < map->height; ++y) {
            for (x = 0; x < map->width; ++x) {
                MazePoint cell = {(int16_t)x, (int16_t)y};
                uint8_t degree = 0;
                int dir;

                if (!active[y][x] || maze_point_equal(cell, start) || maze_point_equal(cell, goal)) {
                    continue;
                }

                for (dir = 0; dir < 4; ++dir) {
                    MazePoint next;

                    if (maze_map_get_wall(map, cell, (MazeDirection)dir) != MAZE_WALL_OPEN) {
                        continue;
                    }

                    next = maze_map_neighbor(cell, (MazeDirection)dir);
                    if (maze_map_in_bounds(map, next) && active[next.y][next.x]) {
                        ++degree;
                    }
                }

                if (degree <= 1) {
                    round_cells[round_size++] = cell;
                }
            }
        }

        if (round_size == 0) {
            break;
        }

        for (x = 0; x < round_size; ++x) {
            active[round_cells[x].y][round_cells[x].x] = 0;
        }
    }

    return maze_bfs_with_mask(map, start, goal, active, path);
}

uint16_t maze_planner_compress_to_commands(
    const MazePath *path,
    MazeDirection start_heading,
    MazeMotionCommand *commands,
    uint16_t command_capacity
) {
    MazeDirection heading = start_heading;
    uint16_t count = 0;
    uint16_t i;

    if (path->length <= 1) {
        return 0;
    }

    for (i = 0; i + 1 < path->length; ++i) {
        MazeDirection move_dir = maze_direction_between(path->points[i], path->points[i + 1]);
        MazeMotionCommand turn_cmd = MAZE_CMD_NONE;

        if (move_dir == maze_turn_left(heading)) {
            turn_cmd = MAZE_CMD_TURN_LEFT_90;
        } else if (move_dir == maze_turn_right(heading)) {
            turn_cmd = MAZE_CMD_TURN_RIGHT_90;
        } else if (move_dir == maze_turn_back(heading)) {
            turn_cmd = MAZE_CMD_TURN_BACK_180;
        }

        if (turn_cmd != MAZE_CMD_NONE) {
            if (count >= command_capacity) {
                return count;
            }
            commands[count++] = turn_cmd;
            heading = move_dir;
        }

        if (count >= command_capacity) {
            return count;
        }
        commands[count++] = MAZE_CMD_FORWARD_ONE_CELL;
        heading = move_dir;
    }

    return count;
}
