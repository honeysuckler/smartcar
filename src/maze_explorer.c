#include "maze_explorer.h"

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

static MazeMotionCommand maze_command_to_face(MazeDirection current, MazeDirection target) {
    if (target == current) {
        return MAZE_CMD_FORWARD_ONE_CELL;
    }
    if (target == maze_turn_left(current)) {
        return MAZE_CMD_TURN_LEFT_90;
    }
    if (target == maze_turn_right(current)) {
        return MAZE_CMD_TURN_RIGHT_90;
    }
    return MAZE_CMD_TURN_BACK_180;
}

static MazeDirection maze_relative_dir(
    MazeDirection heading,
    MazeHandRule hand_rule,
    uint8_t priority_index
) {
    if (hand_rule == MAZE_HAND_LEFT) {
        if (priority_index == 0) {
            return maze_turn_left(heading);
        }
        if (priority_index == 1) {
            return heading;
        }
        return maze_turn_right(heading);
    }

    if (priority_index == 0) {
        return maze_turn_right(heading);
    }
    if (priority_index == 1) {
        return heading;
    }
    return maze_turn_left(heading);
}

void maze_explorer_init(
    MazeExplorer *explorer,
    MazeMap *map,
    MazePoint start,
    MazeDirection start_heading,
    MazeHandRule hand_rule
) {
    (void)map;

    memset(explorer, 0, sizeof(*explorer));
    explorer->hand_rule = hand_rule;
    explorer->pose.cell = start;
    explorer->pose.heading = start_heading;
    explorer->pose.at_cell_center = 1;
    explorer->stack[0] = start;
    explorer->stack_depth = 1;
    explorer->has_pending_target = 0;
    explorer->pending_is_backtrack = 0;
    explorer->exit_found = 0;
}

void maze_explorer_update_map(
    MazeExplorer *explorer,
    MazeMap *map,
    const MazeCellObservation *obs
) {
    MazePoint cell = explorer->pose.cell;
    MazeDirection heading = explorer->pose.heading;
    MazeDirection left = maze_turn_left(heading);
    MazeDirection right = maze_turn_right(heading);
    MazeDirection back = maze_turn_back(heading);

    if (!obs->valid) {
        return;
    }

    maze_map_mark_visited(map, cell);
    maze_map_set_wall(map, cell, heading, obs->front_wall ? MAZE_WALL_BLOCKED : MAZE_WALL_OPEN);
    maze_map_set_wall(map, cell, left, obs->left_wall ? MAZE_WALL_BLOCKED : MAZE_WALL_OPEN);
    maze_map_set_wall(map, cell, right, obs->right_wall ? MAZE_WALL_BLOCKED : MAZE_WALL_OPEN);

    if (explorer->stack_depth > 1) {
        maze_map_set_wall(map, cell, back, MAZE_WALL_OPEN);
    }

    if (obs->front_exit) {
        map->has_exit = 1;
        map->exit_cell = cell;
        map->exit_dir = heading;
        explorer->exit_found = 1;
    } else if (obs->left_exit) {
        map->has_exit = 1;
        map->exit_cell = cell;
        map->exit_dir = left;
        explorer->exit_found = 1;
    } else if (obs->right_exit) {
        map->has_exit = 1;
        map->exit_cell = cell;
        map->exit_dir = right;
        explorer->exit_found = 1;
    }

    if (maze_map_is_fully_known(map, cell) && maze_map_unexplored_open_count(map, cell) == 0) {
        map->cells[cell.y][cell.x].expanded = 1;
    }
}

MazeMotionCommand maze_explorer_decide_next(
    MazeExplorer *explorer,
    MazeMap *map
) {
    MazePoint current = explorer->pose.cell;
    MazeDirection heading = explorer->pose.heading;
    uint8_t priority_index;

    if (explorer->has_pending_target) {
        return maze_command_to_face(heading, explorer->pending_dir);
    }

    for (priority_index = 0; priority_index < 3; ++priority_index) {
        MazeDirection dir = maze_relative_dir(heading, explorer->hand_rule, priority_index);
        MazePoint next = maze_map_neighbor(current, dir);

        if (maze_map_get_wall(map, current, dir) != MAZE_WALL_OPEN) {
            continue;
        }
        if (!maze_map_in_bounds(map, next)) {
            continue;
        }
        if (map->cells[next.y][next.x].visited) {
            continue;
        }

        explorer->pending_target = next;
        explorer->pending_dir = dir;
        explorer->pending_is_backtrack = 0;
        explorer->has_pending_target = 1;
        return maze_command_to_face(heading, dir);
    }

    map->cells[current.y][current.x].expanded = 1;

    if (explorer->stack_depth > 1) {
        MazePoint next = explorer->stack[explorer->stack_depth - 2];
        MazeDirection dir = maze_direction_between(current, next);

        explorer->pending_target = next;
        explorer->pending_dir = dir;
        explorer->pending_is_backtrack = 1;
        explorer->has_pending_target = 1;
        return maze_command_to_face(heading, dir);
    }

    return MAZE_CMD_STOP;
}

void maze_explorer_commit_command(
    MazeExplorer *explorer,
    MazeMotionCommand cmd
) {
    if (cmd == MAZE_CMD_TURN_LEFT_90) {
        explorer->pose.heading = maze_turn_left(explorer->pose.heading);
        return;
    }
    if (cmd == MAZE_CMD_TURN_RIGHT_90) {
        explorer->pose.heading = maze_turn_right(explorer->pose.heading);
        return;
    }
    if (cmd == MAZE_CMD_TURN_BACK_180) {
        explorer->pose.heading = maze_turn_back(explorer->pose.heading);
        return;
    }
    if (cmd != MAZE_CMD_FORWARD_ONE_CELL || !explorer->has_pending_target) {
        return;
    }

    explorer->pose.cell = explorer->pending_target;
    explorer->pose.heading = explorer->pending_dir;
    explorer->pose.at_cell_center = 1;

    if (explorer->pending_is_backtrack) {
        if (explorer->stack_depth > 1) {
            --explorer->stack_depth;
        }
    } else if (explorer->stack_depth < MAZE_MAX_PATH_LEN) {
        explorer->stack[explorer->stack_depth++] = explorer->pending_target;
    }

    explorer->has_pending_target = 0;
    explorer->pending_is_backtrack = 0;
}

uint8_t maze_explorer_is_finished(
    const MazeExplorer *explorer,
    const MazeMap *map
) {
    MazePoint current = explorer->pose.cell;

    if (explorer->has_pending_target) {
        return 0;
    }

    if (explorer->stack_depth != 1) {
        return 0;
    }

    return maze_map_unexplored_open_count(map, current) == 0;
}
