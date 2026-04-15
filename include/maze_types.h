#ifndef MAZE_TYPES_H
#define MAZE_TYPES_H

#include <stdint.h>

#define MAZE_MAX_W 32
#define MAZE_MAX_H 32
#define MAZE_MAX_PATH_LEN (MAZE_MAX_W * MAZE_MAX_H)

typedef enum {
    MAZE_DIR_NORTH = 0,
    MAZE_DIR_EAST = 1,
    MAZE_DIR_SOUTH = 2,
    MAZE_DIR_WEST = 3
} MazeDirection;

typedef enum {
    MAZE_HAND_LEFT = 0,
    MAZE_HAND_RIGHT = 1
} MazeHandRule;

typedef enum {
    MAZE_WALL_UNKNOWN = 0,
    MAZE_WALL_OPEN = 1,
    MAZE_WALL_BLOCKED = 2
} MazeWallState;

typedef enum {
    MAZE_CMD_NONE = 0,
    MAZE_CMD_FORWARD_ONE_CELL,
    MAZE_CMD_TURN_LEFT_90,
    MAZE_CMD_TURN_RIGHT_90,
    MAZE_CMD_TURN_BACK_180,
    MAZE_CMD_STOP
} MazeMotionCommand;

typedef enum {
    MAZE_APP_INIT = 0,
    MAZE_APP_WAIT_START,
    MAZE_APP_MOVE_TO_CELL_CENTER,
    MAZE_APP_SAMPLE_CELL,
    MAZE_APP_UPDATE_MAP,
    MAZE_APP_DECIDE_NEXT,
    MAZE_APP_EXECUTE_TURN,
    MAZE_APP_EXECUTE_FORWARD,
    MAZE_APP_BACKTRACK,
    MAZE_APP_PLAN_PATH,
    MAZE_APP_FINAL_RUN,
    MAZE_APP_DONE,
    MAZE_APP_ERROR
} MazeAppState;

typedef struct {
    int16_t x;
    int16_t y;
} MazePoint;

typedef struct {
    MazePoint cell;
    MazeDirection heading;
    uint8_t at_cell_center;
} MazeLogicalPose;

typedef struct {
    uint16_t left_mm;
    uint16_t left_front_mm;
    uint16_t front_mm;
    uint16_t front_right_mm;
    uint16_t right_mm;
    uint8_t left_wall;
    uint8_t front_wall;
    uint8_t right_wall;
    uint8_t left_exit;
    uint8_t front_exit;
    uint8_t right_exit;
    uint8_t valid;
} MazeCellObservation;

typedef struct {
    MazeWallState walls[4];
    uint8_t visited;
    uint8_t expanded;
    uint8_t dead_end;
    uint8_t visit_count;
} MazeCell;

typedef struct {
    uint8_t width;
    uint8_t height;
    MazeCell cells[MAZE_MAX_H][MAZE_MAX_W];
    MazePoint start;
    MazePoint exit_cell;
    MazeDirection exit_dir;
    uint8_t has_exit;
} MazeMap;

typedef struct {
    MazePoint points[MAZE_MAX_PATH_LEN];
    uint16_t length;
} MazePath;

#endif
