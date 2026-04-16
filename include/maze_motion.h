#ifndef MAZE_MOTION_H
#define MAZE_MOTION_H

#include "maze_types.h"

typedef enum {
    MAZE_MOTION_IDLE = 0,
    MAZE_MOTION_BUSY,
    MAZE_MOTION_DONE,
    MAZE_MOTION_FAILED
} MazeMotionStatus;

typedef struct {
    int16_t target_cell_mm;
    int16_t center_front_mm;
    int16_t turn_tolerance_deg_x10;
} MazeMotionConfig;

typedef struct {
    uint8_t (*start)(MazeMotionCommand cmd, const MazeMotionConfig *config);
    MazeMotionStatus (*poll)(MazeMotionCommand cmd, const MazeMotionConfig *config);
    void (*stop_now)(void);
} MazeMotionDriver;

void maze_motion_bind_driver(const MazeMotionDriver *driver);
void maze_motion_init(const MazeMotionConfig *config);
void maze_motion_start(MazeMotionCommand cmd);
MazeMotionStatus maze_motion_poll(void);
void maze_motion_stop_now(void);

#endif
