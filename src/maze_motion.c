#include "maze_motion.h"

#include <string.h>

typedef struct {
    MazeMotionConfig config;
    MazeMotionDriver driver;
    MazeMotionCommand active_command;
    MazeMotionStatus status;
} MazeMotionState;

static MazeMotionState g_maze_motion;

void maze_motion_bind_driver(const MazeMotionDriver *driver) {
    memset(&g_maze_motion.driver, 0, sizeof(g_maze_motion.driver));
    if (driver != NULL) {
        g_maze_motion.driver = *driver;
    }
}

void maze_motion_init(const MazeMotionConfig *config) {
    if (config != NULL) {
        g_maze_motion.config = *config;
    } else {
        memset(&g_maze_motion.config, 0, sizeof(g_maze_motion.config));
    }

    g_maze_motion.active_command = MAZE_CMD_NONE;
    g_maze_motion.status = MAZE_MOTION_IDLE;
}

void maze_motion_start(MazeMotionCommand cmd) {
    if (cmd == MAZE_CMD_NONE) {
        g_maze_motion.active_command = MAZE_CMD_NONE;
        g_maze_motion.status = MAZE_MOTION_IDLE;
        return;
    }

    if (cmd == MAZE_CMD_STOP) {
        maze_motion_stop_now();
        g_maze_motion.active_command = MAZE_CMD_STOP;
        g_maze_motion.status = MAZE_MOTION_DONE;
        return;
    }

    g_maze_motion.active_command = cmd;

    if (g_maze_motion.driver.start == NULL || !g_maze_motion.driver.start(cmd, &g_maze_motion.config)) {
        g_maze_motion.status = MAZE_MOTION_FAILED;
        return;
    }

    g_maze_motion.status = MAZE_MOTION_BUSY;
}

MazeMotionStatus maze_motion_poll(void) {
    if (g_maze_motion.status != MAZE_MOTION_BUSY) {
        return g_maze_motion.status;
    }

    if (g_maze_motion.driver.poll == NULL) {
        g_maze_motion.status = MAZE_MOTION_FAILED;
        return g_maze_motion.status;
    }

    g_maze_motion.status = g_maze_motion.driver.poll(
        g_maze_motion.active_command,
        &g_maze_motion.config
    );

    if (g_maze_motion.status == MAZE_MOTION_DONE || g_maze_motion.status == MAZE_MOTION_FAILED) {
        g_maze_motion.active_command = MAZE_CMD_NONE;
    }

    return g_maze_motion.status;
}

void maze_motion_stop_now(void) {
    if (g_maze_motion.driver.stop_now != NULL) {
        g_maze_motion.driver.stop_now();
    }

    g_maze_motion.active_command = MAZE_CMD_NONE;
    g_maze_motion.status = MAZE_MOTION_IDLE;
}
