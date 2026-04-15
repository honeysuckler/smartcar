#include "maze_app.h"

#include <string.h>

static void maze_app_enter_motion_state(MazeApp *app, MazeAppState state, MazeMotionCommand cmd) {
    app->state = state;
    app->active_command = cmd;
    app->motion_started = 0;
}

void maze_app_init(
    MazeApp *app,
    uint8_t width,
    uint8_t height,
    MazePoint start,
    MazeDirection start_heading,
    MazeHandRule hand_rule
) {
    memset(app, 0, sizeof(*app));
    maze_map_init(&app->map, width, height, start);
    maze_explorer_init(&app->explorer, &app->map, start, start_heading, hand_rule);
    app->state = MAZE_APP_INIT;
    app->active_command = MAZE_CMD_NONE;
}

void maze_app_start(MazeApp *app) {
    app->start_requested = 1;
}

static void maze_app_handle_motion_step(MazeApp *app, MazeAppState next_state_after_forward) {
    MazeMotionStatus status;

    if (!app->motion_started) {
        maze_motion_start(app->active_command);
        app->motion_started = 1;
        return;
    }

    status = maze_motion_poll();
    if (status == MAZE_MOTION_BUSY || status == MAZE_MOTION_IDLE) {
        return;
    }

    if (status == MAZE_MOTION_FAILED) {
        maze_motion_stop_now();
        app->state = MAZE_APP_ERROR;
        return;
    }

    maze_explorer_commit_command(&app->explorer, app->active_command);
    app->motion_started = 0;

    if (app->active_command == MAZE_CMD_FORWARD_ONE_CELL) {
        app->active_command = MAZE_CMD_NONE;
        app->state = next_state_after_forward;
    } else {
        app->active_command = MAZE_CMD_NONE;
        app->state = MAZE_APP_DECIDE_NEXT;
    }
}

void maze_app_step(MazeApp *app) {
    switch (app->state) {
        case MAZE_APP_INIT:
            app->state = MAZE_APP_WAIT_START;
            break;

        case MAZE_APP_WAIT_START:
            if (app->start_requested) {
                app->state = MAZE_APP_SAMPLE_CELL;
            }
            break;

        case MAZE_APP_SAMPLE_CELL:
            maze_sensor_update();
            if (!maze_sensor_get_observation(&app->last_observation)) {
                app->state = MAZE_APP_ERROR;
                break;
            }
            app->state = MAZE_APP_UPDATE_MAP;
            break;

        case MAZE_APP_UPDATE_MAP:
            maze_explorer_update_map(&app->explorer, &app->map, &app->last_observation);
            if (maze_explorer_is_finished(&app->explorer, &app->map)) {
                app->state = MAZE_APP_PLAN_PATH;
            } else {
                app->state = MAZE_APP_DECIDE_NEXT;
            }
            break;

        case MAZE_APP_DECIDE_NEXT: {
            MazeMotionCommand next_cmd = maze_explorer_decide_next(&app->explorer, &app->map);

            if (next_cmd == MAZE_CMD_STOP) {
                app->state = MAZE_APP_PLAN_PATH;
            } else if (next_cmd == MAZE_CMD_FORWARD_ONE_CELL) {
                if (app->explorer.pending_is_backtrack) {
                    maze_app_enter_motion_state(app, MAZE_APP_BACKTRACK, next_cmd);
                } else {
                    maze_app_enter_motion_state(app, MAZE_APP_EXECUTE_FORWARD, next_cmd);
                }
            } else {
                maze_app_enter_motion_state(app, MAZE_APP_EXECUTE_TURN, next_cmd);
            }
            break;
        }

        case MAZE_APP_EXECUTE_TURN:
            maze_app_handle_motion_step(app, MAZE_APP_DECIDE_NEXT);
            break;

        case MAZE_APP_EXECUTE_FORWARD:
            maze_app_handle_motion_step(app, MAZE_APP_SAMPLE_CELL);
            break;

        case MAZE_APP_BACKTRACK:
            maze_app_handle_motion_step(app, MAZE_APP_SAMPLE_CELL);
            break;

        case MAZE_APP_PLAN_PATH: {
            uint8_t shortest_ok;
            uint8_t pruned_ok;
            const MazePath *final_path;

            if (!app->map.has_exit) {
                app->state = MAZE_APP_ERROR;
                break;
            }

            shortest_ok = maze_planner_bfs_shortest_path(
                &app->map,
                app->map.start,
                app->map.exit_cell,
                &app->shortest_path
            );
            pruned_ok = maze_planner_deadend_fill(
                &app->map,
                app->map.start,
                app->map.exit_cell,
                &app->pruned_path
            );

            if (!shortest_ok) {
                app->state = MAZE_APP_ERROR;
                break;
            }

            app->use_pruned_path = pruned_ok ? 1u : 0u;
            final_path = app->use_pruned_path ? &app->pruned_path : &app->shortest_path;
            app->final_command_count = maze_planner_compress_to_commands(
                final_path,
                app->explorer.pose.heading,
                app->final_commands,
                (uint16_t)(MAZE_MAX_PATH_LEN * 2)
            );
            app->final_command_index = 0;
            app->active_command = MAZE_CMD_NONE;
            app->motion_started = 0;
            app->state = MAZE_APP_FINAL_RUN;
            break;
        }

        case MAZE_APP_FINAL_RUN:
            if (app->final_command_index >= app->final_command_count) {
                maze_motion_stop_now();
                app->state = MAZE_APP_DONE;
                break;
            }

            if (!app->motion_started) {
                app->active_command = app->final_commands[app->final_command_index];
                maze_motion_start(app->active_command);
                app->motion_started = 1;
                break;
            }

            switch (maze_motion_poll()) {
                case MAZE_MOTION_DONE:
                    app->motion_started = 0;
                    ++app->final_command_index;
                    break;
                case MAZE_MOTION_FAILED:
                    maze_motion_stop_now();
                    app->state = MAZE_APP_ERROR;
                    break;
                default:
                    break;
            }
            break;

        case MAZE_APP_MOVE_TO_CELL_CENTER:
        case MAZE_APP_DONE:
            break;

        case MAZE_APP_ERROR:
        default:
            maze_motion_stop_now();
            break;
    }
}

MazeAppState maze_app_get_state(const MazeApp *app) {
    return app->state;
}
