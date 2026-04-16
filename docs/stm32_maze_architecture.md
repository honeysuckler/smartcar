# STM32 Maze Software Architecture

Companion hardware/software contract:

- `docs/stm32_maze_interface_contract.md`
- `docs/stm32_maze_parameter_checklist.md`

## Goal

Turn the current PC-side demo logic into a layered embedded design that can run on an STM32F103-based maze car.

The key split is:

- Platform layer: motors, encoders, MPU6050, ToF, EEPROM, Bluetooth
- Motion layer: move one cell, turn 90 degrees, stop safely
- Perception layer: convert raw distances into left/front/right wall observations
- Map and planner layer: update maze map, explore, plan shortest path, prune dead ends
- App state machine: orchestrate explore -> plan -> final run

## Recommended folder split

For a CubeMX project, map the files like this:

- `Core/Inc/maze_types.h`
- `Core/Inc/maze_map.h`
- `Core/Inc/maze_sensor.h`
- `Core/Inc/maze_motion.h`
- `Core/Inc/maze_explorer.h`
- `Core/Inc/maze_planner.h`
- `Core/Inc/maze_app.h`
- `Core/Src/maze_map.c`
- `Core/Src/maze_explorer.c`
- `Core/Src/maze_planner.c`
- `Core/Src/maze_app.c`

The hardware-specific implementations should live beside your existing BSP or driver files:

- `tof_driver.c`
- `imu_driver.c`
- `encoder_driver.c`
- `motor_driver.c`
- `eeprom_driver.c`
- `bluetooth_debug.c`

The glue layer can bind those board drivers into the maze modules through:

- `maze_sensor_bind_driver()`
- `maze_motion_bind_driver()`

## Data flow

1. Motion layer drives the car from one cell center to the next.
2. Once the car is stable at cell center, sensor layer samples all ToF channels.
3. Perception converts raw sensor readings into a `MazeCellObservation`.
4. Explorer updates the map and chooses the next motion command.
5. When the exit is found and exploration finishes, planner computes:
   - shortest path
   - optional dead-end pruning path
6. Final-run logic converts the path into turn/forward commands.

## Main runtime states

- `MAZE_APP_INIT`
- `MAZE_APP_WAIT_START`
- `MAZE_APP_MOVE_TO_CELL_CENTER`
- `MAZE_APP_SAMPLE_CELL`
- `MAZE_APP_UPDATE_MAP`
- `MAZE_APP_DECIDE_NEXT`
- `MAZE_APP_EXECUTE_TURN`
- `MAZE_APP_EXECUTE_FORWARD`
- `MAZE_APP_BACKTRACK`
- `MAZE_APP_PLAN_PATH`
- `MAZE_APP_FINAL_RUN`
- `MAZE_APP_DONE`
- `MAZE_APP_ERROR`

## What belongs to algorithm work

These parts can be implemented before full hardware integration:

- maze map representation
- visited / expanded / dead-end flags
- DFS or Tremaux exploration logic
- hand-rule priority policy
- BFS shortest path
- dead-end filling
- path-to-motion-command conversion
- state machine transitions

## What must be validated on real hardware

- wall/open thresholds for each ToF sensor
- center-of-cell detection
- one-cell travel distance
- heading hold during straight motion
- 90 degree turn accuracy
- exit confirmation conditions
- emergency stop thresholds

## Suggested integration order

1. Freeze common data types in `maze_types.h`
2. Implement map and planner modules on PC and unit-test them
3. Define hardware interfaces in `maze_sensor.h` and `maze_motion.h`
4. Port explorer to a step-by-step embedded state machine
5. Integrate real sensor observations
6. Tune motion primitives on the vehicle
7. Validate exploration on a simple corridor maze
8. Validate dead-end maze and final run

## Practical rule

The algorithm layer should never read raw peripherals directly.

It should only consume:

- `MazeCellObservation`
- motion completion state
- current logical pose

And it should only produce:

- next desired motion command
- map updates
- path outputs

This separation keeps the algorithm testable on PC and portable to STM32.
