# hexapod_controller: Python planners + walker

Python scripts sit at package root (`src/hexapod_controller/*.py`), NOT installed by CMake; run directly with `python3`. Edits need no rebuild.

## Gait: gait_core.py + walker.py
- `gait_core.py`: ROS-free reference for the gait the robot's microcontroller will run (firmware to be ported from it, so keep it math-only, no numpy/classes). Leg IK/FK from measured printed-robot geometry (coxa 30.49, femur 45.39, tibia-to-tip 73.1 mm, mounts as xacro), tripod gait with feet integrated in the body frame (stance feet stay fixed on the floor), raised-cosine swing arc, command limited to what `step_length` allows, settles to standing after a zero command.
- Params (roadmap names, tune ranges): `step_length` 0.03 [0.02-0.04], `step_height` 0.02 [0.015-0.025], `period` 0.8 s [0.6-1.2], `body_height` 0.045, `foot_reach` 0.065 → top speed 0.075 m/s, 0.50 rad/s. Planner commands (0.35 m/s, w=1.5*err) are scaled down to that.
- `walker.py` (`HexapodAutonomousWalker`, node `autonomous_walker`): ROS shell only. 50 Hz fixed-dt loop, reads vx, vy, wz from `/cmd_vel`, 0.3 s command watchdog → stop, publishes JointTrajectory (18 joints, one point at 20 ms). Gait params are ROS params (`--ros-args -p period:=1.0`).
- Joint order RF, LF, RM, LM, RR, LR, [coxa, femur, tibia] (= `phantomx_control.yaml`). Angles as xacro: coxa + = CCW, femur + = down, tibia 0 = straight; neutral stance ≈ [0, -0.33, 2.018]. Joint limits are model values until the robot's measured min-max table exists; servo zero/direction mapping belongs to the firmware's calibration table, not here.
- Tests: `test/test_gait_core.py` (pytest, no ROS): IK round trip on 1000 random points < 0.5 mm (roadmap criterion), standing pose, no NaN, stance feet do not slide, stop → standing.

## Planners (one class per file, all share the same skeleton)
| file | class | algorithm |
|---|---|---|
| astar_planner.py | GolemStrategicPlanner | A* |
| dijkstra_planner.py | GolemDijkstraPlanner | Dijkstra |
| dlite_planner.py | GolemDStarLitePlanner | D* Lite |
| rrtstar_planner.py | GolemRRTStarVisual (+TreeNode) | RRT* (also publishes tree) |
| odom_brute_force.py | GolemMasterPlanner | reactive corridor check, no CSV |

Shared skeleton (keep consistent across files when changing one):
- Map/goal settings are ROS params with greenhouse defaults: `resolution` 0.05, `map_size` 3.0 (→ `width`, `offset`=map_size/2), `inflation` 0.15 m, `min_scan_range` 0.1, `clear_radius` 0.15, `goal_tolerance` 0.1, `goal_x/goal_y` 0.3/-0.6; maze values in each file's comment and `docs/01_running_simulation.md`. `world_to_grid`; obstacles from `scan_cb` with inflation; start cell neighborhood cleared before each plan.
- Compare algorithms only with identical params. RRT* core is scaled to the greenhouse too: `step_size` 0.1, `search_radius` 0.25, goal connect ≤ step_size, samples within ±offset.
- `test/test_planner_grid.py` (needs rclpy, run in container): default grid covers the greenhouse and leaves a free band in a 0.45 m aisle.
- All four run on sim time (`use_sim_time` set in `__init__`): mission time and the 1 s replan interval follow Gazebo's clock.
- `odom_cb` drives everything: integrates travelled distance (`gercek_gidilen_yol`; /odom has 1 cm noise at 50 Hz, so it adds a segment only once the robot is ≥0.1 m from the last counted point: ~1% short, ±4% per run), replans every `path_update_interval` (1 s) or when no path, then `execute_drive` (lookahead ≤5 cells; |err|>0.4 rad → rotate 0.8, else v=0.35, w=1.5*err; `goal_tolerance` → prints summary once).
- Results, relative to CWD (run planners from `src/hexapod_controller/` so they land in repo), user = `ROSPIDER_USER` or `USER`:
  - `gorev_<user>.csv`, one row per mission via `write_mission_row`: `Deneme_ID,Zaman_Damgasi,Algoritma,Hedef_X,Hedef_Y,Basari,Toplam_Sure_s,Gidilen_Yol_m,Yeniden_Planlama,Medyan_Planlama_ms`. Written on arrival (Basari=1) or, in `main`'s `finally`, on SIGINT/Ctrl+C before arrival (Basari=0); `kill -9` writes nothing.
  - `planlama_<user>.csv`, one row per `replan()`: `Deneme_ID,Algoritma,Hesaplama_Suresi_ms,Ziyaret_Edilen_Dugum,Yol_Uzunlugu_m`. `Deneme_ID` = node start time `YYYYmmdd-HHMMSS`, links both files.
  - Stopwatch (`perf_counter`) covers only the search; Dijkstra/D* Lite cores return the explored set and `publish_explored` sends GridCells after the stopwatch.
- `src/hexapod_controller/eski_sonuclar/` = frozen legacy CSVs in the old format (wall-clock timing, one row per replan, no run id), renamed `<date>_<who>_<course>[_algo].csv`, described in its README.md; planners no longer write them.
- `test/test_planner_logging.py` (needs rclpy): fake noisy /odom walk to the goal → odometer within 10%, one Basari=1 mission row, plan rows share the run id.
