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
- `odom_cb` drives everything: integrates travelled distance (`gercek_gidilen_yol`; sums odom noise, so it is overstated (one run: 35.7 m for a ~12 m route); only in the printed summary/avg speed, not in the CSV), replans every `path_update_interval` (1 s) or when no path, then `execute_drive` (lookahead ≤5 cells; |err|>0.4 rad → rotate 0.8, else v=0.35, w=1.5*err; `goal_tolerance` → prints summary once).
- Benchmark CSV is appended on EVERY `replan()` (not once per run): `algoritma_karsilastirma_<ROSPIDER_USER or USER>.csv`, relative to CWD, header `Algoritma,Hesaplama_Suresi_ms,Ziyaret_Edilen_Dugum,Yol_Uzunlugu_m`. Run planners from `src/hexapod_controller/` so the file lands in repo.
- `algoritma_karsilastirma.csv` (no suffix) = frozen legacy archive; planners no longer write it.
