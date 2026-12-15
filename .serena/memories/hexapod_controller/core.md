# hexapod_controller: Python planners + walker

Python scripts sit at package root (`src/hexapod_controller/*.py`), NOT installed by CMake; run directly with `python3`. Edits need no rebuild.

## walker.py (`HexapodAutonomousWalker`, node `autonomous_walker`)
- 10 Hz timer, two-phase tripod gait; open-loop, ignores magnitude of cmd_vel (only sign/threshold: |ang.z|>0.1 → turn in place, else fwd/back; both <0.01 → no publish).
- Output: JointTrajectory with 18 named joints, per leg [coxa, femur, tibia], order RF, LF, RM, LM, RR, LR (same as `phantomx_control.yaml`).
- Angles: femur + = down, tibia 0 = straight. Stance [±0.5, -0.33, 2.018] = body bottom 45 mm above ground, foot 65 mm out from coxa axis; lift raises femur to -0.68.

## Planners (one class per file, all share the same skeleton)
| file | class | algorithm |
|---|---|---|
| astar_planner.py | GolemStrategicPlanner | A* |
| dijkstra_planner.py | GolemDijkstraPlanner | Dijkstra |
| dlite_planner.py | GolemDStarLitePlanner | D* Lite |
| rrtstar_planner.py | GolemRRTStarVisual (+TreeNode) | RRT* (also publishes tree) |
| odom_brute_force.py | GolemMasterPlanner | reactive corridor check, no CSV |

Shared skeleton (keep consistent across files when changing one):
- Occupancy grid `res=0.1`, `width=200`, `offset=10.0` → world [-10,10] m; `world_to_grid`; obstacles from `scan_cb` with inflation; start cell neighborhood cleared before each plan.
- `target = (4.0, 4.0)` hard-coded per file; compare algorithms only with identical targets.
- `odom_cb` drives everything: integrates travelled distance (`gercek_gidilen_yol`; sums odom noise, so it is overstated (one run: 35.7 m for a ~12 m route); only in the printed summary/avg speed, not in the CSV), replans every `path_update_interval` (1 s) or when no path, then `execute_drive` (lookahead ≤5 cells; |err|>0.4 rad → rotate 0.8, else v=0.35, w=1.5*err; goal tolerance 0.4 m → prints summary once).
- Benchmark CSV is appended on EVERY `replan()` (not once per run): `algoritma_karsilastirma_<ROSPIDER_USER or USER>.csv`, relative to CWD, header `Algoritma,Hesaplama_Suresi_ms,Ziyaret_Edilen_Dugum,Yol_Uzunlugu_m`. Run planners from `src/hexapod_controller/` so the file lands in repo.
- `algoritma_karsilastirma.csv` (no suffix) = frozen legacy archive; planners no longer write it.
