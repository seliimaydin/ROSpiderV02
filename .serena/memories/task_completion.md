# Task completion

CI (`.github/workflows/ci.yml`, GitHub Actions) runs `colcon build` on all packages and pytest on every PR and every push to `main`; no lint, no Gazebo. A new build or test dependency must be added to its apt list. CI does not replace the checks below; verify inside the container:
1. C++/xacro/launch/yaml/msg changed → `colcon build --symlink-install` must succeed (check affected pkgs), then `source install/setup.bash`.
2. xacro changed → `xacro src/hexapod_description/urdf/hexapod_model.xacro > /dev/null` parses.
3. Python planner/walker changed → at least `python3 -m py_compile <file>`; behaviour check = run the 3-terminal sim (`mem:suggested_commands`) and confirm robot reaches the goal ((0.3,-0.6) in the greenhouse) and CSV row is appended.
4. Pure logic changed (search cores, `planner_base`, IK) → pytest on a toy grid, no Gazebo, in `src/hexapod_controller/test/`; run `python3 -m pytest src/hexapod_controller/test` in the container (planner modules import rclpy). `test_planner_cores.py` (cores vs literature, D* Lite == fresh A* under map changes) must pass.
5. Shared planner behaviour → change `planner_base.py` only.
6. Architecture/workflow changed → update affected Serena memories in the same PR.
7. Docs in `docs/` that describe changed commands/behaviour updated (Turkish).
8. Propose an English Conventional Commit message; let the user approve before committing.
