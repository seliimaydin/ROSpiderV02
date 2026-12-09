# Task completion

No automated tests/lint. Verify manually, inside the container:
1. C++/xacro/launch/yaml/msg changed → `colcon build --symlink-install` must succeed (check affected pkgs), then `source install/setup.bash`.
2. xacro changed → `xacro src/hexapod_description/urdf/hexapod_model.xacro > /dev/null` parses.
3. Python planner/walker changed → at least `python3 -m py_compile <file>`; behaviour check = run the 3-terminal sim (`mem:suggested_commands`) and confirm robot reaches (4,4) and CSV row is appended.
4. Planner change meant to be shared → applied consistently to all sibling planners.
5. Docs in `docs/` that describe changed commands/behaviour updated (Turkish).
6. Propose an English Conventional Commit message; let the user approve before committing.
