# Conventions

## Code
- Python nodes: one `rclpy` Node class per script + `main()`; no type hints/docstrings; Turkish comments, log messages and some identifiers (e.g. `gercek_gidilen_yol`, `eski_konum`) — keep the surrounding language when editing.
- Planner files are copy-paste siblings (see `mem:hexapod_controller/core`); cross-cutting changes (CSV, drive logic, grid, target) must be applied to all four grid/sample planners.
- Joint naming in active model: `<coxa|femur|tibia>_joint_<RF|LF|RM|LM|RR|LR>`.

## Git (see docs/02_github_workflow.md)
- Canonical remote: github.com/seliimaydin/ROSpiderV02. Never push to `main`; branch + PR, squash-and-merge.
- Branch prefixes: `feat/ fix/ docs/ exp/ chore/` + short English kebab name.
- Conventional Commits in English, imperative, ≤72 chars: `type(scope): ...`; types feat/fix/docs/refactor/build/chore/test; common scope `planners`, `walker`.
- Stage files explicitly (no `git add .`); commit only your own result CSVs (`gorev_<user>.csv`, `planlama_<user>.csv`); no videos/rosbags (existing `src/*.mp4`, `src/*.pdf` are legacy).
