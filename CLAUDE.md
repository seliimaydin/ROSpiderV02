# CLAUDE.md

Behavioral guidelines to reduce common LLM coding mistakes, adapted from [multica-ai/andrej-karpathy-skills](https://github.com/multica-ai/andrej-karpathy-skills) (MIT). Project-specific rules are at the end.

**Tradeoff:** These guidelines bias toward caution over speed. For trivial tasks, use judgment.

## 1. Think Before Coding

**Don't assume. Don't hide confusion. Surface tradeoffs.**

Before implementing:
- State your assumptions explicitly. If uncertain, ask.
- If multiple interpretations exist, present them - don't pick silently.
- If a simpler approach exists, say so. Push back when warranted.
- If something is unclear, stop. Name what's confusing. Ask.

## 2. Simplicity First

**Minimum code that solves the problem. Nothing speculative.**

- No features beyond what was asked.
- No abstractions for single-use code.
- No "flexibility" or "configurability" that wasn't requested.
- No error handling for impossible scenarios.
- If you write 200 lines and it could be 50, rewrite it.

Ask yourself: "Would a senior engineer say this is overcomplicated?" If yes, simplify.

## 3. Surgical Changes

**Touch only what you must. Clean up only your own mess.**

When editing existing code:
- Don't "improve" adjacent code, comments, or formatting.
- Don't refactor things that aren't broken.
- Match existing style, even if you'd do it differently.
- If you notice unrelated dead code, mention it - don't delete it.

When your changes create orphans:
- Remove imports/variables/functions that YOUR changes made unused.
- Don't remove pre-existing dead code unless asked.

The test: Every changed line should trace directly to the user's request.

## 4. Goal-Driven Execution

**Define success criteria. Loop until verified.**

Transform tasks into verifiable goals, using the project's checks (Serena memory `task_completion`). The repo has no test suite or CI; do not set one up unless asked. When pure logic changes (path search cores, `world_to_grid`, IK math), a small pytest on a toy grid that needs no Gazebo is welcome: put it in `src/hexapod_controller/test/`.
- "Fix the walker" → "Robot reaches the goal in the sim, where it failed before"
- "Fix a path search bug" → "A small pytest reproduces it on a toy grid, then passes"
- "Change a planner" → "pytest passes and a greenhouse sim run reaches (0.3, -0.6) with a `gorev_<user>.csv` row appended"
- "Edit xacro/launch/yaml/C++" → "`colcon build --symlink-install` succeeds and the sim still starts"

For multi-step tasks, state a brief plan:
```
1. [Step] → verify: [check]
2. [Step] → verify: [check]
3. [Step] → verify: [check]
```

Strong success criteria let you loop independently. Weak criteria ("make it work") require constant clarification.

---

**These guidelines are working if:** fewer unnecessary changes in diffs, fewer rewrites due to overcomplication, and clarifying questions come before implementation rather than after mistakes.

## Project-Specific Guidelines

- Project knowledge lives in Serena memories (`.serena/memories/`); start from `core`. When architecture or workflow changes, update the affected memory in the same PR.
- ROS 2 Humble runs only inside the `rospider` distrobox container: build and run there, edit and use git on the host.
- The four planners in `src/hexapod_controller/` (`astar`, `dijkstra`, `dlite`, `rrtstar`; not `odom_brute_force.py`) share one skeleton, `planner_base.py` (map, safety, path following, planning thread, logging); each planner file holds only its search (`astar`, `dijkstra`, `DStarLite`, `rrt_star`) and `plan()`. Change shared behaviour in `planner_base.py`, not in a planner file. Keep the cores as in their papers (A*, Dijkstra, D* Lite: Koenig & Likhachev 2002; RRT*: Karaman & Frazzoli 2011) and keep `test_planner_cores.py` passing.
- Never run the C++ `hexapod_controller_node` together with `walker.py` in simulation.
- Git: no direct pushes to `main`; branch + PR. English Conventional Commits, proposed to the user before committing. Commit only your own result CSVs (`gorev_<user>.csv`, `planlama_<user>.csv`).
