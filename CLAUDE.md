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

Transform tasks into verifiable goals. This repo has no automated tests; do not add test infrastructure unless asked. Verify with the project's own checks instead (Serena memory `task_completion`):
- "Fix the walker" → "Robot reaches the goal in the sim, where it failed before"
- "Change a planner" → "`py_compile` passes and a sim run reaches (4, 4) with a CSV row appended"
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

- Project knowledge lives in Serena memories (`.serena/memories/`); start from `core`.
- ROS 2 Humble runs only inside the `rospider` distrobox container: build and run there, edit and use git on the host.
- The planner scripts in `src/hexapod_controller/` are copy-paste siblings: apply shared logic changes (CSV, driving, grid, target) to all of them.
- Never run the C++ `hexapod_controller_node` together with `walker.py` in simulation.
- Git: no direct pushes to `main`; branch + PR. English Conventional Commits, proposed to the user before committing. Commit only your own `algoritma_karsilastirma_<user>.csv`.
