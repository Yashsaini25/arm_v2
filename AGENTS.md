# Repository Agent Rules (`arm_v2_ws`)

These rules apply to every session, chat, and account working in `~/arm_v2_ws`.

## 1. Session Start
- Always read `PROJECT_STATUS.md` and `HANDOFF.md` at the start of a session before making any changes, so any fresh chat or account has full context on the current milestone, environment, and blockers.

## 2. Scope Guardrail
- **Never** modify, create, or delete files outside `~/arm_v2_ws`.
- **Never** commit `build/`, `install/`, `log/`, `__pycache__/`, `*.pyc`, `.DS_Store`, `.env`, or key/credential files.

## 3. After Every Task / Test Update
1. **Verify first**: Run the relevant build and validation commands (e.g., `colcon build --packages-select <pkg>`, `check_urdf`, launch/simulation/test checks) before committing.
2. **Update memory files**:
   - Overwrite `HANDOFF.md` with the latest state (`Last Updated`, `Current Milestone`, `Last Commit`, `Files Changed`, `Verified Behavior`, `Known Issues / Blockers`, `Exact Next Step`).
   - Update `PROJECT_STATUS.md` whenever milestones, architecture decisions, or environment details change.
3. **Commit & push only when clean**:
   - Only if verification passes and `git status` shows clean intended changes (no `build/`, `install/`, `log/`, or secrets), stage changes, commit with a conventional commit message (`feat:`, `fix:`, `docs:`, `test:`), and run `git push`.
   - If build or tests fail, **do NOT push** — instead record the exact failure and traceback in `HANDOFF.md`.

## 4. Mandatory Mentor Summary (`PASTE TO MENTOR`)
End every completed task response with a copy-pasteable fenced code block titled `PASTE TO MENTOR`:
- **BRIEF mode** (default for routine successful tasks): 5–8 bullet lines covering milestone, what changed, files touched, verification/build result, commit hash, and next step.
- **DETAILED mode** (required whenever there is an error, major architecture change, or simulation/hardware test result, OR whenever the user explicitly says `"detailed"` — and use BRIEF if the user explicitly says `"brief"`): include exact config snippets, joint/kinematics parameters, full error tracebacks (if any), and workspace/test metrics.
