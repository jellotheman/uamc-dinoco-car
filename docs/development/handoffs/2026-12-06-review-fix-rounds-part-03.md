# Review fix rounds — continuation after Round 4 and Basic bypass fix

**2026-12-06 · UAMC v2.** Read [Part 1](2026-12-05-review-fix-rounds-part-01.md) and [Part 2](2026-12-06-review-fix-rounds-part-02.md) for the earlier rounds and Chief of Staff workflow. This note supersedes Part 2's “Round 4 next” instructions.

## Next task and authority

The operator wants the next session to run **Round 5 (Firmware, finding 5)** with the same Chief of Staff procedure, leaving changes unstaged for checkpointing unless asked to commit. No push. **Round 5 pairs the two pieces of finding 5 (Small decoder fix + Medium bus-retry state and repeatable host test harness).** Do not begin **Round 6** (finding 7, Run control B) without checking in with the operator after Round 5. No physical actuation, vehicle wiring, or bench hardware testing; host tests, `arduino-cli` compilation, and ROS/scorer regression checks are in scope.

## Gather context before acting

1. Work in the existing WSL Ubuntu 24.04 checkout at `$HOME/projects/uamc-v2` on `v2` (ROS workspace `ros2_ws/`). Run `git rev-parse --show-toplevel`, `git status --short --branch`, `git log --oneline -5`, and `git diff --stat`. Read root `AGENTS.md`, `README.md`, `docs/README.md`, and `docs/design/README.md`. Preserve unrelated changes. Never scan `/` or `/mnt/*`; time-box shell commands.
2. Read [Part 1](2026-12-05-review-fix-rounds-part-01.md), [Part 2](2026-12-06-review-fix-rounds-part-02.md), and `docs/development/plans/2026-12-05-thermo-nuclear-review-fixes.md`. In `docs/development/reviews/2026-12-05-v2-thermo-nuclear-review.md`, read finding **5** in full; its **Possible fix** bullets are the worker's spec. Read `docs/wiki/index.md` and follow its Round 4 and Basic bypass links (`2026-12-06-review-fix-round-4-launch.md`, `2026-12-06-basic-bypass-freshness-diagnosis.md`, `2026-12-06-basic-bypass-live-evidence.md`) for the dated evidence and decisions.
3. For Firmware context, read `ros2_ws/src/README.md`, `ros2_ws/src/uamc_firmware/README.md`, and `docs/development/plans/2026-12-05-dinoco-esp32-sensor-streams.md`. Re-read the actual firmware and decoder sources before briefing the worker: `ros2_ws/src/uamc_firmware/dinoco_esp32/dinoco_esp32.ino` and `ros2_ws/src/uamc_firmware/capture.py`. Check `arduino-cli` availability and installed ESP32 core (`3.3.7` per the fix plan) before briefing. Check documented firmware build and capture commands against the files.

## Where the work stands (verify at session start)

- At handoff, `v2` is at **`eee6136`** (11 commits ahead of `origin/v2`), with Rounds 1–4 and the Basic bypass live-evidence fix all committed locally:
  - `83c4e60` — `fix(mission): report the confirmed terminal run outcome` (Round 3, finding 3 ☑)
  - `b8e8cf5` — `fix(launch): lock replay domain and enforce session precedence` (Round 4, findings 4 & 8 ☑)
  - `eee6136` — `fix(mission): separate Basic bypass departure proof from live evidence` (follow-up fix + tests + wiki/docs)
- **Baseline at `eee6136`:**
  - `./scripts/verify-jazzy.sh`: **9 packages built, 249 Colcon test entries, 0 errors, failures, or skips** (verified at `/tmp/uamc-jazzy.LUqIHg3c`).
  - Live Basic simulation (`basic_smoke.py` + `score_basic`): `nominal` (`5.4802 m`) and `uncertain` (`5.482 m`) completed at measured standstill and passed all 29 `score_basic` checks.
  - Archived scorer regression (`scorer_regression compare` against `/tmp/uamc-round4-supervisor.MGgGyQ/checkpoint.json` if still present, or recapture at `eee6136` using `docs/guides/scorer-regression.md` if `/tmp` was cleared): **12 Basic and 1 Qualification**, all PASS with identical reports.
- **Uncommitted at handoff:** Only the handoff chain (`docs/development/handoffs/README.md`, `2026-12-06-review-fix-rounds-part-02.md`, and this `part-03` note) unless committed separately.

## Run Round 5 with Chief of Staff

1. **Use Chief of Staff as the operating procedure, not just a delegation call.** Keep one fresh native `worker` active for Round 5 and retain acceptance, decisions, and publication in the parent. Brief only **finding 5**, with the review's *Possible fix* bullets, current code map (`dinoco_esp32.ino`, `capture.py`), constraints (keep the two clocks, checksums, missed-sample detection, actuator output disabled by default, optional bench build, no physical vehicle tests), and expected verification. Use an async launch with `options: { timeoutMs: 5400000 }`. One writer per worktree; worker leaves changes unstaged and does not commit or push. Answer blocking questions via `subagent_supervisor`. Native completion wakes the session; do not sleep, poll, or call `bg_wait` for it.
2. **Subagent model selection:** Choose the best available model in the current provider with appropriate intelligence and thinking level, tending to match the main conversation's model and thinking level (for low-cost read-only verification/sanity checks, a lower thinking level on that same current-provider model works well). Do not use Terra models or providers whose quota/usage limit is exhausted; inspect `subagent({ action: "models" })` first and pass an exact `provider/id`. On failure, stop, report the exact error and worktree state, and use the supported recovery path rather than switching to an external CLI.
3. **Discriminating tests for Round 5:**
   - **Decoder first (Small):** `capture.py` must clear its own wheel baseline on error and save a new baseline only after validating that the angle agrees with the change in counts (test direct decoder calls, invalid input, clock resets, missed samples, encoder wrap).
   - **Firmware bus-retry state + host harness (Medium):** Use one state to manage `Wire.begin` setup and retries, bound each attempt so the PWM watchdog checks stay on schedule, give each sensor a small state model returning a sample to the main loop, and let the main loop own serial writes. Build a repeatable host test harness (simulated I2C, UART, PWM) sharing protocol examples with the Pi reader tests; test startup failure and recovery, invalid input, clock resets, missed samples, encoder wrap, and watchdog expiry.
   - **Compilation & regression:** Compile both ESP32 variants (`dinoco_esp32.ino` default + optional bench build) with `arduino-cli` against core `3.3.7` (or report exact blocker if `arduino-cli`/core is missing), run the new host firmware & decoder tests, run `./scripts/verify-jazzy.sh`, and verify the 13 archived scorer reports still match `eee6136`.
4. **Do the bookkeeping before reporting “done.”** After independent verification (and a read-only sanity-check review), tick **only row 5** in `docs/development/reviews/2026-12-05-v2-thermo-nuclear-review.md`. Write `docs/wiki/2026-12-06-review-fix-round-5-firmware.md` (or current date) in the style of Rounds 3 and 4: date, checkpoint hash (`eee6136`), finding/plan links, decision and rationale, verification (including `arduino-cli` and host harness results), and remaining physical-vehicle gaps. Add a one-line summary under **Code reviews** in `docs/wiki/index.md`. Update `ros2_ws/src/uamc_firmware/README.md` or `docs/development/plans/2026-12-05-dinoco-esp32-sensor-streams.md` only where observable behavior, test commands, or status changed. Check links and `git diff --check`, then report artifacts, checked row, commit state, and verification. Pause before Round 6.

## Suggested skills

- **`chief-of-staff`** — delegate narrowly, supervise acceptance, and record durable results in the dated wiki (`.agents/skills/chief-of-staff/SKILL.md`).
- **`pi-subagents`** — async worker launch, retained reports, supervisor replies, and failure recovery.
- **`tdd`** — red → green vertical slices for the decoder fix, bus-retry state machine, and simulated I2C/UART/PWM host harness (`.agents/skills/tdd/SKILL.md`).
- **`code-review`** / read-only `reviewer` — independent acceptance check before ticking row 5.
- **`handoff`** — save any future continuation note in `docs/development/handoffs/` and update its index per `AGENTS.md`.
