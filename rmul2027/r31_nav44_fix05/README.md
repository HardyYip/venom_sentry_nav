# RMUL 2027 R31 / nav44 fix05 — source snapshot

Uploaded 2026-12-29 from the local working tree
`D:\Codex\RMUL2027\R31-nav44-offline` at the user's request.

This is an as-is **fix05** source snapshot for the single-MID360 R31 navigation work.
It contains source, stack Python files and the small fix05 data files; build outputs,
logs, recordings and intermediate test suites are not included here.

## Layout

- `candidate/src/rmul_c072_planner` — C072 planner/controller source
- `candidate/src/rmul_evidence_costmap` — base evidence costmap source
- `candidate/stack` — base navigation stack and configuration
- `fix05/new` — files overlaid on the candidate to make the fix05 runtime
  (`stack/`, `rmul_evidence_costmap/`, root launch files and `files.sha256`)
- `fix05/REPORT.md` — fix05 report copied from the working tree

The effective latest tree is `candidate` with `fix05/new` overlaid
(`fix05/new/stack/*` -> `candidate/stack/*`,
`fix05/new/rmul_evidence_costmap/*` -> `candidate/src/rmul_evidence_costmap/*`).
The deployed Orin copy was `/home/venom/rmul-nav44-1229/fix05`.

## Known state at upload time

- fix05 was the latest deployed working copy on 2026-12-29.
- On 2026-12-29 20:49–20:56 the robot did not move after goal selection.
  Nav2 logs showed repeated:
  `Inflated start has no physically clear outward segment`.
  `/goal_pose` received 14 goals but `/plan` / `/local_plan` stayed at 0.
- The identified planner bug is present in this snapshot:
  `candidate/src/rmul_c072_planner/src/inflation_escape.hpp::find()` compares
  `clearance(grid, start, 0.40)` (capped at 0.40) against `padded_radius_m=0.4111`,
  so the comparison always returns `std::nullopt`. This upload is the latest
  deployed code, not a fixed version.
- Later on 2026-12-29 Point-LIO also latched `IMU_INPUT_FAULT_LATCH`
  (`gap=0.284221411 limit=0.100000`) at 20:56:25, leaving odometry stale,
  and `manual_stop` was latched since 20:52:51.
- No claim is made that this snapshot passed real motion or full acceptance.
  Full timeline and evidence are in the local `agent.md`.
