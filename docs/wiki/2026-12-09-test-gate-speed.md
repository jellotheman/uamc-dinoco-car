# Faster test-gate development loop on 2026-12-09

On 2026-12-09, at base `f3a7566` on `v2`, we measured where the
`./scripts/test-ros.sh` and `./scripts/test-sim.sh quick` gates spend their
time and added opt-in options that shorten the development loop without
changing the clean gates. The commands and measured times are in the
[testing guide](../guides/testing.md#fast-development-loop-opt-in).

## Findings

- Both clean gates pass in about 4:20 each. Clean builds take 3:29 in
  `test-ros.sh` and 2:53 in `test-sim.sh quick`, about 73% of a combined run.
  Builds stay sequential at `-j2`: one build peaks at about 2.5 GB RSS on a
  machine with about 5 GB, and parallel package builds have been OOM-killed.
- Tests take 54 s, dominated by `uamc_bringup` (41 s when ctest runs one test
  at a time). The longest tests (`test_sensor_bridge_node`,
  `test_terminal_continuity`, `mission_authority_contract_test`, each about
  12 s) wait on real stale-timeout, freshness-window and serial-reopen
  windows. Their fixed sleeps cover both DDS discovery and serial port opening,
  which the node does not expose to tests, so none were shortened.
- The simulation smoke cases (26 s and 58 s) wait on simulated driving, with
  nothing safe to trim.

## Decisions

- **Keep the clean gates authoritative.** `test-ros.sh` and `test-sim.sh`
  without the new options behave as before, and CI is unchanged.
- **Add `test-ros.sh --incremental [DIR]`.** It reuses a persistent workspace
  per checkout under `~/.cache/uamc-ros-ws/`, in the same isolated
  environment, and always rebuilds the whole workspace incrementally so the
  install is never stale. `--packages-select` and `--packages-above` limit
  only testing. ccache is used when installed (it is not installed on the
  development machine yet).
- **Add `--ctest-jobs N`.** Parallel ctest inside each package cut
  `uamc_bringup` tests from 41 s to 13 s; 10 runs at `-j4` and 5 at `-j8`
  passed, and `-j8` was no faster. It stays opt-in because the gate runs ROS
  tests one at a time, not side by side on the same localhost domain.
- **Add `test-sim.sh --incremental [DIR]`.** It updates the same workspace
  with `test-ros.sh --incremental --build-only` and uses its install instead of
  a second clean build.

## Results

| Run | Before | After |
| --- | --- | --- |
| `test-ros.sh` then `test-sim.sh quick`, clean gates | 8:42 | unchanged |
| Same loop, no change since last run (`--incremental --ctest-jobs 4`, then `quick --incremental`) | 8:42 | 1:54 |
| Same loop after editing `uamc_mission` (`--packages-above uamc_mission`) | 8:42 | 2:01 |

## After merging into A4

The change was merged into `A4` as `cf878e7`. The clean `test-ros.sh` gate
passed there (658 tests, 5:13; tests now take 1:46 because of the new
`ekf_synthetic_test`, 40 s, and a longer `test_sensor_bridge_node`, 24 s).
With `--incremental --ctest-jobs 4`, a no-change run took 0:55 against 1:47
with one job. In 10 parallel runs, `ekf_synthetic_test` failed once: the yaw
pose variance in `test_long_standstill_keeps_covariances_bounded` was 3.9e-4
against a 1e-4 limit. It passed 6 of 6 runs alone, and it runs on its own
domain (86), so the likely cause is CPU load on a wall-clock-paced test rather
than cross-talk. The A4 work owns that test; its margin under load is still open.

Before you report verification or merge, run the clean gates once.
