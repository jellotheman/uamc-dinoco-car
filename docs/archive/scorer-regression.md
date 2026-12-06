# Archived scorer regression

> **Note:** [The testing guide](../guides/testing.md) is now the canonical
> testing guide for UAMC. Archived scorer comparison is **only** for offline
> scorer (`score_basic`, `score_practice`) or archived `.msg` schema changes
> (see `./scripts/test-scorer-compat.sh`); it does not test live driving code.

Use the offline runner to check whether a scorer change affects the retained
[Basic Heat rehearsal](../wiki/2026-12-04-basic-heat-rehearsal.md) evidence.
The [matrix](../../ros2_ws/src/uamc_bringup/scripts/scorer_regression_matrix.json)
pins 13 exact recording paths: nominal, blocked, prohibited, stale, uncertain
and withheld Basic cases from each of S6 and S7, plus S7 Qualification nominal.
S6 Qualification is not part of this matrix. The runner does not discover bags
or substitute recordings.

Keep the `increment-02-evidence` archive outside Git. Set `archive_root` to
its local root, where `s6/` and `s7/` are direct children. Each recording
must retain `session.json`, `bag/metadata.yaml` and `bag/bag_0.mcap`.
Each Basic recording also needs `capture_end.json` and the neighboring
case `check.json`; nominal, uncertain, prohibited and blocked also need the
original `actor-before.log`, `actor-after.log`, `actor-remove.log` and
`actor-confirm-clock.log` beside the probe. Qualification needs no probe.

## Capture a known-good baseline

[Build and source](../../ros2_ws/src/README.md) the ROS 2 Jazzy workspace for
the scorer checkpoint, including the interface descriptions used to decode
the bags. The runner invokes the scorers beside itself. Checkpoint `2a07cd1`
does not include the runner, so the example copies the runner and matrix from
the current checkout beside the two checkpoint scorers. Run it from the
repository root with `2a07cd1` available in local Git history:

```bash
archive_root=/path/to/increment-02-evidence
baseline_dir=$(mktemp -d)  # Choose a location outside the archive.
baseline="$baseline_dir/checkpoint.json"
bringup_scripts=ros2_ws/src/uamc_bringup/scripts
checkpoint=2a07cd1

cp "$bringup_scripts/scorer_regression" "$bringup_scripts/scorer_regression_matrix.json" "$baseline_dir/"
git show "$checkpoint:$bringup_scripts/score_basic" > "$baseline_dir/score_basic"
git show "$checkpoint:$bringup_scripts/score_practice" > "$baseline_dir/score_practice"
python3 "$baseline_dir/scorer_regression" capture \
  --archive-root "$archive_root" --baseline "$baseline" --checkpoint "$checkpoint"
```

`--checkpoint` labels the reports; it does not select or verify a revision.
Keep the baseline for comparison before changing the scorers. Capture writes
it only after all 13 scores pass and refuses to replace an existing baseline.

## Compare a candidate

In a fresh shell with the candidate workspace built and sourced, go to the
repository root and set `archive_root` and `baseline` to the same paths as
above. Run `./scripts/test-scorer-compat.sh` (or invoke the runner directly):

```bash
./scripts/test-scorer-compat.sh --archive-root "$archive_root" --baseline "$baseline"
```

Or directly:

```bash
python3 ros2_ws/src/uamc_bringup/scripts/scorer_regression compare \
  --archive-root "$archive_root" --baseline "$baseline"
```

Both commands fail on missing inputs, invalid JSON, subprocess failure or
timeout (60 seconds per score), or a nonpassing verdict. Basic must report
`pass: true`. Qualification must report `geometry_pass: true` with exactly
one completed outcome (`1`). Comparison also requires exactly the baseline
matrix and compares the complete JSON reports, including timings, metrics,
counts and provenance. It ignores formatting and object key order, rejects
numbers that would round during parsing, applies no numeric tolerance, and
shows a JSON diff for the first changed case.

Basic's archived probe contains an absolute `record` path. The runner
requires it to end in the exact manifest path. If it resolves somewhere
other than the selected recording, the runner replaces only that field in a
temporary copy of the probe and links its required sibling actor logs there.
For this relocation, the baseline's parent must be writable and outside the
archive, since it holds the temporary directory. The runner validates the
scorer's reported `trace.record` against the selected
recording before expressing that field as the manifest-relative path in the
baseline and comparison. All other fields, including historical launch
arguments, are compared as reported. This is full JSON comparison with one
explicit path normalization, not a byte comparison of raw scorer stdout.
The runner does not change the archive, copy bags, or launch simulation,
replay, or vehicle hardware.
