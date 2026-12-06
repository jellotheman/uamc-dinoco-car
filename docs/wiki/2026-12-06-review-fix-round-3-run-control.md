# Review fix round 3 on 2026-12-06

On 2026-12-06, the Chief of Staff Round 3 worker and supervisor verified
[finding 3](../development/reviews/2026-12-05-v2-thermo-nuclear-review.md#3-medium--the-ros-action-status-can-disagree-with-the-run-result)
([Run control A](../development/plans/2026-12-05-thermo-nuclear-review-fixes.md#round-3--run-control-a--finding-3-small--medium))
in the `v2` worktree based on Round 2 checkpoint `2a07cd1`. At acceptance,
the Round 3 patch was unstaged; motion authority, message definitions and
scorers were unchanged.

The Round 3 patch made the confirmed authority revocation select the action
status: `FAULTED` yields `ABORTED` even if the goal was canceling;
`COMPLETED` yields `SUCCEEDED`; and `CANCELLED` yields `CANCELED` only if
the goal was canceling. Direct operator Stop on an executing goal yields
`ABORTED` with a `CANCELLED` payload. The cancellation state alone no longer
selects the action result. A service reply controls retries, not
publication: only the matching authority revocation ends the action and
publishes one `/mission/result` message for the run.

The mission replaced its separate Cancel, Complete and Fault slots with
one pending operation holding the operation kind, request ID, reply
handle and steady-clock deadline. It removes a pending request on timeout
or finalization. The separate 180 ms Start-registration wait, authority
revision and identity checks, and the terminal reason text stayed intact.
The worker exposed node construction to tests, without exposing internal
request state. Authority phase ownership remained out of scope (Round 6).

## Evidence

- Six new localhost Jazzy integration cases used a fake authority and no
  command sink. They covered both fault/cancel orderings, direct Stop,
  accepted Cancel without confirmation, completion of a canceling goal,
  and a timed-out reply arriving during a later run in the same session.
  Both result channels were checked for duplicate terminal results. The
  worker passed 12 shuffled runs of the six cases and reproduced the old
  `CANCELED`/`FAULTED` mismatch against `2a07cd1` with only the test seam.
- Independently rebuilt all nine packages and ran the full test suite:
  **189 Colcon entries, zero errors, failures or skips**. Pre- and
  post-change runner logs account for 182 versus 189 active entries: six
  new gtests and their CTest wrapper, with every other suite unchanged.
  The earlier 220-entry aggregate is not comparable to the active suite
  count from the runner logs.
- Independently reran both scorers over the retained matrix: six Basic
  cases each from S6 and S7, plus S7 Qualification nominal. All 13 passed
  and the full JSON, including result times, matched the `2a07cd1`
  baseline byte for byte. No vehicle or whole-track simulation was run.

The first worker stopped on a model output limit, and its continuation
stopped on a provider billing error after leaving its patch. At the
operator's direction, a fresh OpenAI worker (`57a08450`) took over the
existing patch and supplied the verification report. The concurrent
[AD persistence study](2026-12-06-ad-persistence-bypass.md) recommended
keeping the Round 2 design; it supplied no code changes.

Round 4 (findings 4 and 8, Launch) was not started at this checkpoint.
