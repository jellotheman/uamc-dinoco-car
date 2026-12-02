# UAMC v2 architecture handoff

## Next session

Review the source organization and verification strategy before implementing Increment 2. The user wants a clear, evidence-backed decision about what to retain, extract or reuse from Increment 1, with a small sequence of reviewable changes. Treat this as a proposed focus from the prior discussion. The last request authorized this handoff, and gave no authorization to edit source, commit, push or open a new chat.

## Start here

- The active worktree is `~/projects/uamc-v2` in WSL `Ubuntu-24.04`, on branch `v2` at `15dbd0d8fd00bb94cae70a91b184240324ed6492`. The Windows project directory is a pointer. The reference v1 checkout is `~/projects/uamc`. Verify both paths and preserve existing work.
- At handoff, the Increment 1 implementation is uncommitted, including the new `ros2_ws/` tree and changes to rewrite docs. Use the actual working diff plus untracked files. A branch-to-branch diff alone will miss the implementation.
- Read the worktree's `AGENTS.md`, root README, relevant rewrite documents and module READMEs. The live increment record is `~/.local/state/uamc/rewrite-delivery/increment-01.md`. Its evidence folder contains `final-source-sha256.txt` and the detailed build, simulation, UI, fault and replay evidence.
- Read `docs/rewrite/wiki/2026-12-02-qualification-rehearsal.md` for the scored runs and evidence pointers. The full scenario batch ran before review fixes. Focused regressions and a final scored Qt rerun followed. Physical commissioning and official qualification are open, and physical actuation stays disabled.
- The visual audit is `%TEMP%\architecture-review-20261202-210844.html`. It is a read-only report on the current layout. Use the delivery record and the source tree as the source of truth.

## Decisions to resolve

- The first rehearsal combined mission policy and reference tracking in `uamc_practice/src/practice_mission.cpp`. The same package owns separate lane perception, stopping assessment and motion authorization executables. The launch also has separate simulation, operator, interfaces and bringup packages. Inspect file ownership, test seams and runtime isolation as separate design choices.
- The strongest candidate is to separate reusable reference tracking from qualification policy, then separate continuing waits and progress from the qualification finish before introducing bypass behavior. Preserve independent motion authorization and the qualification regression while evaluating `perception`, `planning` and `control` ownership. Review the evidence for when localization, shared utilities, communications or persistence require their own homes. Avoid empty packages and a file-move-only refactor.
- Establish smaller deterministic checks for lane fit, swept geometry, tracking, mission transitions and authority expiry. Reserve scored Gazebo, operator and replay checks for behaviors that cross those seams. Keep the evidence profile and source revision explicit.
- Review v1 for reusable structure and tests. [Simon Li AD](https://github.com/simonli357/AD) is a ROS 1 architecture and scenario reference. Its [controller launch](https://github.com/simonli357/AD/blob/main/src/control/launch/controller.launch) demonstrates that folder and process layouts differ. [AD's qualification progress commit](https://github.com/simonli357/AD/commit/72a359fb29e7) shows dated documentation alongside code changes. [Dinoco](https://github.com/iamepic24/dinoco-autonomous-car) is the closer physical platform and protocol reference. Confirm what can be reused and what requires commissioning. See [ROS 2 Jazzy composition](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Composition.rst) for deployment tradeoffs.
- Explicitly resolve local commit authorization before restructuring. The increment delivery skill required authorization for commits and pushes. If authorized, identify a buildable checkpoint for the existing rehearsal and keep later architecture changes separately reviewable. Push requires separate authorization.

## Working preferences

Use Chief of Staff for scoped delegation. The user prefers fresh Terra agents with high reasoning, narrow briefs and short handoffs to preserve the main chat context. For sustained implementation, report meaningful progress at 10% increments. In WSL, run one build or Gazebo workload at a time, stop task-owned processes between batches, monitor Windows memory headroom and reclaim WSL cache after sync as needed. The earlier low-memory interruption emptied a source file, which was recovered and verified.

## Suggested skills

- `chief-of-staff` for coordination and dated wiki continuity.
- `codebase-design` and `improve-codebase-architecture` for a scoped review of module depth, locality and migration options. Use the existing visual audit as input.
- `research` for unresolved framework or reference-project questions, using primary sources.
- `code-review` to review any authorized changes against both project standards and the increment design.
- `uamc-deliver-rewrite-increments` when explicitly moving to the next numbered delivery gate. Use its own persistent increment record.
