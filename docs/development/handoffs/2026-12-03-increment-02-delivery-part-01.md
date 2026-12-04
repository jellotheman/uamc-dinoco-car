# UAMC v2 hand-off — S6 live verification

Resume Increment 2 Basic Navigation Heat at **S6, 70%**. The integrated worktree, clean build and deterministic tests are saved. The next action is the first live Basic scenario. The operator requested this hand-off to preserve context, so no S6 simulator run was started.

## Workspace and authorization

- Use Ubuntu-24.04 WSL and /home/sreer/projects/uamc-v2 on branch v2. The Windows project folder is a pointer. Keep v1 at /home/sreer/projects/uamc read-only.
- HEAD is S5 247fa2488eb0844a9af1de39882a810e9fce7c19, six local commits ahead of origin/v2. S3 ccef069, S4 e315014, and S5 247fa24 were separately approved and committed.
- S6 is unstaged and uncommitted. Its exact tested worktree is Git tree c2c66213515250e5abccb427ada81c65ce127fd7. The real index is empty. The saved binary patch at /home/sreer/.local/state/uamc/rewrite-delivery/increment-02-evidence/s6/review.diff was verified to reconstruct the entire current worktree from S5. Use it to recover only if needed, because the source is already present.
- The user approved implementing S6. Obtain explicit authorization to commit S6 or push. Keep S7 separate. The proposed interface-control note is saved as s6/proposed-interface-binding.patch under the evidence directory, outside the checkout, pending separate authorization. S6 adds observation/state messages and uses the existing ChangeAuthority revision field to bind current COMPLETE proof. Existing message layouts are preserved.

## Read these sources

- The sole live plan, requirement checklist, evidence and decisions are in /home/sreer/.local/state/uamc/rewrite-delivery/increment-02.md. Read its current task and acceptance sections and the S6 entries first.
- Read repo AGENTS.md and README.md, the affected ROS package READMEs, docs/development/increment-2-qa.md, the S6 plan in docs/development/increment-2-architecture-plan.md, and the Basic acceptance rows in docs/rewrite/system-requirements.md and docs/rewrite/verification-validation.md. The rewrite docs govern. Keep the labeled practice values separate from official event criteria.
- Current full deterministic evidence is in /home/sreer/.local/state/uamc/rewrite-delivery/increment-02-evidence/s6/final-build. Nine packages built and all 146 named XML tests passed, with 159 colcon entries including wrappers. Source fingerprints before and after match. The build/probes use all current APIs and the old archive score checked byte-for-byte. Both independent review axes completed. Standards found one nonblocking heuristic about score_basic loading shared helpers from its sibling scorer. Spec found zero concrete source defects. Runtime coverage remains open.

## First action in the new session

Use a fresh WSL shell. The sole workload slot is free and the final build/test agent has finished. Start by verifying HEAD and worktree. The current tested install can be reused if its source is unchanged.

    cd /home/sreer/projects/uamc-v2/ros2_ws
    UAMC_STATE=/home/sreer/.local/state/uamc/rewrite-delivery
    UAMC_S6="$UAMC_STATE/increment-02-evidence/s6"
    source /opt/ros/jazzy/setup.bash
    source "$UAMC_S6/final-build/install/local_setup.bash"
    ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
      python3 src/uamc_bringup/test/basic_smoke.py nominal "$UAMC_S6/live-basic" \
      >"$UAMC_S6/nominal-smoke.log" 2>&1

Find the one session directory inside live-basic/nominal containing session.json and bag/. After closure, score it with the probe evidence:

    ros2 run uamc_bringup score_basic SESSION_DIRECTORY \
      --probe "$UAMC_S6/live-basic/nominal/check.json" \
      >"$UAMC_S6/nominal-score.log" 2>&1

The probe starts one Basic action, operates the actual Gazebo prop at the measured crossing hold and records evidence. The independent scorer is a separate command. Report 80% once nominal is actually scored, 90% when the live variants and affected regressions pass, and 100% after S6 evidence is checked and recorded.

Then run basic_smoke.py for uncertain, withheld, prohibited, blocked, and stale individually with fresh per-case evidence paths and score each closed record. Carry forward Qualification nominal with independent score, Stop during motion and required-input loss through practice_smoke.py. Verify archived and new Basic replay isolation, preserving the recorded observations and distinct recomputation. Details and criterion sources are in the live checklist. Keep the first failures, diagnose before retrying, and maintain the declared thresholds. The three S5 timing/precondition failures passed unchanged on retries and their cause remains unconfirmed. The S6 authority-side interrupted-dwell and transport-order defenses passed focused tests; carry the inherited Qualification runner through the full live gate before closing it.

## How the operator wants the work run

- Keep one sequential build or Gazebo workload at a time. Delegate the verbose work and put raw output and exact commands on disk. Keep the main chat for decisions, blockers and short 10-point progress milestones.
- Use Terra for new subagents, with fresh narrow briefs, exact baseline/scope/paths, and reasoning appropriate to the work. Keep one writer per overlapping path.
- Keep physical actuation disabled. Basic uses sensor-relative camera and scan evidence without wheel odometry or evaluator truth at runtime. Scoring truth is independent. Physical, official organizer and teammate/operator checks stay separately scoped where inputs or access are unavailable. The offline adapter exercise is evidence only.
- Keep later dependencies in the delivery record and dated handoff. S7 is the approved later typed-authority and RunIdentity/SourceRef migration, after S6 works. The advanced track, physical commissioning, future perception/controller trials and eventual follow-ups are already tracked.

## Suggested skills

- Invoke the repository uamc-deliver-rewrite-increments skill with number 2 and resume the existing record.
- Read Chief of Staff in the main session for delegation, file-backed verification and the wiki. Use fresh Terra reviewers for Standards and Spec as needed.
- Use diagnosing-bugs if a live case fails, with a bounded reproduction and original evidence retained. Use TDD and codebase-design for an actual corrective slice when indicated.
