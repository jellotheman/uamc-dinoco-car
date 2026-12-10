# A6-phys Phase B, part 1

Written 2026-12-10 on branch `A6-phys`, in the worktree
`/home/sreer/projects/uamc-a6-phys`, at the commit that adds this note. Every
claim was true then; check the car and the branch before acting. It
continues the [Phase A handoff](2026-12-10-a6-phys-phase-a.md). The record of
every step is the
[A6-phys decisions page](../../wiki/2026-12-10-a6-phys-decisions.md), entries
"T7" to "T9 first attempt".

## 1. Checkpoint

- **T7 done** (Pi on `A6-phys`, container recreated with the webcam,
  `pi-setup.sh`, DRIVE firmware answering `READY,UAMC,2,DRIVE`, sensors match
  A3). Found and fixed the `usb_cam` 0.8.1 timestamp bug (F3, `39f4d6a`).
- **T8 blocked:** the bench sweep ran correctly but nothing moved; the drive
  battery (2S 18650, behind the cutoff) is most likely flat. Waiting for a 2S
  balance charger.
- **T9 started:** the hand-drawn board isn't detected. Next is the laptop
  screen board for the lens photos, and an inked or printed 5 cm board for
  the floor photos.
- **Commits not pushed:** `cf391a5` (T7 notes), `39f4d6a` (F3), and the
  commit with this note. Ask before pushing.

## 2. State on the car and the Pi

- Pi on a USB power bank: repeated undervoltage warnings
  (`get_throttled` `0x50000`, 5 V input about 4.89 V).
- Container `uamc-jazzy` from image `uamc-jazzy:configured`; the webcam's
  by-id node is mapped to `/dev/video0`. `usb_cam` runs from the workspace
  overlay (`ros2_ws/src/external/usb_cam` at `501af3d4`, a hand clone that
  matches F3).
- **Running in the container (domain 78):** `usb_cam_node_exe` and the
  temporary `web_video_server` on port 8080. Stop both when done, and
  uninstall `ros-jazzy-web-video-server`.
- Recordings on the Pi under `~/uamc-container-home/a6phys/`: T7 probes,
  `bench1.jsonl`, `cal1/` (4 pencil-board photos).
- Untracked in the worktree: `.scratch-car/` (video frames, photos, print
  file), listed in the repository's `info/exclude`; nothing in it is committed.
- A 299 MB `core.3293` in the Pi checkout (costmap crash, 2026-12-09) is
  still there; deleting it waits for the user's OK.

## 3. Next actions

1. Lens photos from the laptop screen board into `~/a6phys/cal2`, then
   `camera_intrinsics`.
2. Charge the drive battery; on the bench, release the cutoff with nothing
   running and listen for the ESC. If silent with a charged pack, try the
   ESC's round button or switch, then check the cutoff's contacts. Then T8
   from step 1.
3. Floor photos and `camera_mount` once a solid 5 cm board exists.
4. Runbook updates for the close: unplug the battery when storing the car;
   the browser preview; the four-page print or screen board; charging.
5. Then T10–T12 and the close, as in the Phase A handoff.
