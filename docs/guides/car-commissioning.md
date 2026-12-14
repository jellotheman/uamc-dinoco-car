# Car commissioning runbook

Step-by-step procedure for one person at the Dinoco car with a laptop and a tape measure: set up
the Pi, bench-test the drive path with the wheels in the air, calibrate the camera and the
actuators, then drive the Qualification course. It covers A6-phys tickets T7 to T12 in the
[A6-phys plan](../development/plans/2026-12-10-a6-phys-physical-trial.md); T8 is the U4 bench test.
Command reference is in the [bringup README](../../ros2_ws/src/uamc_bringup/README.md). This page
says what to do, in what order, what counts as a mistake and how to recover.

Everything here happens **on the car**. Nothing on this page has been proven by the simulator.

**Status (2026-12-14).** T8 bench checks passed. The steering calibration is
measured at the widened firmware span (1500 +/- 750 us): the full-lock radii
are 0.485 m left and 0.470 m right (steer3 sweep, validated by tape-chord and
gyro measurements), the speed cap is 0.17 m/s, and the steering limit is
0.446 rad with a 0.486 m minimum radius. The route reference radius stays at
0.411 m by the user's decision (2026-12-14): the four tightest Intermediate
turns draw 0.428-0.437 m radii and the car cannot follow them; the point loss
there is accepted. The camera uses a provisional pinhole model based on the simulator field of view;
the profile already contains the hand-measured mount. Neither is a T9 calibration. Work continues on
`increment-3`. The current Pi build and installed calibration must be checked
on the Pi before a run.

## Words used here

- **Drive power**: the 2S 18650 battery feeding the ESC (the motor's speed controller), which also
  powers the steering servo. **Cutoff**: the red mushroom switch at the back. When it is pressed,
  drive power is off (motor and steering). The Pi, ESP32, LiDAR and camera are not behind it.
- **Neutral**: steering centred, motor not driven. The firmware goes to neutral by itself 300 ms
  after the last valid command (the **watchdog**).
- **Wheels lifted**: the car stands on a box or stack of books under the chassis, so all four wheels
  spin freely in the air and the car cannot fall or roll off.
- **Worktree**: a second checkout of the same repository on the laptop, one per branch. The car
  work uses the `increment-3` worktree (table below). The other worktrees belong to other tasks;
  don't edit or build in them for the car.
- **ROS domain**: a number that separates ROS graphs. Nodes only see nodes with the same number.
  Each use has its own number (table below).
- **The Pi terminal**: see [Pi shells](#pi-shells). Commands marked *(Pi)* run there.

## Where everything lives

| What | Where | Notes |
| --- | --- | --- |
| Laptop checkout for the car | WSL `Ubuntu-24.04`, `/home/sreer/projects/uamc-increment-3`, branch `increment-3` | Commits are made here. In Windows: `\\wsl.localhost\Ubuntu-24.04\home\sreer\projects\uamc-increment-3` |
| How code reaches the Pi | Push `increment-3` from WSL to GitHub (`jellotheman/uamc-dinoco-car`), then `git pull` on the Pi | Each push needs the user's OK. Code reaches the Pi no other way. |
| Pi checkout | Pi host `~/uamc-dinoco-car` (user `dinoco123`). It is mounted at the same path in the container. | On `A6-phys` since T7. It moves to `increment-3` in step T7b. |
| ROS container | `uamc-jazzy`, image `uamc-jazzy:configured`, `--network host`, webcam mapped to `/dev/video0` | After replugging the ESP32, LiDAR or camera: `docker restart uamc-jazzy` on the Pi host. |
| Car recordings | In the container `~/a6phys/…`; on the Pi host `~/uamc-container-home/a6phys/…` | The same folder. Never reuse an output name: the tools refuse to overwrite. |
| Session recordings (launches) | In the container under `~/.local/state/uamc/…` | Each session folder has `session.json` and the bag. |
| ROS domain on the car | **78** | The default of `physical_sensors.launch.py` and `practice.launch.py` when `ROS_DOMAIN_ID` is unset. Export it in every Pi shell anyway (below). |
| ROS domain for laptop simulations | 50 | Sim checks only. One Gazebo at a time. |
| ROS domain for replay | 97 | Replay only. The launches refuse it. |
| SSH to the Pi | Address and password come from the user at the start of each session | The hotspot address has changed before. Never write the password into a file, a script in the repository or a note. |

The laptop's WSL uses NAT networking (`.wslconfig` has no mirrored mode), so ROS nodes on the
laptop cannot see the Pi's graph, whatever their domain. Everything ROS on the car runs on the Pi.

## Pi shells

Open each shell like this. Every line matters:

```bash
ssh dinoco123@<pi address>          # the user gives the address
docker exec -it uamc-jazzy bash
export ROS_DOMAIN_ID=78
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
```

Without `export ROS_DOMAIN_ID=78`, a second shell sits on domain 0 and sees nothing. In T7, a
probe on the unset domain saw only the camera. `./scripts/car-probe.sh` on the Pi host defaults to
the container's domain, else 0, so give it `--domain 78`.

## Safety rules for every session

1. Before any step that can move a wheel, put your hand on the cutoff, or keep it within one step.
   If anything moves that you didn't expect, press it first and think later.
2. Nothing moves on the ground until the bench test (T8) has passed every row.
3. Keep cables off the wheels and out of the car's path. A snagged cable makes the wheels slide and
   the odometry lie (seen in A5).
4. One program owns the ESP32 at a time. `actuator_sweep` refuses to start while a launch with
   `vehicle_link` runs, and the reverse is also true. Stop one before starting the other.
5. Press **Enter** in the sweep's terminal to stop a moving step at once. Ctrl-C also stops it.
6. **Unplug the battery's T-plug whenever the car is put away.** A pack left connected drains over
   weeks (T8).
7. The Pi's USB power bank undervolts (`get_throttled` `0x50000` in T7). A dip can drop the ESP32,
   and the sweep or `vehicle_link` then stops the car. That is safe, but the run is lost. Before each
   session, on the Pi host, run `vcgencmd get_throttled` and note the value. Use a supply that
   gives a steady 5 V if you have one.

## Before the session

- **Charge the drive pack** with a 2S balance charger on its 3-pin JST-XH balance plug. The car
  last drove in November, and a flat pack is the most likely reason T8 moved nothing.
- **Calibration board.**
  - **Lens photos:** the full-screen board on the laptop is enough (`calibration-board-screen.png`,
    1920 × 1080, 7 × 6 squares). The square size doesn't matter for these.
  - **Floor photos:** these need the real board, 7 × 6 squares of 5 cm (35 × 30 cm). Print the
    four-page A4 file (copy in the user's Windows Downloads) and join it flat on cardboard. Or ink
    a drawn board solid black. Leave a 2–3 cm white margin round the squares. Check with the tape
    that 7 squares measure 35.0 cm and 6 measure 30.0 cm. Pencil does not work: the T9 attempt
    failed on grey squares, no margin and a bent sheet.
- **Course for T10–T12.** The teammates' track (the organiser's practice track or full track from
  the SVGs). The organiser's lanes are about 35 cm clear with 2 cm white paint, which is the
  profile's `paint_center_spacing_m` 0.37. For T10 use any flat, clear stretch at least 2.5 m long.
- **Laptop:** don't run a simulation on domain 78. Simulations use domain 50 and don't need
  stopping, because the Pi's graph is separate.

## T7 · Pi setup (done 2026-12-10 on `A6-phys`)

Done once. The T7 record is in the decisions page. Repeat T7 only if the container is lost:
- recreate it with the webcam (bringup README, "Pi scripts");
- run `./scripts/pi-setup.sh`;
- flash the DRIVE firmware;
- run the sensor probe.

The firmware steps, if a reflash is ever needed:

1. Keep the cutoff pressed. Connect the ESP32's USB cable to the laptop (not the Pi) for flashing.
2. In Arduino IDE open
   `\\wsl.localhost\Ubuntu-24.04\home\sreer\projects\uamc-increment-3\ros2_ws\src\uamc_firmware\dinoco_esp32\dinoco_esp32.ino`.
3. Check `config.h` says `#define UAMC_ENABLE_DRIVE 1`. Board **ESP32 Dev Module**, the ESP32's port.
   ESP32Servo from the library manager. Upload.
4. Open Serial Monitor at 115200. The upload restarts the board, so after about 3 s you should see
   `READY,UAMC,2,DRIVE`, then a stream of `I1,...` and `W1,...` lines. If you open the monitor
   later, send `Q` to get the banner. Opening the port does not reset the board. Close Serial
   Monitor.
5. Move the USB cable back to the Pi, then `docker restart uamc-jazzy` on the Pi host.

| Mistake | How you notice | Recovery |
| --- | --- | --- |
| Uploaded with `UAMC_ENABLE_DRIVE 0` | The banner is `READY,UAMC,1,SENSORS` | Set it to 1, upload again |
| Wrong board or port | Upload fails or the monitor shows nothing | Pick the right port, unplug and replug, retry |
| Cable left on the laptop | The Pi probe sees no IMU or wheel data | Move the cable to the Pi, restart the container |

## T7b · Move the Pi to `increment-3` (car on, cutoff pressed)

**I** push `increment-3` (after your OK). **You** give me the Pi's address and password, and
switch the car on with the cutoff pressed. **I** then do the following:

1. On the Pi host: `cd ~/uamc-dinoco-car && git status --short` must be clean, apart from the
   untracked `core.3293` from 2026-12-09 (299 MB). Deleting it waits for your OK. Then
   `git fetch && git checkout increment-3 && git pull`.
2. On the Pi host: `./scripts/pi-setup.sh`. Since `A6-phys`, `increment-3` adds four packages
   (`uamc_course`, `uamc_task`, `uamc_localization`, `uamc_sim_guard`) and new dependencies, such
   as `yaml-cpp`, `tinyxml2`, `libssl-dev`, `vision_msgs` and the `gz` vendor packages of
   `uamc_sim`. So `rosdep` installs more and the build takes longer than T7's 4 minutes. A
   failure names the package. The build goes through ccache (installed by the script; cache in the
   container home, so it survives a recreated container), so the first build is the slow one and later
   rebuilds reuse its compiles; `--no-ccache` turns it off. If `rosdep` fails on a package that only the simulator needs,
   I report it before working round it.
3. `pi-setup.sh --check-only` must show:
   - `usb_cam` resolving to `ros2_ws/install`, not `/opt/ros/jazzy` (F3);
   - both serial devices and `/dev/video0` present in the container.

   The two calibration files are reported missing until T9 and T10.
4. Sensor probe: in one Pi shell `ros2 launch uamc_bringup physical_sensors.launch.py`. In a second
   Pi shell `ros2 run uamc_bringup car_probe --seconds 20 --out ~/a6phys/probe-t7b.json`.
   - **Pass:** IMU about 50 Hz, wheel about 100 Hz, scan about 10 Hz, `/odometry/filtered`
     about 50 Hz, all diagnostics OK.
   - The sensors launch starts no camera, so the camera is checked in T9.
   - Stop the launch with Ctrl-C.

If any check fails, we stop and diagnose before T8. The car is not used until T7b passes.

## T8 · U4 restrained bench test (wheels lifted) — done 2026-12-13

Goal: prove the cutoff works, the steering turns the right way, the car goes to neutral when
commands stop, and the throttle moves the car forward. You run the sweeps yourself in a Pi shell on
the laptop next to the car. No launch may be running (rule 4).

Set up: car on the box, wheels free, nothing within 30 cm of the wheels, cutoff pressed, battery
charged and plugged in. The Pi's power supply must hold 5 V (`vcgencmd get_throttled` should not
gain new flags while the motors run).

1. **Power, first.** Release the cutoff (drive power on). The wheels must stay still. Listen for the
   ESC's arming beep, and turn the front wheels gently by hand: the servo should resist. If there is
   no beep and no resistance, look for the round button or switch on the ESC's front. Press the
   cutoff again.
2. **The bench command** (change `--out` for each run). Wait for the prompt, release the cutoff, type
   `go` and Enter:
   ```bash
   ros2 run uamc_bringup actuator_sweep bench --bench-throttle-max 0.45 --bench-steer 0.5 --out ~/a6phys/bench3.jsonl
   ```
   It runs steering -0.5, 0, +0.5, then throttle 0.10, 0.15 ... up to the cap, 3 s each, with
   neutral between. Below about 0.25 the motor does not turn (its dead zone), so the first steps show
   nothing; that is normal. A cap of 0.45 was refused by the first 2026-12-13 build because of a
   floating-point rounding bug; with that fix the last step is 0.45. Older builds: use 0.44.
3. **Runs:**

| Run | What you do | Pass |
| --- | --- | --- |
| `bench3` | Plain run. Watch the front wheels (note which way for -0.5 and +0.5, from behind the car) and the rear wheels. | Steering -ve left, +ve right; rear wheels spin forward, faster with each step |
| `bench4` | Press the **cutoff** during a high throttle step. Release it only after the run ends. | Wheels stop within about 1 s |
| `bench5` | Press **Enter** during a high throttle step. | Wheels stop at once |
| `bench6` | **Pull the ESP32's USB cable** from the Pi during a high throttle step. Plug it back in; I run `docker restart uamc-jazzy`. | Wheels stop within about 0.5 s |
| `rev1` | Reverse check, below. | Reverse exists; the wheel sign flips |

4. **Reverse run (C1).** Wheels lifted. The `reverse` mode is the only mode that may send a negative
   throttle:
   ```bash
   ros2 run uamc_bringup actuator_sweep reverse --out ~/a6phys/rev1.jsonl
   ```
   It sends -0.15, neutral, -0.15, neutral, -0.25, neutral, -0.35, neutral, then a forward +0.35
   step as the sign reference. Tell me which steps spin the rear wheels backward. `--reverse-max`
   (default 0.35, at most 0.5) sets the deepest step.

### Results (2026-12-13, recordings in the evidence folder `increment-03-evidence/car/a6phys-t8/`)

| Check | Result | Evidence |
| --- | --- | --- |
| No commands, power on | pass | wheels still, speed 0 in the arming and neutral records |
| Steering | pass | -0.3/-0.5 turns **left**, +0.3/+0.5 turns **right**, from behind the car (matches the firmware's positive = right) |
| Throttle direction | pass | rear wheels spin forward; no motion below 0.25 (dead zone); wheel speed (unloaded) 0.06 m/s at 0.25, 0.11 at 0.30, 0.15 at 0.35, 0.14 at 0.40 |
| Cutoff during a step (`bench4`) | pass | the wheel speed fell from 0.106 to 0.006 m/s within 0.1 s of the cutoff (the software still commanded 0.35; the cutoff cut drive power) |
| Enter during a step (`bench5`) | pass | the run ended `aborted: operator pressed Enter` at the first tick; neutral sent at once |
| USB pulled during a step (`bench6`) | pass | the run ended `serial link lost` mid-step; you saw the wheels stop in under 0.5 s (the log has no wheel data after the cable left, so this is your observation plus the 300 ms firmware watchdog) |
| Reverse (C1, `rev1`) | pass | see below |

**Reverse results.** The first -0.15 already reverses the wheels: the ESC has no brake-first step
in this configuration. Wheel speed is negative in reverse (-0.043 at -0.15, -0.053 at -0.25, -0.068
at -0.35 m/s), and the forward +0.35 reference gives +0.15 m/s, so the encoder sign flips
as expected. Reverse is slower than forward for the same throttle (0.068 against 0.15 m/s at 0.35),
and there is no dead zone at -0.15 in reverse, unlike forward. Steering sign in reverse is a
geometry question (the same steering angle, the car travels the other way); confirm it on the
ground in the first slow reverse.

U4 passed on 2026-12-13. Then, and with your agreement, the car may drive on the ground.

## T9 · Camera calibration (drive power off)

The physical launch refuses to start without this calibration, so the camera driver is started on
its own here. It uses the profile's settings. *(Pi)*, first shell:

```bash
ros2 run usb_cam usb_cam_node_exe --ros-args -r __ns:=/camera -r __node:=usb_cam \
  -p video_device:=/dev/video0 -p image_width:=640 -p image_height:=480 \
  -p pixel_format:=mjpeg2rgb -p framerate:=30.0 -p camera_name:=uamc_camera \
  -p frame_id:=camera_optical_frame
```

It may warn that there is no calibration yet. That is expected. Aiming the camera without a screen
on the Pi: the temporary `web_video_server` from the first T9 attempt serves
`http://<pi address>:8080/stream_viewer?topic=/camera/image_raw`. It isn't part of the repository;
remove it after T9 (on the Pi host, `docker exec -u 0 uamc-jazzy apt-get remove -y ros-jazzy-web-video-server`).

**Photos for the lens (about 20).** *(Pi)*, second shell:
`ros2 run uamc_bringup camera_capture --output ~/a6phys/cal2`. Hold the board (the screen board is
fine) in front of the camera and press Enter for each photo:

- fill the frame in some photos and keep it small in others;
- put it in each corner and at each edge of the image;
- tilt it about 30° left, right, up and down in several photos;
- hold still. A blurred photo is a mistake: the tool says `board NOT found, retake`.

Then I run `camera_intrinsics ~/a6phys/cal2`. It rejects the set if fewer than 10 photos are good
or the fit is poor, and names the worst photos to retake.

**Photos for the mount (2 photos, the real 5 cm board).**

1. Car on the floor, level, wheels straight. Mark the rear-axle centre on the floor with tape (halfway
   between the rear wheel centres, directly below the axle).
2. Lay the board flat on the floor in front of the car, centred, its 30 cm side across the car, its
   sides parallel to the car. Measure from the axle mark forward to the **near edge of the printed
   squares** (not the paper). Aim for 0.50–0.60 m and write it down to the millimetre.
3. *(Pi)* `ros2 run uamc_bringup camera_capture --output ~/a6phys/mount1 --count 1`, press Enter.
4. Move the board about 15 cm further away, measure again, and take a second photo into
   `~/a6phys/mount2`.

Then I run `camera_mount` on each photo with your measurement and compare the two results.
Stop the camera driver (Ctrl-C) when done.

| Mistake | Effect | Recovery |
| --- | --- | --- |
| Measured to the paper edge | `x` wrong by the white margin | remeasure to the squares |
| Board not square to the car | yaw and sideways offset wrong | the two photos disagree; redo both |
| Board under 0.45 m away | part of it out of frame, `board NOT found` | move it further |
| Board bent or grey | `board NOT found` on most photos | flatten it on cardboard; ink it solid |

## T10 · Actuator sweep (on the ground)

Only after T8 passed. Use a flat, clear stretch at least 2.5 m long. The car starts at one end
pointing along it. No launch may be running.

**Throttle run.** *(Pi)* `ros2 run uamc_bringup actuator_sweep throttle --note "<surface>, battery
full" --out ~/a6phys/throttle1.jsonl`. Type `go`. After each step the car stops, and the tool prints
how far it went and what comes next. Carry the car back to the start, point it straight, then type
`n` and Enter for the next step. Press Enter at any time during a step to stop.

**Steer run.** *(Pi)* `ros2 run uamc_bringup actuator_sweep steer --note "<surface>, battery full, steering span 750 us"
--out ~/a6phys/steerN.jsonl`. Each step drives a slow circle or arc. The tightest is about 0.9 m
across. Put the car in the middle of the clear area before each `n`. The output name must never
be reused (the tool refuses to overwrite); steer1-4 are taken.

Then I run `actuator_fit --throttle … --steer … --out ~/a6phys/actuator_calibration.yaml --report
~/a6phys/actuator_fit_report.json` and `calibration_check`. The fit reports the full-lock radii
next to your taped 0.341 m left and 0.410 m right. If the right lock comes out smaller than the
profile's limit, I lower the steering limit and the minimum radius together; I never widen the
table.

| Mistake | How you notice | Recovery |
| --- | --- | --- |
| A step drives off the clear area | the car leaves it | press Enter; the run ends; start a new run with a new `--out` |
| Car not at rest when you type `n` | the tool ignores it | wait for the prompt |
| Sheet or mat bunches under the wheels | the step's distance is short or the fit rejects `unsettled` | weigh it down; redo the run |
| Battery low | later steps slower than earlier ones; the fit rejects `non_monotonic` | charge; redo |

## Calibrations into the repository (after T9 and T10)

The profile reads `camera_calibration.yaml` and `actuator_calibration.yaml` from beside itself in
`uamc_bringup/config/`. The launch uses the installed copy of that folder. So:

1. **I** copy the two files' contents from the Pi into the laptop worktree at
   `ros2_ws/src/uamc_bringup/config/`. Then I paste the `camera_mount` values into the profile's
   `mounts.camera_link`, with new provenance, and commit on `increment-3`.
2. With your OK I push. On the Pi host: `git pull`. Then build only that package:
   `docker exec uamc-jazzy bash -c 'source /opt/ros/jazzy/setup.bash && cd ros2_ws && MAKEFLAGS=-j2
   colcon build --symlink-install --packages-select uamc_bringup'`. (`pi-setup.sh` builds through ccache; to
   use the same cache here, run `export CCACHE_DIR=/home/dinoco123/.cache/ccache` first and add
   `-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache` after `--cmake-args`, or
   just run `./scripts/pi-setup.sh --skip-deps`.)
3. `./scripts/pi-setup.sh --check-only` now shows both calibration files.

A rebuild of only the changed packages takes minutes. Building for the Pi's ARM64 on the laptop
was considered in T7 and not adopted: emulation is slower than the Pi, and a cross-compiler has to
match the container's library versions exactly.

## T11 · Qualification on the track

On the teammates' track: a straight of at least 1.5–2 m and, if there is one, a curve. Put a box
about 16 cm tall in the lane near the far end.

**Before the first run:** check the T10 steering sweep follow-up above. The
camera file is an approximate pinhole model (simulator 1.5 rad horizontal field
of view, no lens distortion), using the existing hand-measured camera mount.
Lane position and distance may be wrong; use the static lane check below to
inspect the observation before moving. The physical authority runs its
periodic check every 50 ms (20 Hz), matching the T8/T10 command cadence; at
20 ms the ESP32 sensor loop stalled when processing valid drive commands. Stop
and cancellation still publish neutral immediately. Periodic obstacle and
stale-input checks may occur up to 30 ms later than at the 20 ms setting. Transfer the current committed code and calibration
to the Pi, rebuild `uamc_bringup`, and run `./scripts/pi-setup.sh --check-only`.
The physical launch refuses missing calibrations. Check the car's actual installed
revision and firmware; do not assume the Pi has the laptop's changes.

Use a second [Pi shell](#pi-shells) for run control, with domain 78 and the
workspace sourced. Each command sends one request and reports acceptance or a
reason for failure:

```bash
ros2 run uamc_bringup run_control arm
ros2 run uamc_bringup run_control start
ros2 run uamc_bringup run_control stop
ros2 run uamc_bringup run_control reset
```

Arm and Start are separate; Start submits the Qualification obstacle-stop task.
Stop withdraws permission; use the physical cutoff immediately if necessary.
After pressing the cutoff, keep it pressed, send Stop, and confirm the car is
disarmed before releasing it. The software can otherwise still request motion;
releasing the cutoff alone is not a reset.
A rejected request or timeout is not a successful command. Check the authority
and mission status before retrying. Reset clears a fault only when accepted; it
does not start a run.

With the cutoff pressed, check `/perception/stopping` and `/authority/status`
before the first run. Secure any wire clear of the LiDAR's scan plane. For a stationary
sensor check, temporarily put the box about 40 cm straight ahead of the front
bumper and compare the forward `/scan` returns with and without the box. This
checks that the LiDAR can see the box at that position. Confirm `ready: true`
in `/authority/status` with the course set up before arming.

### Preflight probe: two shells, disarmed, drive isolated

With the launch up and the car disarmed (cutoff pressed or drive power isolated), run the
probe with `--preflight` in a
second Pi shell, in the same container and ROS domain as the launch:

```bash
ros2 run uamc_bringup car_probe --preflight --seconds 20 --out ~/a6phys/preflight.json
```

It exits 3 and names the blocker if a required sensor stream was silent, a diagnostic was ERROR
or STALE, one of the full graph's status topics (`/authority/status`, `/session/recorder`,
`/session/setup`, `/perception/stopping`) was missing, any sampled authority status was not
Ready, faulted, or armed, or any sampled recorder status was not ready. Start the probe once the
launch has settled; a good last sample does not erase an earlier readiness drop. It reports the stopping assessment's coverage exactly as it is -- an
UNKNOWN coverage stays UNKNOWN in the report and is not a preflight failure; the commissioning
override (`allow_unobserved_stopping_corridor:=true`) is the only clearance change, and the probe
adds none. The probe is passive: it never publishes or calls a service, so it cannot arm, clear
or move anything. `scripts/car-probe.sh` has not gained a `--preflight` flag yet, so run the
command above directly in the container shell (`docker exec -it uamc-jazzy bash`, then source
`/opt/ros/jazzy/setup.bash` and the workspace install, as the launch shell does). Use
`--strict` instead, in the same way, against the sensors-only launch, which publishes none of
the full graph's status topics.

For supervised T11/T12 commissioning on this track, add
`allow_unobserved_stopping_corridor:=true` to the physical launch. The scan
assessment still reports unknown coverage, and a detected obstacle still
triggers braking. The override allows the car to move through areas the scan
could not verify. Keep the physical cutoff within reach throughout the run.
Missing or stale scans and invalid scan geometry still block driving.

1. **Static lane check.** Car in the lane at the start, cutoff pressed. *(Pi)*
   `ros2 launch uamc_bringup practice.launch.py environment:=physical task:=qualification
   headless:=true`. In a second Pi shell I run the [preflight probe](#preflight-probe-two-shells-disarmed-drive-isolated)
   (`car_probe --preflight`, same container and domain) before anything else, then `car_probe --strict`
   for the sensor detail. With the car centred, the lane
   observation should be valid. Slide the car 5 cm left, then right, by hand: the lane offset
   should change by about 5 cm.
2. **Slow runs.** Release the cutoff. Run `run_control arm`, then `run_control start` in the second shell. The car drives at the
   practice cruise speed (0.16 m/s). Walk beside it with your hand near the cutoff.
3. **Measure.** After each run, record the distance from the car's front bumper to the box (stopping
   clearance), whether any wheel touched a line, and whether the car stayed stopped.

**Passive attempt capture.** While a supervised run is under way (only under this procedure, with
the cutoff within reach), you may run the probe without `--strict`/`--preflight` in the second
shell to capture the attempts and their context: it records the authority's identity, reason and
revocation data, the mission's phase transitions, the recorder's readiness, the backend and
stopping coverage, and the exact `/authority/register_run` replies (including rejection reasons)
with timestamps, in one bounded `timeline` you can line up with the bag and the logs. It cannot
see a `run_control` or mission refusal that happens before registration -- for those, read the
tool's own output, the bag's other service events and the logs. The probe changes nothing and
commands nothing; the bag and the tape remain the result.

| Measure | How | Record |
| --- | --- | --- |
| Stopping clearance | tape from the front bumper to the box face | cm |
| Lane keeping | did any tyre touch or cross a line? where? | yes/no and place |
| Standstill | car still 5 s after stopping | yes/no |

The launch records each run on the Pi. Our scorers refuse physical sessions, so the tape
measurements are the result. I copy the session folders I need to the laptop's evidence folder
(`~/.local/state/uamc/rewrite-delivery/…`), not into the repository.

## T12 · RPP on the car

The same course and checks with `tracker:=rpp` added to the launch command, three runs each with
`lane_steering` and `rpp`. You pick the default tracker from the results.
Stop and disarm before changing trackers, and shut down the first launch
before starting the second in the same ROS domain.

## Summary

| Step | Car state | You | I |
| --- | --- | --- | --- |
| Before | — | charge the pack; make the 5 cm board; book the track | — |
| T7b | on, cutoff pressed | power on; give the Pi address | push (with your OK), pull, `pi-setup.sh`, sensor probe |
| T8 | wheels lifted | power check, `bench3`-`bench6`, `rev1` (done 2026-12-13) | read the recordings |
| T9 | drive power off | 20 screen-board photos; 2 floor photos with tape | camera driver, intrinsics and mount |
| T10 | on the ground | throttle and steer sweeps, repositioning | fit and check the calibration |
| — | — | OK to push | calibrations committed; Pi pulls and rebuilds `uamc_bringup` |
| T11 | on the track | static check, runs, measurements | launch, probe, record |
| T12 | on the track | runs with both trackers | comparison |
