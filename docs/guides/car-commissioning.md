# Car commissioning runbook

Step-by-step procedure for one person at the Dinoco car with a laptop and a tape measure: set up
the Pi, bench-test the drive path with the wheels in the air, calibrate the camera and the
actuators, then drive the Qualification course. It covers A6-phys tickets T7 to T12 in the
[A6-phys plan](../development/plans/2026-12-10-a6-phys-physical-trial.md); T8 is the U4 bench test.
Command reference is in the [bringup README](../../ros2_ws/src/uamc_bringup/README.md). This page
says what to do, in what order, what counts as a mistake and how to recover.

Everything here happens **on the car**. Nothing on this page has been proven by the simulator.

**Status (2026-12-13).** T7 was done on 2026-12-10 with the Pi on branch `A6-phys`. The T8 bench
sweep ran but nothing moved, most likely because the drive battery was flat. T9 started: the
hand-drawn board was not detected. Records:
[A6-phys decisions](../wiki/2026-12-10-a6-phys-decisions.md) (entries T7, F3, T8, T9) and the
[Phase B handoff](../development/handoffs/2026-12-10-a6-phys-phase-b-part-01.md). The work now
continues on branch **`increment-3`**, which contains all of `A6-phys`. The ESP32 firmware is
the same on both branches, so the firmware flashed in T7 stays.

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

## T8 · U4 restrained bench test (wheels lifted)

Goal: prove the cutoff works, the steering turns the right way, and the car goes to neutral when
commands stop. You run the sweep yourself in a Pi shell on the laptop next to the car. No launch
may be running (rule 4).

Set up: car on the box, wheels free, nothing within 30 cm of the wheels, cutoff pressed, battery
charged and plugged in.

1. **Power, first.** Release the cutoff (drive power on). The wheels must stay still: nothing is
   sending commands. Listen for the ESC's arming beep, and turn the front wheels gently by hand: the
   servo should resist (it is powered). If there is no beep and no resistance, look for the round
   button or switch on the ESC's front and try it. If that does nothing, the cutoff may be wired to
   the wrong contact block. Stop and tell me. Press the cutoff again.
2. *(Pi)* `ros2 run uamc_bringup actuator_sweep bench --out ~/a6phys/bench2.jsonl` (`bench1` is the
   flat-battery run). Wait for the prompt, release the cutoff, type `go` and Enter. It runs:
   steering -0.3, 0, +0.3, then small throttle steps up to 0.25, 3 s each, with neutral between.
3. **Steering sign.** Watch the front wheels on the steering steps and write down which way they turn
   for -0.3 and for +0.3 (looking from behind the car). The firmware README expects positive = right.
   We record what really happens either way, and the calibration takes it from the data.
4. **Throttle direction.** On the throttle steps the rear wheels must spin the way that drives the car
   **forward**. If they spin backwards, press the cutoff and stop: the motor wiring or ESC direction is
   wrong, and nothing goes on the ground.
5. **Cutoff under power.** Run the bench sweep again (`--out ~/a6phys/bench3.jsonl`) and press the
   cutoff during a throttle step. The wheels must stop within about a second (coasting). Release
   the cutoff only after the run ends.
6. **Command expiry.**
   - Run it again (`bench4`). During a throttle step press Enter. The wheels must stop at once
     (neutral).
   - Run it again (`bench5`). During a throttle step pull the ESP32's USB cable out of the Pi. The
     wheels must stop within about half a second (the 300 ms watchdog). Plug it back in; I run
     `docker restart uamc-jazzy`.
7. Press the cutoff. Tell me the results. I read the recordings.

| Check | Pass | Fail means |
| --- | --- | --- |
| No commands, power on | wheels still; ESC beeps; servo resists | stop; the ESC or firmware isn't neutral at rest, or no drive power |
| Steering -0.3 / +0.3 | turns one way, then the other, centres at 0 | note it; centring badly needs a servo trim check |
| Throttle steps | rear wheels spin forward, faster with each step | stop if backwards |
| Cutoff during a step | wheels stop | stop: the cutoff doesn't cut drive power |
| Enter during a step | wheels stop at once | stop |
| USB pulled during a step | wheels stop within about 0.5 s | stop: the watchdog isn't working |

U4 passes only if every row passes. Then, and with your agreement, the car may drive on the ground.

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

**Steer run.** *(Pi)* `ros2 run uamc_bringup actuator_sweep steer --note "<surface>, battery full"
--out ~/a6phys/steer1.jsonl`. Each step drives a slow circle or arc. The tightest is about 0.8 m
across. Put the car in the middle of the clear area before each `n`.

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

**Before the first run, settle how to press Arm and Start.** The operator view is a Qt window on
the Pi, which has no screen, and the laptop cannot join the Pi's ROS graph (NAT, above). The two
options are below. Neither has been tried yet, and we choose one before this step.

- **Window over SSH.** WSLg gives the laptop a display, so `ssh -X` could show the Pi's window.
  This needs X forwarding enabled on the Pi and the display credentials passed into the container.
- **A small command-line tool**: arm, start, stop and reset, from a Pi shell. The test
  `practice_smoke.py` already does the same calls. This is a small code change with its own tests,
  and the event needs it too.

Until then, `headless:=true` starts the launch without the window.

1. **Static lane check.** Car in the lane at the start, cutoff pressed. *(Pi)*
   `ros2 launch uamc_bringup practice.launch.py environment:=physical task:=qualification
   headless:=true`. In a second Pi shell I run `car_probe --strict`. With the car centred, the lane
   observation should be valid. Slide the car 5 cm left, then right, by hand: the lane offset
   should change by about 5 cm.
2. **Slow runs.** Release the cutoff. Arm and Start (the method chosen above). The car drives at the
   practice cruise speed (0.16 m/s). Walk beside it with your hand near the cutoff.
3. **Measure.** After each run, record the distance from the car's front bumper to the box (stopping
   clearance), whether any wheel touched a line, and whether the car stayed stopped.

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

## Summary

| Step | Car state | You | I |
| --- | --- | --- | --- |
| Before | — | charge the pack; make the 5 cm board; book the track | — |
| T7b | on, cutoff pressed | power on; give the Pi address | push (with your OK), pull, `pi-setup.sh`, sensor probe |
| T8 | wheels lifted | power check, cutoff, steering, throttle, expiry | read the recordings |
| T9 | drive power off | 20 screen-board photos; 2 floor photos with tape | camera driver, intrinsics and mount |
| T10 | on the ground | throttle and steer sweeps, repositioning | fit and check the calibration |
| — | — | OK to push | calibrations committed; Pi pulls and rebuilds `uamc_bringup` |
| T11 | on the track | choose Arm/Start method; static check, runs, measurements | launch, probe, record |
| T12 | on the track | runs with both trackers | comparison |
