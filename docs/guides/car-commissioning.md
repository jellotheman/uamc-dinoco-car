# Car commissioning runbook

Step-by-step procedure for one person at the Dinoco car with a laptop and a tape measure: set up
the Pi, bench-test the drive path with the wheels in the air, calibrate the camera and the
actuators, then drive the Qualification course. It covers A6-phys tickets T7 to T12 in the
[A6-phys plan](../development/plans/2026-12-10-a6-phys-physical-trial.md). Command reference is in
the [bringup README](../../ros2_ws/src/uamc_bringup/README.md); this page says what to do, in what
order, what counts as a mistake and how to recover.

Everything here happens **on the car**. Nothing on this page has been proven by the simulator.

## Words used here

- **Drive power**: the battery feeding the ESC (the motor's speed controller) and, through it,
  usually the steering servo. **Cutoff**: the red mushroom switch at the back; pressed, drive power
  is off.
- **Neutral**: steering centred, motor not driven. The firmware goes to neutral by itself 300 ms
  after the last valid command (the **watchdog**).
- **Wheels lifted**: the car stands on a box or stack of books under the chassis so all four wheels
  spin freely in the air and the car cannot fall or roll off.
- **The Pi terminal**: an SSH session to the Pi, then `docker exec -it uamc-jazzy bash` and
  `source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash`. Commands below marked
  *(Pi)* run there.

## Safety rules for every session

1. Before any step that can move a wheel, put your hand on the cutoff, or keep it within one step.
   If anything moves that you didn't expect, press it first and think later.
2. Nothing moves on the ground until the bench test (T8) has passed every row.
3. Keep cables off the wheels and out of the car's path. A snagged cable makes the wheels slide and
   the odometry lie (seen in A5).
4. One program owns the ESP32 at a time. `actuator_sweep` refuses to start while the launch runs,
   and the reverse; stop one before starting the other.
5. Press **Enter** in the sweep's terminal to stop a moving step at once. Ctrl-C also stops it.

## T7 · Pi setup (car on, drive power isolated)

**You:** switch the car on with the cutoff pressed, and tell me when the Pi is online. **I:** pull
the branch on the Pi (after you approve the push), recreate the container with the camera mapped,
run `./scripts/pi-setup.sh`, and report its check list.

Then flash the firmware (you, at the laptop):

1. Keep the cutoff pressed. Connect the ESP32's USB cable to the laptop (not the Pi) for flashing.
2. In Arduino IDE open `ros2_ws/src/uamc_firmware/dinoco_esp32/dinoco_esp32.ino` from the
   `A6-phys` checkout (on Windows through `\\wsl.localhost\Ubuntu-24.04\home\sreer\projects\uamc-a6-phys\...`).
3. Check `config.h` says `#define UAMC_ENABLE_DRIVE 1`. Board **ESP32 Dev Module**, the ESP32's port.
   Upload.
4. Open Serial Monitor at 115200. After about 3 s you should see `READY,UAMC,2,DRIVE`, then a
   stream of `I1,...` and `W1,...` lines. Close Serial Monitor.
5. Move the USB cable back to the Pi.

**I** then run the sensors-only launch and `car_probe` for 20 s: the IMU about 50 Hz, wheel about
100 Hz, scan about 10 Hz, camera frames arriving, all diagnostics OK.

| Mistake | How you notice | Recovery |
| --- | --- | --- |
| Uploaded with `UAMC_ENABLE_DRIVE 0` | Serial Monitor shows `READY,UAMC,1,SENSORS` | Set it to 1, upload again |
| Wrong board or port | Upload fails or the monitor shows nothing | Pick the right port, unplug and replug, retry |
| Cable left on the laptop | The Pi probe sees no IMU or wheel data | Move the cable to the Pi, then I restart the container |

## T8 · U4 restrained bench test (wheels lifted)

Goal: prove the cutoff works, the steering turns the right way, and the car goes to neutral when
commands stop. You run the sweep yourself in the Pi terminal on the laptop next to the car.

Set up: car on the box, wheels free, nothing within 30 cm of the wheels, cutoff pressed.

1. **Cutoff, first.** Release the cutoff (drive power on). The wheels must stay still: nothing
   is sending commands. Press the cutoff again.
2. *(Pi)* `ros2 run uamc_bringup actuator_sweep bench --out bench1.jsonl`. Wait for the prompt, release
   the cutoff, type `go` and Enter. It runs: steering -0.3, 0, +0.3, then small throttle steps
   up to 0.25, 3 s each, neutral between.
3. **Steering sign.** Watch the front wheels on the steering steps and write down which way they turn
   for -0.3 and for +0.3 (looking from behind the car). The firmware README expects positive = right;
   we record what really happens either way, and the calibration takes it from the data.
4. **Throttle direction.** On the throttle steps the rear wheels must spin the way that drives the car
   **forward**. If they spin backwards, press the cutoff and stop: the motor wiring or ESC direction is
   wrong, and nothing goes on the ground.
5. **Cutoff under power.** Run the bench sweep again and press the cutoff during a throttle step. The
   wheels must stop within about a second (coasting). Release it only after the run ends.
6. **Command expiry.** Run it again; during a throttle step press Enter. The wheels must stop at once
   (neutral). Run it again; during a throttle step pull the ESP32's USB cable out of the Pi. The wheels
   must stop within about half a second (the 300 ms watchdog). Plug it back in; I restart the container.
7. Press the cutoff. Tell me the results; I check the recordings.

| Check | Pass | Fail means |
| --- | --- | --- |
| No commands, power on | wheels still | stop; the ESC or firmware isn't neutral at rest |
| Steering -0.3 / +0.3 | turns one way, then the other, centres at 0 | note it; centring badly needs a servo trim check |
| Throttle steps | rear wheels spin forward, faster with each step | stop if backwards |
| Cutoff during a step | wheels stop | stop: the cutoff doesn't cut drive power |
| Enter during a step | wheels stop at once | stop |
| USB pulled during a step | wheels stop within about 0.5 s | stop: the watchdog isn't working |

U4 passes only if every row passes. Then, and with your agreement, the car may drive on the ground.

## T9 · Camera calibration (drive power off)

Print the board: the TechFest start board, 7 × 6 squares of 5 cm (35 × 30 cm). Check with the tape
that 7 squares measure 35.0 cm; if not, the printer rescaled it, so reprint at 100 %. Tape it to
something flat and stiff (cardboard).

**Photos for the lens (about 20).** *(Pi)* `ros2 run uamc_bringup camera_capture --output cal1`.
Hold the board in front of the camera and press Enter for each photo:

- fill the frame in some photos and keep it small in others;
- put it in each corner and at each edge of the image;
- tilt it about 30° left, right, up and down in several photos;
- hold still; a blurred photo is a mistake (the tool says `board NOT found, retake`).

Then I run `camera_intrinsics cal1`. It rejects the set if fewer than 10 photos are good or the
fit is poor, and names the worst photos to retake.

**Photo for the mount (2 photos).**

1. Car on the floor, level, wheels straight. Mark the rear-axle centre on the floor with tape (halfway
   between the rear wheel centres, directly below the axle).
2. Lay the board flat on the floor in front of the car, centred, its 30 cm side across the car, its
   sides parallel to the car. Measure from the axle mark forward to the **near edge of the printed
   squares** (not the paper): aim for 0.50–0.60 m. Write it down to the millimetre.
3. *(Pi)* `ros2 run uamc_bringup camera_capture --output mount1 --count 1`, press Enter.
4. Move the board about 15 cm further away, measure again, take a second photo into `mount2`.

| Mistake | Effect | Recovery |
| --- | --- | --- |
| Measured to the paper edge | `x` wrong by the white margin | remeasure to the squares |
| Board not square to the car | yaw and sideways offset wrong | the two photos disagree; redo both |
| Board under 0.45 m away | part of it out of frame, `board NOT found` | move it further |

## T10 · Actuator sweep (on the ground)

Only after T8 passed. Use the blanket or sheet course area, held flat, at least 2.5 m long, with
nothing in the way. The car starts at one end pointing along it.

**Throttle run.** *(Pi)* `ros2 run uamc_bringup actuator_sweep throttle --note "blanket, battery full"
--out throttle1.jsonl`. Type `go`. After each step the car stops and the tool prints how far it went
and what comes next. Carry the car back to the start, point it straight, then type `n` and Enter for
the next step. Press Enter at any time during a step to stop.

**Steer run.** *(Pi)* `ros2 run uamc_bringup actuator_sweep steer --note "blanket, battery full"
--out steer1.jsonl`. Each step drives a slow circle or arc; the tightest is about 0.8 m across. Put
the car in the middle of the clear area before each `n`.

Then I run `actuator_fit` and `calibration_check`. The fit reports the full-lock radii next to your
taped 0.341 m left and 0.410 m right. If the right lock comes out smaller than the profile's limit, I
lower the steering limit and minimum radius together, never widen the table.

| Mistake | How you notice | Recovery |
| --- | --- | --- |
| A step drives off the course | car leaves the sheet | press Enter; the run ends; start a new run with a new `--out` |
| Car not at rest when you type `n` | the tool ignores it | wait for the prompt |
| Sheet bunches under the wheels | the step's distance is short or the fit rejects `unsettled` | weigh the sheet down; redo the run |
| Battery low | later steps slower than earlier ones; the fit rejects `non_monotonic` | charge; redo |

## T11 · Qualification on the taped course

Tape the course on the dark sheet: two lines 37 cm apart centre to centre (35 cm clear for 2 cm
tape), a straight of 1.5–2 m and, if there is room, a quarter circle with the inner line at 0.48 m
and the outer line at 0.85 m from the circle's centre. Put a box about 16 cm tall in the lane near
the far end.

1. **Static lane check.** Car in the lane at the start, cutoff pressed. *(Pi)*
   `ros2 launch uamc_bringup practice.launch.py environment:=physical task:=qualification`. I run
   `car_probe`: the lane observation should be valid with the car centred. Slide the car 5 cm left,
   then right, by hand: the lane offset should change by about 5 cm.
2. **Slow runs.** Release the cutoff. Start the run from the operator view. The car drives at the
   practice cruise speed (0.16 m/s). Walk beside it with your hand near the cutoff.
3. **Measure.** After each run: the distance from the car's front bumper to the box (stopping
   clearance), whether any wheel touched a line, and whether the car stayed stopped.

| Measure | How | Record |
| --- | --- | --- |
| Stopping clearance | tape from the front bumper to the box face | cm |
| Lane keeping | did any tyre touch or cross a line? where? | yes/no and place |
| Standstill | car still 5 s after stopping | yes/no |

## T12 · RPP on the car

The same course and checks with `tracker:=rpp` added to the launch command, three runs each with
`lane_steering` and `rpp`. You pick the default tracker from the results.

## Summary

| Step | Car state | You | I |
| --- | --- | --- | --- |
| T7 | on, cutoff pressed | power on; flash DRIVE firmware | push (with your OK), container, setup, sensor probe |
| T8 | wheels lifted | cutoff, steering, throttle, expiry checks | read the recordings |
| T9 | drive power off | print board; 20 photos; 2 floor photos with tape | compute intrinsics and mount |
| T10 | on the ground | throttle and steer sweeps, repositioning | fit and check the calibration |
| T11 | taped course | course, static check, runs, measurements | launch, probe, record |
| T12 | taped course | runs with both trackers | comparison |
