# Practice simulation

## First working simulation

The default [qualification practice scene](../../ros2_ws/src/uamc_sim/README.md)
has a marked straight and curve and a fixed obstruction. After
[building and sourcing the workspace](../../ros2_ws/src/README.md), launch it
with the operator view and automatic recording.

```bash
ros2 launch uamc_bringup practice.launch.py
```

Use [practice bringup](../../ros2_ws/src/uamc_bringup/README.md) for recording,
headless operation and isolated replay. The
[first demonstration checks](../design/verification-validation.md#first-working-simulation)
and [first-increment acceptance](../design/verification-validation.md#first-increment-acceptance)
specify the evidence required.

### The practice operator's path

1. Launch the default practice session from one documented entry point. It
   opens the operator view, starts automatic recording and stays disarmed.
2. Verify the displayed practice setup and wait for **Ready** or read the
   blocker. Select **Arm**, wait for confirmation, then select **Start**.
3. Follow run progress and use **Stop** to end an active run. Read the
   confirmed outcome and reason, and use measured motion to confirm
   standstill. The view marks missing live status as unknown.
4. End the launch and open the recording from its reported location. Launch
   again to repeat from the same starting conditions.

The standard visual run needs one terminal. Use the same launch and defaults
for headless checks. Scene overrides, additional RViz displays and isolated
playback support development and diagnosis. After the first working
demonstration, close the [first-increment checks](../design/verification-validation.md#first-increment-acceptance)
for recorded scoring, faults, repeatability and replay.
