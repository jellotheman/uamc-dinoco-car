# A6-phys camera driver, calibration and ESC research

Researched on 2026-12-10 for task T1 of A6-phys (decisions D5, D6, D7 in the
[A6-phys decisions page](../wiki/2026-12-10-a6-phys-decisions.md)). Source
was read at the exact Jazzy tags: `usb_cam` 0.8.1 (commit `cb2ae6b`),
`v4l2_camera` 0.7.3 (commit `098b1d5`), `image_pipeline` 5.0.13 (commit
`6c3df30`, covers `camera_calibration` and `image_proc`) and `image_common`
5.1.8 (`camera_calibration_parsers`, `camera_info_manager`). Line numbers are
relative to those tags. Legend: [SRC] confirmed in the source, [DOC] docs or
manual only, [INF] inference, [GEN] general knowledge, not verified for our
hardware. Nothing here was run on the Pi. The camera numbers (14.2 fps, MJPEG)
come from the
[vehicle inspection](dinoco-vehicle-inspection.md).

## Summary

1. **Driver: `usb_cam` 0.8.1.** `v4l2_camera` 0.7.3 cannot read MJPEG at all.
2. **Calibration: plain OpenCV** in a small repo tool, cross-checked once
   against `camera_calibration`'s Python class. The mount comes from one
   `solvePnP` with the board corners written directly in `base_link`.
3. **ESC:** keep neutral at 1500 µs for 3 s before any command. Sweep upward
   from neutral in small steps and never go below 1500 µs.

One finding changes the plan: **`lane_perception` rejects any `camera_info`
with a non-zero `D`** (section 1.6), as of `3d07578`. The raw camera needs a
rectify step before it, or `lane_perception` must change. Superseded on
2026-12-10: A6-phys T4 (`3e3451c`) taught `lane_perception` the plumb-bob
and rational-polynomial models with `K` and `D`, so a raw calibrated camera
works without rectification.

## 1. Camera driver

### 1.1 What `lane_perception` needs [SRC]

`ros2_ws/src/uamc_perception/src/lane_perception.cpp` at `3d07578`:

- Subscribes `/camera/image_raw` and `/camera/camera_info`, both with
  `SensorDataQoS` (best effort, depth 5) (lines 54-57). A reliable publisher
  is compatible with a best-effort subscriber.
- Gray conversion uses `cv_bridge::toCvShare(image, MONO8)` (line 88). Any
  colour encoding that `cv_bridge` converts works, so `rgb8`, `bgr8` and
  `mono8` all pass. The course-marking view needs a colour image
  (`isColor`, line 117) and converts to `BGR8` (line 122).
- Refuses the frame ("Waiting for matching rectified camera calibration",
  lines 70-81) unless all of these hold: a `camera_info` exists; both stamps
  are above zero; stamps differ by at most `sensor_timeout_s` (0.35 s);
  `camera_info.header.frame_id == image.header.frame_id`; width and height
  match the image; `P[0]` and `P[5]` are above zero and `P` is finite; and
  **every `D` entry is below 1e-8 in magnitude**.
- Looks up `base_link` in the image's `frame_id` at the image stamp (line
  84). That `frame_id` must therefore be the optical frame on `/tf_static`.
  A static transform answers at any stamp, but the stamp must be above zero.
- Takes the focal lengths and principal point from `P`, not `K` (line 90).

### 1.2 `usb_cam` 0.8.1 [SRC unless noted]

| Topic | Finding |
| --- | --- |
| MJPEG | Supported. `pixel_format: mjpeg2rgb` decodes with libavcodec (FFmpeg) and converts to RGB with `sws_scale` (`include/usb_cam/formats/mjpeg.hpp`, class `MJPEG2RGB` at line 77, `convert` at lines 185-232). `pixel_format: mjpeg` publishes the raw JPEG as `image_raw/compressed` only (`src/ros2/usb_cam_node.cpp:174-183`), which `lane_perception` cannot read. |
| Decode cost | Software decode on the CPU, one JPEG per frame, one conversion. At 640 × 480 and about 14 fps this is small [INF]. Not measured; section 4 lists the check. |
| Output encoding | `rgb8` for `mjpeg2rgb` (`mjpeg.hpp:80-86`). Other formats keep their own (`yuyv` etc.). No `bgr8` option; `lane_perception` converts, so this is fine. |
| Parameters | `video_device`, `image_width`, `image_height`, `framerate`, `pixel_format`, `av_device_format`, `io_method`, `camera_name`, `camera_info_url`, `frame_id`, plus camera controls (`usb_cam_node.cpp:65-85`). |
| Buffer count | Fixed at 4 (`src/usb_cam.cpp:62`). Not a parameter. |
| `video_device` | Opens `video_device` after `resolve_device_path` (`usb_cam_node.cpp:124-131`). See the by-id warning below. |
| `header.stamp` | **The V4L2 buffer timestamp**, not `now()`. `DQBUF` fills `buf.timestamp` (`usb_cam.cpp:125-135`), converted by `calc_img_timestamp` (`include/usb_cam/utils.hpp:106-117`) and copied to the message (`usb_cam_node.cpp:374-376`). |
| Clock conversion | The buffer clock is `CLOCK_MONOTONIC`. A single shift (`CLOCK_REALTIME` minus `CLOCK_MONOTONIC`) is measured once at construction (`utils.hpp:85-100`, `usb_cam.cpp:65`) and added to every frame. Result: a wall-clock stamp that tracks the exposure time. **Superseded for 0.8.1 (2026-12-10): the shift is computed wrongly, see the note under "Timestamp caveat".** |
| `camera_info` | Always published. Without a loadable file the matrices are zero, with `width`, `height` and `frame_id` filled (`usb_cam_node.cpp:143-153`). The header is copied from the image, so the stamps match exactly (`:378-379`). |
| QoS | `image_transport` camera publisher with `rclcpp::QoS{100}` (`:46-49`): reliable, keep last 100. Compatible with our best-effort subscribers. `image_transport_plugins` are a dependency, so `compressed` and other transports are advertised too; they encode only when subscribed [INF]. |
| Topic names | `image_raw` and `camera_info`, relative to the node. Run in namespace `camera` to get `/camera/image_raw` and `/camera/camera_info`. |
| Device loss | **Crashes.** `grab_image` waits up to 5 s in `select` and then throws a `const char *` (`usb_cam.cpp:630-645`). Errors from `DQBUF` throw `std::runtime_error` (`:125-131`). `update()` (`usb_cam_node.cpp:420-435`) does not catch them, so the process terminates. There is no reconnect. Use launch `respawn` or let the mission's camera-staleness check stop the car. |
| Decode failure | The destination buffer is zeroed first (`mjpeg.hpp:189`). If a JPEG fails to decode, the function returns and a black frame is published with a fresh stamp [SRC, behaviour inferred from the return paths]. |
| arm64 | `ros-jazzy-usb-cam 0.8.1-1noble…` is in the ROS apt Packages index for arm64 (checked 2026-12-10). |

**By-id path warning.** `resolve_device_path` turns a symlink into
`"/dev/" + read_symlink(path)`. A udev by-id link points to `../../video0`,
so the result is `/dev/../../video0`, which resolves to `/video0` [SRC for the
string logic; the by-id target form is [GEN]]. `std::filesystem` path
arithmetic confirms the result. So `video_device:=/dev/v4l/by-id/...` is
likely to fail the driver's own device check (`usb_cam_node.cpp:156-166`).
Safe options: pass the stable path through Docker as a device node with a
fixed name (for example `--device /dev/v4l/by-id/<id>-video-index0:/dev/uamc_camera`,
[GEN], untested), or use a udev rule that creates a link in `/dev` itself
(target `video0`, which resolves correctly). Verify on the Pi. By-id lists
`-video-index0` (capture) and `-video-index1` (metadata); use index0.

**Timestamp bug in 0.8.1 (car finding, 2026-12-10).** The claim above that the stamp tracks the
exposure time is superseded for the apt release 0.8.1. `get_epoch_time_shift_us()`
(`include/usb_cam/utils.hpp:97`) computes `tv_sec * 1000000 + tv_usec / 1000.0`, dividing
microseconds by 1000, so the realtime-minus-monotonic shift loses its sub-second part and every
stamp is early by a random 0 to 1 s, fixed per node start. On the Pi the stamp lag was 276 ms in
one run and 762 ms in the next, while raw V4L2 buffers reached the host 32 to 36 ms after their
timestamps. Mission treats a lane observation older than `sensor_timeout_s` (0.35 s, by stamp) as
stale, so lane following would fail. Upstream fixed it in `ee0a2f76` ("Keep units as
microseconds"), merged as `501af3d428513b2fd520b7a087ba5774b4d6181d` (PR #338): exactly 0.8.1 plus
that one-line change. No release contains it yet. Built from source at that commit on the Pi, the lag was
36.7 ms p50 on two separate starts at 14.1 fps. The Pi now builds `usb_cam` from that commit
(`ros2_ws/pi-drivers.repos`); return to the apt package once a release includes the fix.

**Timestamp caveat.** The stamp is the camera's exposure-time estimate, which
is what A3 and perception want. But the realtime shift is measured once. If
the Pi's clock steps after the node starts (for example NTP syncing a Pi that
booted without a clock), all later stamps are off by the step. Start the
camera after time sync, or compare the stamp with `now()` in the
on-car probe. [INF]

Kernel meaning of the V4L2 timestamp [DOC,
[V4L2 buffer docs](https://docs.kernel.org/userspace-api/media/v4l/buffer.html)]:
for capture streams it is "the time when the first data byte was captured".
`V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC` means it comes from `CLOCK_MONOTONIC`.
`V4L2_BUF_FLAG_TSTAMP_SRC_SOE` means it was taken "when the exposure of the
frame has begun". The inspection saw start-of-exposure stamps from this
camera.

**Timer behaviour.** `usb_cam` polls with a wall timer at `1000 / framerate`
ms (`usb_cam_node.cpp:211-215`) and blocks inside `select` until a frame
arrives. Each tick takes at most one frame. If `framerate` is set below what
the camera delivers, frames queue in the 4 driver buffers and the image
gets older. Leave `framerate` at or above the camera's real rate (30 here,
which the camera cannot reach and so never backs up).

### 1.3 `v4l2_camera` 0.7.3 [SRC]

| Topic | Finding |
| --- | --- |
| MJPEG | **Not supported.** Only `YUYV`, `UYVY` and `GREY` get an encoding (`src/v4l2_camera_device.cpp:227-240`). Any other format logs "not supported yet" and publishes an image with no encoding. The default `pixel_format` is `YUYV` (`src/parameters.cpp:67`). |
| Frame rate | No `framerate` parameter and no `S_PARM` call anywhere in `src/`. |
| Stamp | `now()` taken in the capture thread **after** the buffer was copied out (`src/v4l2_camera.cpp:88`, `:97`). The V4L2 buffer timestamp is ignored. 0.7.3 has no `use_v4l2_buffer_timestamps` option. |
| Output encoding | `output_encoding` (default `rgb8`), converted with `cv_bridge::cvtColor` (`:284`). |
| `camera_info` | Published always. Without a loadable URL it is blank with width and height (`:101-108`). |
| QoS | `rmw_qos_profile_default` with QoS overriding allowed (`:41-47`): reliable, keep last 10. |
| Device loss | A failed `DQBUF` returns null and the thread retries every 10 ms, logging an error each time (`:80-86`). No crash and no reconnect. |
| Buffers | 4, fixed (`v4l2_camera_device.cpp:467`). |

A YUYV mode is possible on a USB 2.0 webcam, but uncompressed 640 × 480 YUYV
is 18 Mbit/s per 30 fps, and many webcams drop their frame rate in YUYV. The
inspection measured MJPEG only. `v4l2_camera` also stamps late.

### 1.4 Recommendation: `usb_cam` 0.8.1

Reasons: MJPEG works, the stamp comes from the driver clock, and device loss
is loud (a crash that `respawn` or the staleness check can see). It matches
the 640 × 480 MJPEG decision (D5). The fallback in D5 (port v1's Python node)
is not needed. v1's node stamps with host read completion and has no
reconnect, which is worse on both counts.

Exact parameters (`ros2_ws` physical profile, node in namespace `camera`):

```yaml
camera:
  usb_cam:
    ros__parameters:
      video_device: "/dev/video0"       # see the by-id warning above
      pixel_format: "mjpeg2rgb"
      av_device_format: "YUV422P"
      image_width: 640
      image_height: 480
      framerate: 30.0
      io_method: "mmap"
      camera_name: "uamc_camera"
      frame_id: "camera_optical_frame"  # the optical frame on /tf_static
      camera_info_url: "file:///<path>/camera_info.yaml"
      brightness: -1                    # declared default is 50; -1 leaves it alone
      contrast: -1
      saturation: -1
      sharpness: -1
      gain: -1
      auto_white_balance: true
      autoexposure: true
      autofocus: false
      focus: -1
```

Run: `ros2 run usb_cam usb_cam_node_exe --ros-args -r __ns:=/camera
--params-file <file>`. Notes:

- `camera_info_url` accepts `file:///abs/path` or `package://pkg/path`
  (`camera_info_manager.cpp:425-440`). The file must end in `.yaml`, `.yml`
  or `.ini` (`camera_calibration_parsers/src/parse.cpp`). A missing file only
  logs a warning and the driver publishes a zero matrix, so the profile
  loader must check the file itself.
- `camera_name` in the file against the parameter only logs a warning
  (`camera_info_manager.cpp:294-298`).
- Auto exposure (`autoexposure: true`, default) is what usually lowers the
  frame rate of a webcam in dim light. The 14.2 fps seen at both sizes
  suggests exposure-limited output [INF]. A fixed exposure
  (`autoexposure: false`, `exposure: <value>`) would hold the rate but changes
  the lane paint brightness that `lane_min_brightness` (145) relies on. Decide
  at T9 with real images. `autoexposure: false` sets `exposure_auto` to
  manual through the `v4l2-ctl` command (`usb_cam_node.cpp:327-337`,
  `usb_cam.cpp:707`), so the container needs `v4l-utils` (an install
  dependency of the package).
- The driver logs the supported modes at start. Confirm the log says the
  requested 640 × 480 MJPEG mode was accepted. `VIDIOC_S_FMT` may change the
  size (`usb_cam.cpp:440`) and the driver does not re-read it [INF]. A
  mismatch would show up as `lane_perception` "waiting for calibration" or a
  garbled image.

### 1.5 `camera_info` without a file

Both drivers publish a `camera_info` with zero matrices. `lane_perception`
then reports "Waiting for matching rectified camera calibration". That is the
right failure, but the launch should refuse to start without the file, as T6
already plans.

### 1.6 Rectified input: a gap in the plan

`lane_perception` accepts only a `camera_info` whose `D` is zero and takes its
geometry from `P`. A real calibration has a non-zero `D`. So a calibrated
`usb_cam` stream **is rejected** as written. Options:

1. **Rectify, then feed perception.** `image_proc` 5.0.13 `RectifyNode`
   subscribes `image` and `camera_info`, publishes `image_rect`, and keeps the
   header (`image_proc/src/rectify.cpp:60-150`). It rectifies with the `P` in
   the file. It does not republish `camera_info`, so a small repo node (or the
   calibration tool) must publish a second `camera_info` with `D = 0`,
   `K = P[:3,:3]`, `R = I` and the same header. Remap `lane_perception`'s two
   inputs to `image_rect` and that topic. Costs one extra image copy and
   remap at 640 × 480, small [INF].
2. **Write a rectified file for the driver and rectify elsewhere.** The same
   idea with the tool writing two files, raw (with `D`) and rectified.
3. **Change `lane_perception`** to undistort itself, or to project points
   through `D`. Larger change to reviewed perception code.

Recommendation: option 1. `image_proc` is maintained and the extra node is a
dozen lines. A Lenovo webcam at 640 × 480 usually has visible but modest
distortion [GEN]. Check the fitted `D` before deciding it can be ignored:
setting `D = 0` by hand would put errors of several pixels at the image edge
into the ground projection. Rectification with `getOptimalNewCameraMatrix`
alpha 0 (what `camera_calibration` uses, `calibrator.py:843`) crops to
valid pixels, so `P` has a higher focal length than `K`. Use `P` everywhere
downstream, including for the mount fit in section 2.3.

## 2. Offline camera calibration

### 2.1 `camera_calibration` 5.0.13 tarfile mode [SRC]

- Entry points: `cameracalibrator`, `cameracheck`, `tarfile_calibration`
  (`setup.py:31-37`).
- CLI (`nodes/tarfile_calibration.py:151-195`):
  `tarfile_calibration TARFILE --mono -s 6x5 -q 0.05 [--fix-principal-point]
  [--fix-aspect-ratio] [--zero-tangent-dist] [-k NUM] [--visualize]`.
  `-s` is **inner corners** `cols x rows`, `-q` is the square size in
  metres. Defaults are `8x6` and `0.108`. `--mono` is required for a single
  camera; without it the stereo calibrator runs.
- Tarball layout (`calibrator.py:1066-1072`): members whose names start with
  `left` and end in `.png` or `.pgm`. **`.jpg` is ignored.** Example:
  `left-0000.png`. The GUI writes the same names plus `ost.yaml` and
  `ost.txt` (`calibrator.py:1046-1064`).
- Output: the CLI **prints the old INI "oST" text to stdout and writes no
  file** (`tarfile_calibration.py:64`). The `ost()` text asserts a length under
  525 bytes (`calibrator.py:658`), which a rational model can exceed.
  `ost.yaml` is produced by `MonoCalibrator.yaml()` (`calibrator.py:898`),
  which the CLI does not call. `--upload` calls `rclpy.ServiceProxy`, which does
  not exist in rclpy (line 69), so it is broken. `--visualize` needs a display.
- The YAML from `yaml()` has the keys that `camera_calibration_parsers` reads:
  `image_width`, `image_height`, `camera_name`, `camera_matrix`,
  `distortion_model`, `distortion_coefficients`, `rectification_matrix`,
  `projection_matrix` (`calibrator.py:662-703`;
  `parse_yml.cpp:67-74`, `:210-273`).
- It runs `cv2.calibrateCamera`, then `getOptimalNewCameraMatrix(alpha=0)` for
  `P` (`calibrator.py:800-845`). Default 2 radial terms plus tangential.
- Corner detection rejects any board with a corner within 8 px of the image
  edge (`calibrator.py:210-225`) and runs `cornerSubPix`. Keep the board
  inside the frame.
- Needs ROS Python packages (`cv_bridge`, `rclpy`) to import the CLI.

### 2.2 Recommendation: plain OpenCV in a repo tool

Use `cv2.findChessboardCorners` (6, 5) plus `cornerSubPix`,
`cv2.calibrateCamera`, and write the YAML in the same layout as
`lryaml()`. Reasons:

- The stock CLI writes no file and cannot read JPEG; wrapping it means
  re-creating most of it anyway.
- A repo tool has no ROS import cost and can be tested on synthetic images
  (the T4 acceptance test).
- It can gate on quality: image count, coverage of the frame, per-image
  reprojection error, overall RMS, and the size of `D`.
- It can also write the rectified `camera_info` (section 1.6) in the same
  run.

Keep the tarball path as a cross-check: once, on the real images, run
`MonoCalibrator([ChessboardInfo(n_cols=6, n_rows=5, dim=0.05)], flags)`
from `camera_calibration` (in a Jazzy shell) on the same images and compare
`K` and `D`. Agreement within a pixel or two confirms the tool. Details to
get right:

- Use inner corners 6 × 5 with the long side along the image x axis, or try
  both `(6, 5)` and `(5, 6)` pattern sizes. Some OpenCV versions fail on a
  board rotated 90 degrees [INF], so the tool should try both.
- Take about 20 images spread over the frame, tilted in several directions,
  at the 640 × 480 mode that the car will run. Calibration is valid only for
  that mode.
- Fix `K` model flags to match the lane use: default plumb-bob (`k1`, `k2`,
  `p1`, `p2`, `k3` fixed to zero, as the `camera_calibration` default does).
  Report `K`, `D`, RMS and the worst image.
- Set `camera_name` to match the driver parameter to avoid the warning.

## 3. Mount from one image of the board on the floor

### 3.1 Frame conventions [DOC]

- `base_link` ([REP 105](https://www.ros.org/reps/rep-0105.html), axes per
  [REP 103](https://www.ros.org/reps/rep-0103.html)): x forward, y left, z
  up, origin at the rear-axle centre (the A-series choice). The floor is at
  `z = -rear_axle_height`, so `-0.042` here.
- ROS optical frame (REP 103 "suffix frames", used by `camera_optical_frame`):
  x right, y down, z forward out of the lens. **This is identical to the
  OpenCV camera frame.** So `solvePnP` output is in the right frame for
  `frame_id` with no extra flip.
- A body-aligned camera frame (`camera_link`, x forward, y left, z up)
  converts to the optical frame with
  `R_body_optical = [[0,0,1],[-1,0,0],[0,-1,0]]` (columns are the optical x, y,
  z axes written in body coordinates: right = -y, down = -z, forward = +x).
- `lane_perception` looks up the transform "image frame in, `base_link` as
  source" (`lookupTransform(image.frame_id, "base_link", stamp)`), so
  publish a static transform with parent `base_link` and child the optical
  frame. tf2 inverts it as needed.

### 3.2 The math

Write the 30 inner-corner positions **directly in `base_link`**. Put the
board on the floor with its rows and columns parallel to the car's axes (tape
the corner position and edges, measure the reference corner's forward and
left offset from the rear axle). With the reference corner at
`(x0, y0)`, a 5 cm grid with columns running to the right of the car and rows
running away from it:

```text
corner(r, c) = (x0 + 0.05 * r,  y0 - 0.05 * c,  -rear_axle_height)
```

(Adjust signs to the real layout, and order the points as OpenCV returns
them: row-major, 6 per row.) Run `cv2.solvePnP(object_points, corners, K, D)`
on the image. On a rectified image use `K = P[:3,:3]` and `D = 0`. The result
maps `base_link` to the optical frame: `X_optical = R * X_base + t`. Then

```text
R_base_optical = R^T
p_camera_in_base = -R^T t           # camera position: x, y, z in base_link
```

These are exactly the `base_link` to camera optical transform
(`R_base_optical`, `p_camera_in_base`) to publish. For the human-readable
angles, remove the body-to-optical turn and read ZYX angles:

```text
R_base_body = R_base_optical @ R_body_optical^T
yaw   = atan2(R_base_body[1,0], R_base_body[0,0])
pitch = asin(-R_base_body[2,0])     # positive = nose down, REP 103 right-hand y
roll  = atan2(R_base_body[2,1], R_base_body[2,2])
```

Publish with `tf2_ros static_transform_publisher` (parent `base_link`, child
the optical frame, translation `p_camera_in_base`, quaternion from
`R_base_optical`). Compare `p_camera_in_base` with the hand estimate
(0.235, 0, 0.163 m above `base_link`) and `pitch` with the 15-30 degree guess.

I checked the formulas with a synthetic render: a camera at
(0.235, 0, 0.163) with 20.05 degrees of pitch and 1.15 degrees of yaw, a 6 × 5
board at 5 cm, 0.3 px of corner noise. The recovered pose was
(0.2349, -0.0001, 0.1627) m, 20.01 degrees and 1.16 degrees. The script is at
`/tmp/claude-1000/-home-sreer-projects-uamc-v2/3897db1c-56b3-4dc8-92b0-ec1aca521778/scratchpad/t1s/mount_check.py`
(a scratch file, not in the repo). T4's tool should include this as a test.

### 3.3 What the one image does and does not fix

- The floor plane alone fixes height, pitch and roll. These do not depend on
  where the board is. They are the values that matter most for ground
  projection.
- Forward offset, lateral offset and yaw come from the board's placement, so
  they are only as good as the tape measurements. A 5 mm placement error is
  a 5 mm error in `x`. A 1 degree error in aligning the board with the car's
  axis is a 1 degree error in yaw.
- Detect the rectified or raw image consistently. Do not mix raw corners
  with `P`.
- Take a second image with the board at a different spot and compare. Two
  fits within a few millimetres and a fraction of a degree support each
  other. Report the spread in the evidence note.

## 4. Open checks on the Pi

Not verifiable from the repo or WSL:

- Decode CPU: run `usb_cam` at 640 × 480 and read `top` for the process
  (the inspection's OpenCV read plus resize was about 15 % of one core).
- Whether the by-id path works (section 1.2), and the Docker device mapping.
- That the driver accepts 640 × 480 MJPEG at 30 requested and what rate it
  delivers.
- Stamp age: compare `now() - header.stamp` for several seconds. The
  inspection saw host receipt about 36 ms p95 after start of exposure at
  720p.
- Behaviour on unplug (expected crash and respawn).

## 5. Hobby RC ESC behaviour

**Source quality.** The vendor manuals could not be read: the PDFs fetched
from [Hobbywing QuicRun 1625/1060/860](https://www.hobbywing.com/en/uploads/file/20221015/f60b7ebe160a7b283927ae8916d36763.pdf)
and the [Absima brushed ESC manual](https://downloads.absima.com/english/ESCBD/Brushed-esc-manual-2100003-4-ENGLISH.pdf)
use compressed, font-encoded text that I could not extract. The lines below
come from a search summary of those manuals plus general RC knowledge. Treat
them as [GEN]. **Our ESC's make, mode and settings are unknown.**

What the search summary reported from the manuals:

- Hobbywing's QuicRun manual describes a power-on routine: transmitter on,
  throttle at neutral, wait about 3 s while the ESC self-tests and does an
  "automatic throttle calibration", confirmed by a beep. Recalibrate after
  changing transmitter, trim or end-point settings.
- Three running modes: forward with brake only, forward/reverse with brake
  ("double-click"), and forward/reverse.
- In the forward/reverse-with-brake mode the first push into the reverse zone
  only brakes. A second push reverses, and only once the motor has stopped.
  If it has not stopped, return to neutral and push again. The stated
  purpose is to avoid accidental reverse while braking.
- A "drag brake" setting imitates the light braking of a coasting brushed
  motor.

General knowledge [GEN]:

- Pulse widths are about 1000 to 2000 µs at 50 Hz with neutral at 1500 µs.
  The pulse is fixed by the transmitter's end points on a real receiver. Here
  the firmware sends neutral 1500 µs with a ±300 µs span, so full forward is
  1800 µs. Some ESCs calibrate their own neutral and end points from the
  pulses they see at power-on (as above). An ESC that learns neutral from
  the first pulses could learn a wrong neutral if the controller sends
  0 or 1000 µs while booting. The firmware's 3 s of neutral at start
  (`uamc_firmware/README.md` line 175) covers this only if the ESC is powered
  after, or at the same time as, that neutral begins. Power the controller
  first, or power both together, and never reset the controller while the ESC
  is live.
- A neutral zone (dead band) around 1500 µs exists in all of them: pulses
  inside it produce zero throttle. Typical sizes are a few percent of travel
  (roughly 20 to 50 µs on a ±500 µs scale) [GEN, not for our ESC]. Beyond it
  the output usually rises with the pulse, but a motor needs a minimum duty
  to overcome friction and a sensorless brushless motor may cog or stutter
  at low duty. So "just above neutral" often gives nothing, then a jump to
  slow motion.
- Reverse: from forward, a pulse below neutral brakes first. Do not use it.
- Failsafe: with no pulse, most ESCs stop or hold neutral after a short
  time; the firmware's 300 ms watchdog drives the output back to neutral
  (`uamc_firmware/README.md` lines 175-180).

### Implications for the throttle sweep (T5, T10)

- Command only values at or above 1500 µs (throttle >= 0). Never touch the
  reverse side, so the double-click behaviour cannot bite.
- Hold neutral for at least 3 s after the ESC powers up before the first
  step, and return to neutral for a short hold between steps so the motor
  stops and the encoder reads zero.
- Start low and step in small increments, for example 10 µs steps on the
  300 µs span (throttle 0.033), holding each step 1 to 2 s. Stop at the first
  step where the encoder moves. That step is the "start of motion" value;
  everything lower is the dead band and static friction. Record the
  encoder speed at each held step after the car has settled.
- The first motion may be a jump from standstill, so the lowest steady speed
  may be well above what the model expects. Report the minimum steady speed
  and the lowest throttle that keeps moving from rest. A car at rest needs a
  higher throttle to start than to keep going, so also step downward from a
  running throttle once to see where it stops [GEN].
- Keep streaming frames (the watchdog is 300 ms) and cap throttle and run
  length, as the plan already requires.
- Unverifiable here: our ESC's dead-band width, its running mode (reverse
  allowed or not), whether it self-calibrates neutral at power-up, its drag
  brake and its current limit. The sweep itself measures the first
  three on the car.

## Sources

- `usb_cam` 0.8.1: <https://github.com/ros-drivers/usb_cam/tree/0.8.1>
- `v4l2_camera` 0.7.3: <https://gitlab.com/boldhearts/ros2_v4l2_camera/-/tree/0.7.3>
- `image_pipeline` 5.0.13 (`camera_calibration`, `image_proc`):
  <https://github.com/ros-perception/image_pipeline/tree/5.0.13>
- `image_common` 5.1.8 (`camera_calibration_parsers`, `camera_info_manager`):
  <https://github.com/ros-perception/image_common/tree/5.1.8>
- V4L2 buffer timestamps:
  <https://docs.kernel.org/userspace-api/media/v4l/buffer.html>
- REP 103 and REP 105: <https://www.ros.org/reps/rep-0103.html>,
  <https://www.ros.org/reps/rep-0105.html>
- ROS apt arm64 index (`dists/noble/main/binary-arm64/Packages.gz`, checked
  2026-12-10): `usb_cam` 0.8.1, `v4l2_camera` 0.7.3, `camera_calibration`
  5.0.13, `image_proc` 5.0.13, `camera_info_manager` 5.1.8.
