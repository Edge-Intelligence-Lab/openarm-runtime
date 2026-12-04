# PICO to Classic arms

This optional Runtime command serves one HTTPS WebXR page for Classic
arm teleoperation. It uses Runtime's CAN transport, joint limits,
gravity compensation and `DifferentialIK`.
See [PICO design principles](../../docs/pico-design.md) for why hardware
deployment, task selection, and recording are configured separately.

## Install and configure

Use Python 3.12 on a Linux workstation with the verified Classic SocketCAN
and SDK setup. From a clean checkout:

```sh
uv sync --extra pico-classic --extra follower
uv run openarm-runtime pico-classic --smoke
```

Copy the two JSON examples to a machine directory outside the checkout:

- `classic.example.json` identifies the CAN interfaces and points to the
  machine's existing **active** right-arm gravity profile. Use verified
  motor IDs and encoder zeros, then set `mapping_verified` to true. See
  [gravity configuration](../../docs/gravity.md).
- `ik.example.json` is a starting point for the stock arm. Download the
  [pinned OpenArm URDF](https://raw.githubusercontent.com/enactic/openarm_description/4fe8e42bc4377914c0e800ac1739b1b897fcca3a/assets/robot/openarm_v2.0/urdf/example/v2.urdf)
  beside it as `openarm-v2.urdf`. The loader verifies its SHA-256.
  Confirm the ordered J1–J7 signs, offsets, locked joints and tool center
  point for the actual machine before enabling. The example TCP is a
  nominal stock closed-fingertip position. Configure actual payload and
  mounting gravity with the existing gravity profile.

For dual-arm control, pass a JSON object keyed by `"left"` and `"right"`, with
each entry containing that arm's verified IK settings. Each arm may set
`velocity_rad_s` (default 0.25, maximum 0.5). Enable active gravity for both
arms in the Classic profile and use a control rate of at least 20 Hz.

Use a TLS certificate trusted by the PICO browser, with a SAN matching the
workstation address. Choose a token file for password entry or
`--passwordless` on a private lab network.

For everyday use, start from [one private deployment file](#one-private-deployment-file).
The individual flags below are also available:

```sh
umask 077
python3 -c 'import secrets; print(secrets.token_urlsafe(32))' > /path/to/session-token
uv run openarm-runtime --config /path/to/classic.json pico-classic \
  --ik-profile /path/to/ik.json \
  --cert /path/to/server.crt --key /path/to/server.key \
  --token-file /path/to/session-token \
  --host WORKSTATION_IP --port 8443 \
  --camera /dev/v4l/by-path/HEAD_RGB_DEVICE
```

### One private deployment file

Use one `openarm.deployment/1` JSON for the workstation and robot. Pass it
with `--profile` instead of individual flags. Its fields are:

- `config`: the contents of Classic JSON, with the `gravity` paths omitted.
- `gravity_profiles`: left/right keys with the contents of each arm's gravity
  JSON. `ik_profile` contains the left/right IK definitions.
- `collection_profile`: recording settings, with an inline `cameras` array
  instead of `video_profile`. Choose the task at launch with `--task`; paths
  passed on the command line are relative to the working directory.
- `pico`: the listener's `host` and optional `port`, plus `tls` with `cert`
  and `key` as PEM strings. On the lab LAN, omit `tls.token` for passwordless
  operation. To require a connection password, set `tls.token`; HTTPS is used
  in either mode.
- `runtime_python`: the interpreter path used by `launch.py`.
  `allow_unreadable_mode` is an optional hardware commissioning override.
- `can_service`: optional name of an existing systemd service that configures
  and brings up the CAN links without sending motor commands. `launch.py` runs
  `sudo systemctl start` only if a configured link is down, then checks again.
  This may prompt for the workstation sudo password. `--smoke` skips CAN setup.

Keep this file private (`chmod 600`), outside Git. Model assets such as URDFs
and the Python environment are referenced by path; they are not copied into
the file. Relative paths resolve from the deployment JSON directory. Transfer
the private file over an authenticated channel. The CA signing key is not
needed at runtime. Use `--smoke` to validate without opening devices.

```sh
python3 examples/pico-classic/launch.py config/deployment.local.json \
  --task config/tasks/cylinder-upright.json
```

The cameras are optional. Use `--left-wrist-camera` and `--right-wrist-camera`
with the corresponding stable V4L2 device paths to place wrist windows beside
the head view. The camera windows follow the headset. Use **显示相机 / 隐藏相机**
in the immersive menu to toggle the preview. Use **标定方向** while looking ahead
to redefine the control heading without moving or reconnecting the arm.
Changing the view does not change the recording streams.

Use `--allow-unreadable-mode` for an installation verified to use MIT mode
when RID10 readback times out. A readable non-MIT mode fails preflight.
Open the HTTPS address in PICO Browser, enter the token if configured, look
straight ahead and press **Start** with both grips released. Hold either
controller's grip to follow on that arm and release it to hold position.
While gripping, use the stick Y axis to adjust the aperture or the trigger to
close. Exit WebXR to disable the arms. Bookmark the server's root URL. When
the server detects a newer control page it reloads in the same tab.

On a dual-arm page, exit WebXR and select **双臂回零** to return both arms
to their calibrated motor zeros. This uses the
[existing coordinated return](../../docs/natural-hanging-return.md), targeting
calibrated motor zero for J1–J8, then disabling the arms. Use **停止** to cancel.
Empty the grippers and confirm the return path is clear before starting.

## Record demonstrations in PICO

With a deployment file, choose the task at startup with `--task`. If using
individual flags instead, add `--collection-profile /path/to/collection.json`
and `--task /path/to/task.json`, and omit `--camera`, `--left-wrist-camera`
and `--right-wrist-camera`. Use the
[collection profile](../collection.json) to configure the raw output directory,
video profile and optional tactile readers. Name RGB streams `head`, `left`
and `right` (or `left_wrist` and `right_wrist`) to show them in PICO.
The collection process owns these devices and provides the same captures for
preview. Use the `tactile` extra if the profile includes tactile sensors.

The [cylinder task profile](../../config/tasks/cylinder-upright.json) saves the left arm, left
wrist camera and head camera for `圆柱扶正`. Use exact stream names from the machine
profile. If that wrist camera is named `left_wrist`, set `camera/left_wrist` in the
preset. Other examples of stream names are `robot/right` and `tactile/left_pad`.
An episode saves only the selected streams; the preset does not change which
arms can be controlled or which cameras can be previewed. No operator name is saved.

- **PICO:** open `/`. A task supplied with `--task` is already selected, even
  with **示范录制** collapsed. For a legacy list of presets, expand the panel
  and select a task before entering immersive mode. Recording still begins
  only when you choose to start it. With
  both grips and triggers released, press left **X** or right **A** to start or
  finish recording. In the headset menu, tilt either thumbstick to select
  a review outcome and press the index trigger to confirm. Hold **Y/B** to leave immersive mode when not
  recording, or use the headset's system exit. The same page also allows review
  outside immersive mode. Ending the control session mid-recording invalidates
  that episode.

For a preset with `waiting_pose_rad` and `waiting_route`, the headset shows
**前往等待位** before manual following begins. For a dual-arm setup the same
menu offers **双臂回零**. Release the grips, tilt either thumbstick to select a
menu item, then press the index trigger to confirm. The route specifies a start region
(`start_reference_rad`, `start_tolerance_rad`) and ordered joint `waypoints`.
The cylinder preset blends its intermediate waypoints at bounded speed and
acceleration. The arm settles at the target before setting the gripper opening.
It refuses an out-of-region starting pose.
This is a fixed joint route, not collision planning; confirm clearance.
After arrival at the waiting pose, the same motor control session holds the
pose and hands control to manual following without disabling the arm.
The same menu controls start, end, and review a recording.
Select **退出遥操** in the menu to exit when no recording is running.

The recorder saves validated arm exchanges and configured sensor streams
through the [collection recorder](../../docs/collection.md). On the launcher
host, install `ffmpeg` with `libx264` and `ffprobe`. Each RGB view is saved as
its own H.264 MP4 under the episode's `videos/` directory. `samples.jsonl`
keeps the original timestamps, video frame indices, joint feedback and commands.
The arm stream contains pre-command feedback and the dispatched target in
radians; there is no leader stream in this mode.

## Data path

The browser sends tracked six-DoF hand poses. The server opens
only one authorized session and waits for valid input before entering
the Classic session. A grip press anchors the current measured TCP.
Controller translation and rotation use the same XR-to-robot basis as
simulation: forward, right and up map to robot +X, −Y and +Z. The page fixes
the control heading from the first valid horizontal headset direction when
entering WebXR. Look along the intended forward direction when starting.
Walking, turning your head or reconnecting keep the same control heading.
If WebXR recenters, the reset rotation preserves that heading when available.
Start a new session if the headset cannot report the reset rotation.
TCP targets use the configured `KinematicChain`, model/physical joint bounds and
`DifferentialIK`. Each arm limits joint speed and the command lead over measured
feedback. Within a grip, hand motion continues across the available workspace.
The controller caps how far the target leads the arm reference and discards
opposing backlog when the hand reverses. Loss of one controller stops its arm
independently.
While WebXR stays open, the browser retries interruption of the control
connection automatically. Each stopped arm waits for valid tracking and
released grip and trigger before it can start again from the measured pose.
An operator stop, WebXR exit or hardware fault ends control.

The solver first computes the hand-driven TCP step. When joint room remains,
it uses the redundant joint direction to prefer a moderately bent elbow and
centered wrist across clutches. A forward-kinematics check rejects corrections
that reverse the requested motion or move the TCP more than 0.1 mm or 0.046°
from the primary step. The correction shares the same step and tracking
limits as the primary command and fades in as the hand moves away from the
clutch anchor. At a joint or reach boundary, the primary step may be all
that is feasible.

The Classic session opens the existing exclusive bus lease, checks
the arm and reads its configured `Profile.gravity` entry through
Runtime’s `prepare_arm` and `prepare_gravity`. The launcher and session
both require active gravity. `ArmHold` adds the ramped gravity
torque to each MIT tracking exchange. Returning from the session invokes
the existing verified-disable cleanup. Invalid input, input loss, and
WebSocket close end the session, including during enable ramp-up.

## Verification

Hardware-free install and lifecycle tests:

```sh
uv sync --extra pico-classic
uv run --extra pico-classic openarm-runtime pico-classic --smoke
uv run --extra pico-classic python -m unittest discover -s tests -p test_pico_classic.py -v
```
