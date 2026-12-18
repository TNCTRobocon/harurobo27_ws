# dice_roller

ROS 2 Jazzy package for the dice rotation/lift/gripper mechanism. This package
contains ROS 2-side logic only. It does not modify or implement STM32 firmware.

## Interfaces

### Actions

- `/dice_roller/expand` — move rotation and lift to the node-startup reference
  positions and open the gripper. Rotation, lift, and gripper commands begin
  in the same control cycle. The action succeeds only after all three
  feedback conditions are stable.
- `/dice_roller/execute` — accepted only after a successful expand action.
  It closes the gripper, waits `gripper_close_wait_sec` (default 0 seconds)
  after closed-state feedback is stable, moves the lift to startup position +
  `execute_lift_position_mm` (default 200 mm), applies the rotation plan for
  the latest received face pair, then executes the
  corresponding FRONT, BACK, or NONE sequence.

Both actions have empty goals and return `success` plus a result message.
Feedback reports the current phase and detail.

### Dice-face service

The node provides `/weed_pointer/set_dice_faces` using the existing
`weed_pointer/srv/SetDiceFaces` interface. Requests contain left and right
faces in the range 1..6. Unsupported pairs are rejected. Face updates are
rejected while an action is active.

### Gripper close wait

`gripper_close_wait_sec` controls the delay between stable closed-state
feedback from CAN ID `0x2A2` (state `1`) and the start of the execute lift
movement. The timer starts only after the gripper feedback has remained at the
closed target for `feedback_stable_time_sec`. The parameter must be finite and
non-negative. Its default is `0.0` seconds to preserve the previous timing;
set it in `config/dice_roller.yaml` to the required hold time.

## External start/end services

The controller calls two `std_srvs/srv/Trigger` services:

- `/dice_roller/start`
- `/dice_roller/end`

After rotation, the additional sequence depends on the rotation-table entry:

- FRONT: move the lift to startup lift position + configured
  `front_lift_position_mm` (default 250 mm), wait for stable position
  feedback, then open the gripper and wait for open-state feedback.
- BACK:
  1. Move the lift to startup lift position + `back_lift_position_mm` (default
     10 mm), waiting for stable position feedback.
  2. Call START and wait for a successful service response.
  3. Open the gripper and wait for the open-state feedback.
  4. Call END and wait for a successful service response.
- NONE: move the lift back to the startup lift position (0 mm offset), wait
  for stable position feedback, then open the gripper and wait for open-state
  feedback. This applies to every NONE entry regardless of its rotation angle.

If cancellation, timeout, or feedback abnormality occurs after a START request
has been sent, the controller waits for the START response (bounded by
`service_call_timeout_sec`) and then attempts END before returning the terminal
action result.

The included `dice_roller_test_service_receiver` is a mock server. START sets
its logged state to RUNNING; END sets it to STOPPED. Both services are
idempotent. It does not control hardware.

### CAN contract

All frames use standard 11-bit identifiers.

| Direction | CAN ID | Data | DLC |
|---|---:|---|---:|
| TX | 0x1A0 | target rotation angle, float32 little-endian, degrees | 4 |
| TX | 0x1A1 | target lift position, float32 little-endian, mm | 4 |
| TX | 0x1A2 | gripper trigger, uint8 (0=open, 3=close) | 1 |
| RX | 0x2A0 | current rotation angle, float32 little-endian, degrees | 4 |
| RX | 0x2A1 | current lift position, float32 little-endian, mm | 4 |
| RX | 0x2A2 | gripper state, uint8 (0=open, 1=closed, 2=moving) | 1 |

For gripper control, the TX command value and RX feedback state are distinct:
TX sends `0` to open and `3` to close; RX continues to report `0` (open),
`1` (closed), and `2` (moving). The action tracker waits for the RX state,
not for the numeric TX command value.

The controller publishes to `/can_tx` and subscribes to `/can_rx`.
A target is retransmitted at `can_command_period_ms` until its feedback is
within tolerance for `feedback_stable_time_sec`. Each actuator has its own
timeout.

## Axis direction signs

`config/dice_roller.yaml` provides independent direction signs:

- `rotation_direction_sign`: `1` keeps the existing rotation direction;
  `-1` reverses it.
- `lift_direction_sign`: `1` keeps the existing lift direction;
  `-1` reverses it.

Both parameters accept only integer `1` or `-1`; any other value prevents
node startup. The sign is applied consistently to feedback and outgoing target
coordinates. The controller stores feedback and startup origins in logical
coordinates, adds the configured relative offsets there, then converts targets
back to the raw STM32/CAN coordinate system before transmission. Thus a
positive configured offset produces motion in the configured logical direction.

Arrival is checked in the same logical coordinate system using
`abs(feedback - target) <= tolerance`. Tolerance values remain non-negative
magnitudes and apply symmetrically on both sides of the target. For example,
a target of `-100 mm` with a `3 mm` tolerance accepts feedback from `-103 mm`
through `-97 mm`. Rotation and lift signs are independent. Gripper commands
and gripper feedback are unaffected.

## Relative-coordinate origin

After node startup, the first fresh, valid rotation and lift feedback values
are captured as the relative origin. All targets are calculated from these
values:

- Expand: origin + configured expand offsets (default 0 degrees and 0 mm).
- Execute lift: startup lift + configured `execute_lift_position_mm`
  (default 200 mm).
- FRONT operation lift: startup lift + configured `front_lift_position_mm`
  (default 250 mm), followed by gripper open.
- BACK operation lift: startup lift + configured `back_lift_position_mm`
  (default 10 mm), followed by START, gripper open, and END.
- NONE operation lift: startup lift + 0 mm, followed by gripper open,
  regardless of the selected rotation angle.
- Rotation: startup angle + the selected table's angle delta.

The controller assumes the STM32 command and feedback use the same unwrapped
angle coordinate. If the STM32 reports a modulo-wrapped angle (for example,
0..360 degrees) instead, the comparison/target convention must be adapted.

The action server rejects goals until the startup origin and fresh feedback
for all three actuators are available.

The face pair is stored in the running dice_roller process. Send
`/weed_pointer/set_dice_faces` after dice_roller starts. The current
weed_pointer implementation restores saved smartphone selections locally but
does not automatically resend the restored pair to the ROS service.

## Sequence table

The 24 supported right/left face pairs are implemented in
`include/dice_roller/rotation_table.hpp`. The right/left ordering is explicit;
the opposite-court setting from the smartphone GUI does not alter these faces.
Unlisted combinations are rejected.

## Cancellation and errors

Cancellation, actuator timeout, stale feedback, malformed feedback, non-finite
float feedback, or a CAN error frame stops action progression and prevents
further motion commands. The action is canceled or aborted accordingly.
No dedicated stop CAN frame is sent. If a START service request has already
been sent, END is attempted as cleanup. The END call is bounded by
`service_call_timeout_sec`; failure is reported in the action result.

Stopping command publication does not guarantee that the mechanism itself
stops; STM32-side behavior and hardware safety must be handled separately.

## Build

```bash
cd ~/harurobo27_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to dice_roller
source install/setup.bash
```

## Run

Start the CAN bridge separately, then run the controller:

```bash
ros2 launch dice_roller dice_roller.launch.py
```

For local testing, start the controller and mock service receiver together:

```bash
ros2 launch dice_roller dice_roller.launch.py start_test_service_receiver:=true
```

Or start only the mock receiver in another terminal:

```bash
ros2 launch dice_roller dice_roller_test_services.launch.py
```

For a real external mechanism service server, do not launch the mock receiver.
Keep the service names configurable in `config/dice_roller.yaml`.
