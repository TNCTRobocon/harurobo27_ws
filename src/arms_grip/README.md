# arms_grip

ROS 2 Jazzy package for sending one preset target angle to one of three motors.

## Interface

Service: `/arms_grip/set_target_position`

Type: `arms_grip/srv/SetTargetPosition`

Request fields:

| Field | Meaning | Valid range |
|---|---|---|
| `motor_number` | Motor number | 1..3 |
| `target_position_number` | Preset target-position number | 1..2 |

Response fields:

| Field | Meaning |
|---|---|
| `success` | Whether the request was validated and one ROS message was published to `/can_tx` |
| `message` | Result details |

## Motor / CAN mapping

| Motor number | CAN ID |
|---:|---:|
| 1 | `0x160` |
| 2 | `0x161` |
| 3 | `0x162` |

Each CAN frame uses standard 11-bit CAN, DLC 4, IEEE 754 float32 degrees,
and little-endian byte order.

Each service request publishes exactly one `can_msgs/msg/Frame` to
`/can_tx`. The same CAN ID is not periodically retransmitted. This node
does not subscribe to position feedback and does not check motor arrival.

A successful response means that a frame was published to the ROS topic after
checking that a `/can_tx` subscriber exists. It does not prove that the frame
was physically transmitted on the CAN bus or that the motor reached its target.

## Target-position parameters

Set the six angles in `config/arms_grip.yaml` before using the service.
The parameter names are:

- `motor1.target_position1`
- `motor1.target_position2`
- `motor2.target_position1`
- `motor2.target_position2`
- `motor3.target_position1`
- `motor3.target_position2`

Example YAML (replace the example angles with the actual mechanism values):

```yaml
arms_grip_node:
  ros__parameters:
    motor1:
      target_position1: 0.0
      target_position2: 45.0
    motor2:
      target_position1: 10.0
      target_position2: 80.0
    motor3:
      target_position1: -15.0
      target_position2: 30.0
```

The checked-in YAML intentionally contains no angle values yet. Until a value
is configured, its default is NaN and requests selecting that value are
rejected. This prevents an unconfigured zero-degree placeholder from being
sent to a motor.

## Build

```bash
cd /home/miquiteru/harurobo27_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select arms_grip
source install/setup.bash
```

## Run

Start the SocketCAN sender so that it subscribes to `/can_tx`, then run:

```bash
ros2 launch arms_grip arms_grip.launch.py
```

Example: command motor 2 to target-position preset 1:

```bash
ros2 service call /arms_grip/set_target_position \
  arms_grip/srv/SetTargetPosition \
  "{motor_number: 2, target_position_number: 1}"
```
