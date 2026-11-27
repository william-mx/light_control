# light_control — ROS 2

Repository: [william-mx/light_control](https://github.com/william-mx/light_control).

Small Python controller for MXcarkit headlights, high beam, indicators, hazards,
brake lights and the RGB status LED. It uses an application's existing `rclpy`
node and the MCU's existing positional array protocol. The included executable
is a finite demonstration, not a continuously running command service.

## Build and test

Clone this package into a ROS 2 workspace. From the workspace root, in a
sourced ROS 2 environment (target: Jazzy):

```bash
git clone https://github.com/william-mx/light_control.git src/light_control
colcon build --packages-select light_control --symlink-install
source install/setup.bash
colcon test --packages-select light_control --event-handlers console_direct+
colcon test-result --verbose
```

Runtime dependencies are `rclpy`, `std_msgs`, `launch`, `launch_ros` and the MXCK
workspace package `vehicle_control` (which supplies micro-ROS startup).
Tests require `python3-pytest` and use real ROS 2 publishers, subscribers and timers.

## Use from a node

```python
import rclpy
from rclpy.node import Node
from light_control.lights_control import LightingControl

rclpy.init()
node = Node('my_lights')
lights = LightingControl(node)

# Wait for the MCU light subscribers before issuing initial commands.
while rclpy.ok() and not (
    lights.lights_pub.get_subscription_count() and lights.status_pub.get_subscription_count()
):
    rclpy.spin_once(node, timeout_sec=0.1)

lights.headlights_on()
lights.indic_left_on(ms_on=500, ms_off=500, cycles=4)
lights.push_brake(duration_s=3.0)  # Light command only; does not actuate brakes.

try:
    rclpy.spin(node)  # Required for the scheduled brake-light release.
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
```

Use the controller from the owning node's default, mutually exclusive callback
group with a single-threaded executor. Command methods publish immediately;
they do not wait for delivery or confirm the physical light state. Constructing
the controller sends no commands. There is no automatic state replay after an
MCU reconnect: repeating a command with a finite cycle count can restart its
pattern. A reconnect therefore needs an explicit decision by the caller.

Call flow: application → `LightingControl(node)` → command method →
`update_lights()` / `update_status()` → ROS 2 → existing micro-ROS agent → MCU.

## Demonstration

Start the micro-ROS agent and the demonstration together:

```bash
ros2 launch light_control lights_example_launch.py
# MXCK workspace container alias:
run_lights
```

The launch includes the shared `vehicle_control/micro_launch.py`: start micro-ROS
on `/dev/stm32_nucleo` at 921600 baud, allow one second for the serial port to open,
then call the non-ROS `reset_micro` shell script through J-Link. After a successful
reset it waits ten seconds, then starts the lighting program. A reset failure
shuts down the launch before any demo commands. Use `reset_micro:=false` to skip
reset when starting a new connection. This requires the workspace Docker mounts
for `/opt/SEGGER`, USB and `scripts/reset_micro`. The agent stays running afterward,
providing ultrasonic and MCU IMU data as well. Stop the launch with Ctrl+C.
An existing MCU node `/MXcarkit` in the same ROS domain is reused without
starting another agent or resetting the MCU. Stop a stalled agent that is holding
the serial port but no longer exposes the MCU node before starting a new launch.
The mxck0030 hardware validation used `ROS_DOMAIN_ID=0`; use that domain when
running this demo on its current firmware (`export ROS_DOMAIN_ID=0`).

The example waits up to 10 seconds for subscribers on both output topics, then
runs a roughly one-minute sequence:

| Step | Duration |
| --- | --- |
| All lights off | 2 seconds |
| Front headlights | 6 seconds |
| High beam | 6 seconds |
| Left indicators | Four slow flashes, 750 ms on / 750 ms off |
| Right indicators | Four slow flashes, 750 ms on / 750 ms off |
| All three rear brake lights | 6 seconds |
| Rear RGB LED: red, then green, then blue | 5 seconds per color |
| All lights off | 2 seconds |

There are two-second off intervals after high beam, each indicator side and the
brake-light stage. Each stage is named in the console. The demo exits afterward.
No commands are sent
if initial discovery times out, and the executable exits with status 1.
A subscriber can be a test observer; discovery
does not establish that the subscriber is the MCU or that the lamps work.

With an existing healthy MCU connection, `run_lights` reuses it and waits ten
seconds. To run just the lighting program directly in the same ROS domain:

```bash
ros2 run light_control switch_lights_on
```

Neither command flashes firmware. The lighting program exits after its finite
sequence; the combined launch keeps the agent running until Ctrl+C.

The slow combined launch was validated natively on mxck0030 on 2026-11-27:
all 16 software tests passed, the measured agent-to-demo startup delay was
10.013 seconds (before automatic reset was added), vehicle-light stages held for
six seconds, colors held for five seconds, and recorded commands ended with both light payloads zero. USS and MCU
IMU data continued while the sequence ran. No motor driver or RC control was started.

Automatic reset startup was also validated in unprivileged Docker on mxck0030
on 2026-11-27: J-Link reset succeeded, the demo process started 10.037 seconds
after reset completion, all recorded sequence checks passed, and USS/IMU data
returned. USS payloads were all `-2` before and after reset: message flow passed,
distance validity did not. Four startup regression tests and the sixteen controller tests passed.
This checked startup and recorded outputs; the earlier operator-confirmed lamp
tests remain the physical validation.

An off command at normal completion is part of the sequence. Process termination,
communication loss or MCU failure can prevent cleanup; the library does not
guarantee an off state on shutdown.

Topics are relative (`lights`, `brake_light`), resolving to `/lights` and
`/brake_light` in the root namespace. Standard ROS namespace/remapping options
apply, for example:

```bash
ros2 run light_control switch_lights_on --ros-args -r lights:=/my_vehicle/lights -r brake_light:=/my_vehicle/brake_light
```

Publishers use reliable, volatile, keep-last QoS with depth 1. Inspect the actual
MCU endpoints with `ros2 topic info /lights --verbose` and
`ros2 topic info /brake_light --verbose` before hardware validation. Match topic
names, message types and QoS; do not substitute sensor-data QoS by habit.

## API and firmware payloads

`lights_control.py` retains the original method names:

| Method | Effect |
| --- | --- |
| `lights_off()` | Zero both payloads and cancel a scheduled brake-light release |
| `headlights_on()`, `headlights_off()` | Set headlight mode and clear previous flash timing |
| `highbeam_on()` | Continuous high-beam command, with flash timing cleared |
| `headlight_flash(duration)` | One high-beam flash, duration in milliseconds |
| `indic_left_on()`, `indic_right_on()`, `warning_lights_on()` | Set indicator mode with `ms_on`, `ms_off`, `cycles` |
| `indic_off()` | Clear indicator mode, timing and cycles |
| `push_brake(add_brake_light=True, duration_s=None)` | Set rear brake lights; optionally schedule release without blocking |
| `release_brake()` | Clear rear brake lights and cancel a pending release |
| `set_status(c='r', ms_on=1000, ms_off=1000, cycles=None)` | Set RGB status LED colour and pattern |

`set_indic_pulse(ms_on, ms_off, cycles)` updates indicator timing without
publishing. `update_lights()` and `update_status()` publish the stored configuration.
The configuration dictionaries' insertion order defines the wire layout; do not
add, delete or reorder their keys.

Both topics use `std_msgs/msg/UInt16MultiArray` with an empty layout:

| Index | `/lights` (9 values) | `/brake_light` (6 values) |
| --- | --- | --- |
| 0 | Headlights: 0 off, 1 on, 2 high beam only | Red, 0–255 |
| 1 | High-beam on time, ms | Green, 0–255 |
| 2 | High-beam off time, ms | Blue, 0–255 |
| 3 | High-beam cycles | LED on time, ms |
| 4 | Indicators: 0 off, 1 left, 2 right, 3 hazards | LED off time, ms |
| 5 | Indicator on time, ms | LED cycles |
| 6 | Indicator off time, ms | — |
| 7 | Indicator cycles | — |
| 8 | Rear: 0 off, 1 brake lights, 2 plus additional brake light | — |

The additional brake light and RGB status LED share hardware according to the
legacy documentation. Their interaction needs physical verification.

Cycle conversion is explicit:

| Input | Indicators | Status LED |
| --- | --- | --- |
| `None` (default) | 65534, retained legacy long-running count | 0, legacy continuous-on command |
| `-1` | 65534 | 65534 |
| `0` | 0, passed through | 0, passed through |
| Positive integer | Passed through | Passed through |

65534 is the old controller's value, not the uint16 maximum (65535). Whether the
firmware treats it as infinite or simply a large count is unverified. Zero-cycle
indicator behaviour is also firmware-defined. Timings and encoded cycles must
fit uint16. Existing calibrated colour presets are retained:
`r`, `g`, `b`, `c`, `m`, `y`, `o`, `p`, `w`; `w` is `(255, 80, 80)`.

Timed brake-light releases run on the owning node's ROS clock. A new
`push_brake()` replaces any previous release timer; `release_brake()` and
`lights_off()` cancel it. `duration_s=None` holds the brake-light command until
changed. Finite blink sequences remain MCU-controlled; the host dictionaries
record the last command, not measured lamp state.

## Migration provenance and validation

Ported on 2026-11-23 from `william-mx/mxck_ws`, branch `mxck_base`, snapshot
`b30d8401872241c520d255415e715d969e873aab`. The original controller's last update
was `1817bc6aa44b1233227e71d134cc29ac43389549` (2023-12-07).
Protocol documentation came from `src/stm32_nucleo/README.md` on `legacy`,
snapshot `afd15be51c00bf3aafefeebfb40a6cc5d1ac5d0d`.

Changes: ROS 2 `rclpy`/`ament_python` packaging; relative topics; explicit QoS;
flash-state resets; explicit cycle conversion; cancellable, nonblocking brake
timers; duplicate-method removal; corrected logging; and a finite, timer-driven
example replacing the stale launch target and busy loop. `headlight_flash()`
now requires an explicit duration. ROS 1 node initialization, `rospkg` path
manipulation and the `DEBUG` constructor argument are replaced by a supplied
ROS 2 node and standard ROS logging (`--ros-args --log-level debug`).

`UInt16MultiArray` is retained for compatibility with the existing MCU protocol,
even though [ROS recommends semantic message definitions for new interfaces](https://github.com/ros2/common_interfaces/blob/jazzy/std_msgs/msg/UInt16MultiArray.msg).
No custom interfaces or MCU firmware changes are introduced by this package.
The hardware checks below cover the named light functions; legacy long-running
cycle semantics and reconnection behaviour remain unverified.

Software validation on 2026-11-23 used Python 3.12.3 and pytest 7.4.4:

- Native AMD64 Jazzy (`koide3/glim_ros2:jazzy`, image
  `sha256:aa11391e5caf920b2eac7bde3f02edeea8d21867ce59eab63eafd3c207cec199`):
  `colcon build`, all 16 tests, installed executable discovery, launch argument
  inspection, the full installed demonstration and no-subscriber timeout passed.
  The observer received 8 light and 7 status messages with the expected patterns
  and final zero payloads. The timeout exited with status 1.
- ARM64 under emulation (`ros:jazzy-ros-base`, image
  `sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6`):
  build, all 16 tests and launch inspection passed. The separate-process
  demonstration did not discover observers in either the no-network or
  loopback/static-peer container configuration. Native validation passed with
  the same application code; real ARM64 hardware remains untested by this port.

Tests used isolated ROS domain 82 with no hardware devices. The native example
used a Docker bridge, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` and
`ROS_STATIC_PEERS=127.0.0.1`. These settings belong to the software test
environment, not the MCU deployment configuration.

Native Jetson hardware validation on 2026-11-27 used `mxck0030` (Jetson Orin
Nano), the existing Jazzy ARM64 image and an STM32L432KC sensor hub programmed
with `mxcarkit_sensorhub_ROS2_lights.hex` (SHA256
`2908d303322383474bf830e197b86c5161fc764a5ec9286b6933e6716edf735b`):

- `colcon build` and all 16 tests passed natively on ARM64. Tests used isolated
  ROS domain 82; hardware used the existing MCU agent in domain 0 at 921600 baud.
- The installed finite demonstration exited successfully. A simultaneous MCAP
  recorded eight `/lights` and seven `/brake_light` messages, ending with zero
  payloads on both topics. `/uss_sensors` continued at 18.58 Hz during the recording.
- Separate ten-second checks were run one at a time, with operator confirmation
  between steps. Both regular headlights, both high beams, left-only indicators,
  right-only indicators, hazards and normal rear brake lights were confirmed
  working and switching off. Brake lights used `add_brake_light=False`.
- A later separate ten-second `push_brake(add_brake_light=True, duration_s=10)`
  check was operator-confirmed: the third brake light came on together with the
  normal brake lights and then switched off.
- Separate ten-second red, green and blue status LED checks were each
  operator-confirmed. The user then stopped further color cycling and accepted
  the hardware test as passed. The remaining mixed-color presets were not each
  individually confirmed. Final requested state: status LED red; vehicle light
  payload all zeros.
- The ultrasonic stream remained continuous, but BR and BL returned `-1`
  throughout this separate recording, including before the light commands. This
  run does not establish their ranging reliability or a lighting-related cause.
- Light testing started no vehicle-control stack and published no motor or
  steering commands. Light payloads were zeroed between checks; at final user
  request the status LED was left red using `set_status('r')`.

The upstream package declares its license as `TODO`; this port retains that
declaration pending the owner's choice.
