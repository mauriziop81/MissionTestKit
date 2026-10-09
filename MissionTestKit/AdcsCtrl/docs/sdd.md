# MissionTestKit::AdcsCtrl Component

## 1. Introduction

`MissionTestKit::AdcsCtrl` is the attitude determination and control software of the CubeSat: it knows its
attitude from the gyros corrected by the star tracker, points the CubeSat with three reaction wheels
(the solar panels to the Sun, the camera to the nadir or to a target on Mars), dumps the momentum of the
wheels with cold gas thrusters, takes pictures only when the camera is on its target, and falls back to
the Sun by itself when something goes wrong.

It is a queued component run by rate group 1 (1 Hz): each tick it processes its commands, then runs 10
control steps of 0.1 s, each calling the vehicle through `stepOut` (`MissionTestKit.SatStep`): in the `Ref`
deployment `MissionTestKit::OrbitSim`.

## 2. Requirements

| Requirement | Description | Verification Method |
|---|---|---|
| FTK-AD-001 | The component shall start detumbling at the power-on: rate damping with the wheels (`DETUMBLE_GAIN`), then the safe mode after `DETUMBLE_DONE_RATE` held for 10 s | Unit test `Modes.DetumbleThenSunSafe`; system test `test_detumble_then_sun` |
| FTK-AD-002 | In the safe mode the component shall turn the solar panels to the Sun with the sun sensors and the gyros only, and hold the rates at zero in the shadow | Unit test `Modes.DetumbleThenSunSafe`; system tests `test_detumble_then_sun`, `test_eclipse` |
| FTK-AD-003 | The component shall estimate the attitude by propagating the gyros minus their bias, corrected by each star tracker solution (`STAR_GAIN`), and estimate the gyro bias (`BIAS_GAIN`) | Unit test `Pointing.Nadir` |
| FTK-AD-004 | The component shall point the camera to the nadir or to a target on Mars (`POINT_TARGET`) with quaternion feedback and the rate of the target frame, slews limited to `MAX_SLEW_RATE` | Unit tests `Pointing.Nadir`, `Pointing.TargetAndImage`; system test `test_nadir_and_picture` |
| FTK-AD-005 | The component shall take a picture only in NADIR or TARGET, with the camera within `IMAGE_POINTING_LIMIT` of its target and the target above the horizon | Unit test `Pointing.TargetAndImage`; system test `test_nadir_and_picture` |
| FTK-AD-006 | The component shall dump the momentum of the wheels with the thrusters on command and above `DUMP_START`, down to `DUMP_STOP`, holding the attitude | Unit test `Wheels.MomentumDump` |
| FTK-AD-007 | The component shall go to the safe mode by itself: battery below `BATTERY_RESERVE` or no star tracker for `STAR_LOST_LIMIT` while pointing the camera; detumble above `DETUMBLE_START_RATE` | Unit tests `Safety.Battery`, `Safety.StarTracker`, `Safety.Rate`; system test `test_safety_battery_and_tumble` |
| FTK-AD-008 | The component shall refuse the camera modes without a star tracker solution, while detumbling, below the battery reserve, or (TARGET) without a target; and invalid targets | Unit test `Commands.Refusals`; system test `test_safety_battery_and_tumble` |
| FTK-AD-009 | The component shall treat the clock of the vehicle going back as a new power-on: detumbling, attitude unknown until the next star tracker solution | Unit test `Modes.PowerOn`; system test fixtures of `test_cubesat.py` |

## 3. Design

### 3.1 Ports

| Port Data Type | Name | Direction | Kind | Usage |
|---|---|---|---|---|
| `Svc.Sched` | `schedIn` | Input | Sync | Rate group tick |
| `MissionTestKit.SatStep` | `stepOut` | Output | | Torques out, measurements in |
| Standard | commands, events, telemetry, time, parameters | | | |

### 3.2 Modes (`MissionTestKit.AdcsMode`)

`DETUMBLE` → `SUN_SAFE` (by itself) → `NADIR` / `TARGET` (on command). Safety (`MissionTestKit.SafeReason`): back to
`SUN_SAFE` (battery, star tracker lost) or to `DETUMBLE` (rate).

### 3.3 Control law

`T = I (wn² e + 2 ζ wn (w_ref − w)) + w × (I w + h)`, `e` the rotation from the estimated attitude to the
target (limited so that the slew rate stays below `MAX_SLEW_RATE`), `w_ref` the rate of the target frame,
`h` the wheel momentum. The wheel torque is `T` minus the thruster torque of a dump, limited to
`WHEEL_MAX_TORQUE`. Target attitude: camera +Z on the target, panels +X as close as possible to the Sun.

## 5. Unit Testing

`test/ut/`: closed loop with the simulator `MissionTestKit::OrbitSim` (its default parameters); the tester
degrades the measurements on their way back (star tracker lost, low battery, a false rate, a false wheel
momentum, the clock of a power-on). 9 tests cover FTK-AD-001 to FTK-AD-009.

System tests: `test/int/test_cubesat.py` (4 tests).

## 6. Change Log

| Date | Description |
|---|---|
| 2026-10-09 | Initial version. Found by the tests: a slew must stay below the rate limit of the star tracker and the detumbling threshold (`MAX_SLEW_RATE` 0.8°/s), and a slew of a few minutes may see Mars cross the field of the star tracker (`STAR_LOST_LIMIT` 300 s) |
| 2026-10-09 | Slews: the camera turns first, the shortest way, to its target (beyond `CAMERA_FIRST_ANGLE`, 10°), then the panels about the camera axis, each part at its own limited rate; the rate of the target frame in the body frame. Before, the camera wandered away at the start of a slew and settled a few degrees off during the roll |
