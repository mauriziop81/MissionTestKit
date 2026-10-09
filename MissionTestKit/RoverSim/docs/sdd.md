# MissionTestKit::RoverSim Component

## 1. Introduction

`MissionTestKit::RoverSim` is the simulated Mars rover of MissionTestKit: a six-wheeled rover like Curiosity
(simplified), skid-steered, on the procedural terrain shared with the helicopter (`Terrain/`: the
same terrain for the same seed), with its sensors (wheel odometry, gyro, accelerometers, visual
odometry, hazard cameras, sun sensor), its RTG and its battery.

At each step it receives the speeds of the left and right wheels from the drive software through the
`MissionTestKit.RoverStep` port, integrates the motion on the ground, and returns only what the sensors measure.
It records each drive in the format of the flight recordings, which the dashboard replays.

It is a ground/test component: on a real rover it would be replaced by the motor and sensor drivers
behind the same port.

## 2. Requirements

| Requirement | Description | Verification Method |
|---|---|---|
| FTK-RS-001 | The component shall move the rover with skid steering: speed the mean of the wheel speeds, turn rate their difference over `TRACK_WIDTH`, limited to `MAX_WHEEL_SPEED` | Unit tests `Drive.Straight`, `Drive.TurnInPlace`; system tests `test_drive_to_point`, `test_turn_in_place_then_drive` |
| FTK-RS-002 | The component shall model the slip of the wheels: `SLIP_FIRM` on firm ground, `SLIP_SAND` on sand, `SLIP_PER_DEG` per degree uphill, digging in (no motion) on sand steeper than `SINK_SLOPE`; turning in place slips half as much | Unit tests `Drive.Straight`, `Ground.SandSlip`; system test `test_slip_stop_on_a_slope` |
| FTK-RS-003 | The component shall block the rover against a rock higher than `GROUND_CLEARANCE` under its front (or rear when backing up): the wheels spin, an event is sent once per block | Unit test `Ground.RockBlocks` |
| FTK-RS-004 | The component shall set the pitch and the roll of the rover from the terrain under its wheels (rocks included), and lose it in a roll-over beyond `ROLLOVER_TILT` | Unit test `Ground.Rollover`; system test `test_rollover_lost_then_reset` |
| FTK-RS-005 | The component shall draw the battery with the avionics and the motors (more uphill) and charge it with the RTG, day and night; an empty battery stops the wheels | Unit test `Energy.BatteryAndRtg`; system test `test_battery_reserve` |
| FTK-RS-006 | The component shall measure: the wheel odometry (turn of the wheels, slip included, with noise), the yaw rate with its bias and noise, the gravity seen by the accelerometers, the visual odometry every `VO_PERIOD` (lost on smooth sand and on fault), the distance to the nearest rock higher than `HAZARD_ROCK_HEIGHT` in the field of the hazard cameras, the sun heading at rest in daylight | Unit tests `Drive.Straight`, `Drive.TurnInPlace`, `Ground.SandSlip`, `Ground.RockBlocks`, `Sensors.SunSensor`, `Sensors.Faults`; system tests `test_obstacle_stop_and_back_up`, `test_visual_odometry_lost` |
| FTK-RS-007 | The component shall inject the faults of the visual odometry and of the hazard cameras on command | Unit test `Sensors.Faults`; system test `test_visual_odometry_lost` |
| FTK-RS-008 | The component shall pause, resume and reset (to `START_X`, `START_Y`) the simulation on command, place and remove rocks, regenerate the terrain when its parameters change, and refuse invalid arguments | Unit test `Simulation.Control`; system tests `test_both_vehicles_start_at_their_places`, `test_a_shared_rock` |
| FTK-RS-009 | The component shall record each drive (5 frames/s, the events, the placed rocks) in a JSON Lines file with the fields of the flight recordings, stop after 10 s parked and start a new file at a reset | Unit test `Recorder.DriveRecording` |

## 3. Design

### 3.1 Ports

| Port Data Type | Name | Direction | Kind | Usage |
|---|---|---|---|---|
| `MissionTestKit.RoverStep` | `step` | Input | Guarded | Advance the world by `dt` with the given wheel speeds, return the sensor measurements |
| Standard (`Fw.Command`) | `cmdIn`, `cmdRegOut`, `cmdResponseOut` | | | Simulation commands |
| Standard (`Fw.Event`, `Fw.Channel`) | `logOut`, `logTextOut`, `tlmOut`, `timeCaller` | | | Events, telemetry, time |
| Standard | `prmGetOut`, `prmSetOut` | | | Parameters |

The component is passive: `step` and the commands are guarded by the component mutex.

### 3.2 Functional Description

A `step` call integrates in sub-steps of `INTEGRATION_STEP` (50 ms) up to `dt`, then measures.

1. **Wheels on the ground:** the commanded speed and turn rate of the skid steering, reduced by the
   slip of the ground under the rover (firm, sand, uphill, dug in, blocked by a rock).
2. **Body:** the rover moves along its heading; its height, pitch and roll come from the terrain under
   its four corner wheels (`WHEELBASE`, `TRACK_WIDTH`); beyond `ROLLOVER_TILT` it rolls over.
3. **Energy:** avionics always, motors with their speed and the slope; the RTG charges day and night.
4. **Sensors:** see FTK-RS-006. The visual odometry measures the motion since its previous solution
   with an error growing with the distance (`VO_NOISE`); a gap is not covered by the next solution.

### 3.3 Frames and conventions

World East-North-Up, body Forward-Left-Up. The telemetry gives the pitch nose up positive and the roll
right side up positive; the recordings use the convention of the helicopter (nose down, left side up).

### 3.4 Commands, events, telemetry, parameters

See `RoverSim.fpp` (every item is documented there) and [CONFIGURATION](../../../docs/CONFIGURATION.md).

## 5. Unit Testing

`test/ut/` (`fprime-util check`): the tester drives the wheels directly. 10 tests cover FTK-RS-001 to
FTK-RS-009. On the terrain the tests stay on the flat landing area (4 m around the origin) or use rocks
they place: beyond it the relief of the helicopter terrain is too steep for a rover.

System tests: `test/int/test_rover_drive.py` and `test/int/test_rover_and_helicopter.py`, with the drive
software `MissionTestKit::DriveCtrl` in the `Ref` deployment.

## 6. Change Log

| Date | Description |
|---|---|
| 2026-10-09 | Initial version: skid steering, slip, rocks, roll-over, RTG, sensors and faults, recordings, start position (`START_X`, `START_Y`) for the pair rover + helicopter |
