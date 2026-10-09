# MissionTestKit::DriveCtrl Component

## 1. Introduction

`MissionTestKit::DriveCtrl` is the drive software of the Mars rover. It estimates the position and the heading
of the rover from its sensors, turns it in place and drives it to points and along routes with skid
steering, and stops it by itself when a safety check fails (obstacle, slip, tilt, battery, navigation
lost); after a stop it waits for the ground, like a real rover.

It is a queued component run by rate group 1 (1 Hz): each tick it processes its commands, then runs
`CONTROL_STEPS_PER_TICK` (10) control steps of `CONTROL_PERIOD` (0.1 s), each one calling the vehicle
through `stepOut` (`MissionTestKit.RoverStep`): in the `Ref` deployment `MissionTestKit::RoverSim`.

## 2. Requirements

| Requirement | Description | Verification Method |
|---|---|---|
| FTK-DC-001 | The component shall estimate the position and the heading by dead reckoning on the wheel odometry and the gyro (bias removed) | Unit tests `Drive.DriveToPoint`, `Safety.NavigationLost` |
| FTK-DC-002 | The component shall correct the dead reckoning with the motion measured by the visual odometry (`VO_GAIN`), and measure the slip of the wheels against it | Unit test `Safety.Slip`; system test `test_slip_stop_on_a_slope` |
| FTK-DC-003 | The component shall learn the gyro bias at rest (`BIAS_GAIN`), correct the heading with the sun sensor at rest (`SUN_GAIN`), and take the heading given by the ground (`SET_HEADING`) | Unit test `Navigation.HeadingSources` |
| FTK-DC-004 | The component shall drive to a point (`DRIVE_TO`): turn in place first when the heading error exceeds `TURN_IN_PLACE_ANGLE`, then drive correcting the heading, slower on the last meter, and park within `POSITION_TOLERANCE` | Unit tests `Drive.DriveToPoint`, `Drive.TurnThenDrive`; system tests `test_drive_to_point`, `test_turn_in_place_then_drive` |
| FTK-DC-005 | The component shall turn in place to a heading (`TURN_TO`) at most at `TURN_RATE`, within `HEADING_TOLERANCE` | Unit test `Drive.TurnTo`; system test `test_turn_in_place_then_drive` |
| FTK-DC-006 | The component shall drive a route of up to 32 points (`ROUTE_ADD`, `ROUTE_CLEAR`, `ROUTE_START`), stop on `STOP`, back up a distance (`BACK_UP`) | Unit tests `Drive.Route`, `Safety.ObstacleStop`; system tests `test_route`, `test_obstacle_stop_and_back_up` |
| FTK-DC-007 | The component shall stop the drive and wait for the ground when: an obstacle is closer than `HAZARD_DISTANCE` ahead (not when backing up), the slip exceeds `SLIP_LIMIT`, the tilt exceeds `TILT_LIMIT`, the battery is below `BATTERY_RESERVE`, the visual odometry is missing for longer than `VO_LOST_LIMIT` | Unit tests `Safety.ObstacleStop`, `Safety.Slip`, `Safety.TiltStop`, `Safety.BatteryReserve`, `Safety.NavigationLost`; system tests `test_obstacle_stop_and_back_up`, `test_slip_stop_on_a_slope`, `test_tilt_stop`, `test_battery_reserve`, `test_visual_odometry_lost` |
| FTK-DC-008 | The component shall refuse a drive below the battery reserve, and every drive once the rover is lost (rolled over) | Unit tests `Safety.BatteryReserve`, `Safety.Lost`; system tests `test_battery_reserve`, `test_rollover_lost_then_reset` |
| FTK-DC-009 | The component shall treat the clock of the vehicle going back as a new power-on: navigation at `START_X`, `START_Y`, parked, counters at zero | Unit test `Navigation.PowerOn`; system tests `test_rollover_lost_then_reset`, `test_both_vehicles_start_at_their_places` |
| FTK-DC-010 | The component shall refuse invalid arguments (points beyond 100 m, back-up beyond 0.1–10 m, a full or empty route) | Unit test `Commands.Invalid` |

## 3. Design

### 3.1 Ports

| Port Data Type | Name | Direction | Kind | Usage |
|---|---|---|---|---|
| `Svc.Sched` | `schedIn` | Input | Sync | Rate group tick: commands, then the control steps |
| `MissionTestKit.RoverStep` | `stepOut` | Output | | Wheel speeds out, sensor measurements in |
| Standard | commands, events, telemetry, time, parameters | | | |

### 3.2 Modes (`MissionTestKit.DriveMode`)

`PARKED` → (`DRIVE_TO`, `TURN_TO`, `BACK_UP`, `ROUTE_START`) → `TURNING` / `DRIVING` → `PARKED` at the
end. A failed safety check: `HAZARD_STOP` (the last hazard in `LastHazard`), waiting for a new command.
A roll-over: `LOST`, until the power-on of a reset.

### 3.3 Control

* Turning: turn rate `HEADING_GAIN` × error, limited to `TURN_RATE`; opposite wheel speeds.
* Driving: speed `DRIVE_SPEED` (slower near the point), turn rate from the bearing error; the wheel
  speeds are the speed ± the turn rate × half the track.

### 3.4 Commands, events, telemetry, parameters

See `DriveCtrl.fpp` and [CONFIGURATION](../../../docs/CONFIGURATION.md).

## 5. Unit Testing

`test/ut/`: the tester plays a simple rover (skid steering, slip at will, a rock, a slope, a battery
drain, a gyro bias, visual odometry on/off, the sun) so that each check is exercised alone. 13 tests
cover FTK-DC-001 to FTK-DC-010.

System tests: `test/int/test_rover_drive.py` (9 tests) and `test/int/test_rover_and_helicopter.py`.

## 6. Change Log

| Date | Description |
|---|---|
| 2026-10-09 | Initial version: navigation (wheels, gyro, visual odometry, sun, slip), turn in place, drive to a point, routes, back-up, safety stops, start position for the pair rover + helicopter |
