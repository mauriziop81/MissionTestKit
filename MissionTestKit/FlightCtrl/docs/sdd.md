# MissionTestKit::FlightCtrl Component

## 1. Introduction

`MissionTestKit::FlightCtrl` is the flight software of a coaxial helicopter in the style of NASA's
Ingenuity. It estimates the state of the vehicle from its raw sensors (IMU, laser
rangefinder, visual odometry of the navigation camera), runs the flight modes and the
cascaded height, position and attitude controllers at 50 Hz, and applies the safety
logic: command refusals, emergency landings, sensor loss, takeoff abort.

It drives the vehicle through the `MissionTestKit.HeliStep` port. In MissionTestKit the other end
of the port is the simulator `MissionTestKit::HeliSim`; on a real vehicle it would be the sensor and
motor drivers.

## 2. Requirements

| Requirement | Description | Verification Method |
|---|---|---|
| FTK-FC-001 | The component shall take off to a commanded height above the terrain and hold it within `ALTITUDE_TOLERANCE` | Unit test `Vertical.TakeoffAndHover`; system test `test_first_flight` |
| FTK-FC-002 | The component shall change the height on `GOTO_ALTITUDE` | Unit test `Vertical.GotoAltitude` |
| FTK-FC-003 | The component shall land on `LAND` with a touchdown slower than the landing gear limit, and count the flight | Unit test `Vertical.GentleLanding`; system test `test_first_flight` |
| FTK-FC-004 | The component shall fly to a waypoint on `GOTO_POSITION`, keep the height above the terrain, and stop within `POSITION_TOLERANCE` | Unit tests `Horizontal.GotoPosition`, `Horizontal.TerrainFollowing`; system tests `test_cruise_follows_terrain`, `test_overfly_rock` |
| FTK-FC-005 | The component shall limit the commanded tilt to `MAX_TILT` and keep its heading | Unit test `Horizontal.AttitudeControl` |
| FTK-FC-006 | The component shall compensate a steady wind (integral terms) | Unit test `Horizontal.WindCompensation`; system test `test_crosswind_hold` |
| FTK-FC-007 | The component shall fly back to the takeoff point and land on `RETURN_HOME` | Unit test `Horizontal.ReturnHome`; system test `test_return_home` |
| FTK-FC-008 | The component shall refuse heights outside `[MIN, MAX_ALTITUDE]`, waypoints outside `GEOFENCE`, and cruises below `MIN_CRUISE_AGL` | Unit tests `Safety.AltitudeLimit`, `Safety.MaxAltitudeParameter`, `Safety.Geofence`, `Safety.CruiseTooLow`; system tests `test_altitude_limit_parameter`, `test_geofence_and_low_cruise_refused` |
| FTK-FC-009 | The component shall refuse flight commands on the ground, the takeoff with a battery below `BATTERY_RESERVE`, and the takeoff without valid sensors | Unit tests `Safety.CommandsRefusedOnGround`, `Safety.TakeoffRefusedLowBattery`, `Safety.TakeoffRefusedSensor` |
| FTK-FC-010 | The component shall land autonomously when the battery falls below `BATTERY_RESERVE`, and refuse operator commands during the emergency landing | Unit test `Safety.EmergencyLanding`; system test `test_emergency_landing_on_low_battery` |
| FTK-FC-011 | The component shall detect the loss of the vehicle and its recovery | Unit test `Safety.CrashDetection`; system tests `test_crash_detection_and_recovery`, `test_landing_on_rock_tips_over` |
| FTK-FC-012 | The component shall declare the rangefinder lost after `SENSOR_TIMEOUT` and land without it at a fixed fraction of the hover thrust, computed for the air of the moment to descend at `BLIND_DESCENT_SPEED` | Unit test `Sensors.RangefinderLost`; system test `test_rangefinder_failure` |
| FTK-FC-013 | The component shall bridge gaps of the visual odometry up to `NAV_TIMEOUT`, tolerate them below `NAV_MIN_AGL`, and otherwise land | Unit tests `Sensors.NavcamLost`, `Navigation.DeadReckoning`; system test `test_dust_storm_blinds_navcam` |
| FTK-FC-014 | The component shall correct the slant range for the tilt of the vehicle and for the mounting height `RANGEFINDER_HEIGHT` | Unit test `Sensors.RangeTiltCorrection` |
| FTK-FC-015 | The component shall stop estimating and deciding while the world is frozen (repeated samples) | Unit test `Simulation.PausedWorld`; system test `test_pause_and_resume` |
| FTK-FC-016 | The component shall abort a takeoff when the vehicle is still on the ground after `TAKEOFF_TIMEOUT` | Unit test `Safety.TakeoffAborted` |
| FTK-FC-017 | The component shall calibrate the gyro biases on the ground and keep the rotors idle until the calibration is complete (3 × `NAV_CALIBRATION_TIME`) | Unit tests `Navigation.GyroCalibration`, `Safety.TakeoffAborted`; system test `test_imu_calibration_on_pad` |
| FTK-FC-018 | The component shall estimate a gyro bias appearing in flight from the visual odometry | Unit test `Navigation.GyroBiasInFlight` |
| FTK-FC-019 | The component shall treat a backwards jump of the vehicle clock (world reset) as a power-on: back to LANDED, navigation and flight state cleared, no `Landed` event | Unit test `Simulation.WorldResetInFlight`; system test `test_return_home` |
| FTK-FC-020 | Before the liftoff the component shall refuse `GOTO_POSITION` and `RETURN_HOME`, and cancel the takeoff on `LAND` | Unit test `Safety.CommandsDuringCalibration` |
| FTK-FC-021 | The component shall store a route of up to `MAX_ROUTE_POINTS` (16) points, each with its own height above the terrain, refusing points outside `GEOFENCE` or below `MIN_CRUISE_AGL` | Unit test `Route.Validation` |
| FTK-FC-022 | On `ROUTE_START` the component shall fly the route points in order and hover after the last one; it shall refuse the start on the ground, without the camera or with an empty route, and abandon the route on `ROUTE_CLEAR` (hovering where it is), `GOTO_POSITION`, `RETURN_HOME`, `LAND` or an emergency | Unit tests `Route.FlyRoute`, `Route.Validation` |
| FTK-FC-023 | When the visual odometry is lost for longer than `NAV_TIMEOUT` in flight, the component shall search for ground features (height change `NAV_SEARCH_CLIMB`, figure-eight of `NAV_SEARCH_RADIUS` / `NAV_SEARCH_PERIOD`) for up to `NAV_SEARCH_TIME`, resume the cruise or the route if the camera tracks again without a break for 2 s, and otherwise land; a search started within 15 s of the end of the last one goes on with the time left | Unit tests `Navigation.NavSearchRecovery`, `Navigation.NavSearchFlicker`, `Navigation.NavSearchBudget`, `Sensors.NavcamLost` |
| FTK-FC-024 | Without the camera the component shall end the landing at `BLIND_LANDING_SPEED`, and refuse the commands that need the position | Unit tests `Sensors.NavcamLost`, `Navigation.NavSearchRecovery`, `Navigation.DeadReckoning` |
| FTK-FC-025 | The component shall measure the gravity on the ground with its accelerometers and take the air density from the air data, and derive from them and from its vehicle model the hover rotor speed, the thrust margin, the largest air speed, the largest horizontal acceleration and the blind landing thrust, with no value set per world | Unit tests `Sensors.RangefinderLost`, `Horizontal.AttitudeControl`; system test `test_modified_mars` |
| FTK-FC-026 | At rest on the ground the component shall align its heading on the sun sensor, when available | Unit test `Navigation.SunHeading` |
| FTK-FC-027 | With `AUTO_ADAPT` 0, or without air data sensors, the component shall use the `GRAVITY` and `AIR_DENSITY` loaded from the ground, and warn at the takeoff (`ParameterMismatch`) when the measured gravity or air density differs by more than 5% | Unit test `Performance.GroundValues`; system test `test_ingenuity_uses_values_from_the_ground` |
| FTK-FC-028 | On `SET_HEADING`, on the ground only, the component shall take the heading given from the ground | Unit test `Navigation.HeadingFromGround`; system test `test_ingenuity_uses_values_from_the_ground` |
| FTK-FC-029 | With `NAV_LOST_ACTION` 1, when the camera is lost in flight, the component shall fly back on the dead reckoning to `NAV_RETURN_MARGIN` beyond the last point where the camera tracked steadily (if within `NAV_RETURN_MAX_DISTANCE`), hover there once the camera tracks without a break for 2 s, abandoning the route, and otherwise search as in FTK-FC-023 | Unit tests `Navigation.NavReturnFromSand`, `Navigation.NavReturnThenSearch`; system test `test_sand_safe_pilot_flies_back` |
| FTK-FC-030 | The component shall do the action of each route point when it reaches it (`ROUTE_POINT_ACTION`: hold, a turn in place at `LOOK_AROUND_RATE`, a picture after `PHOTO_SETTLE_TIME`, a landing that ends the route), refusing actions without a point, during the route or out of range | Unit test `Route.Actions`; system test `test_route_actions_and_photo` |
| FTK-FC-031 | The component shall ask the color camera for a picture on `TAKE_PHOTO` and on the PHOTO action (a counter in the status sent with each step) | Unit test `Route.Actions`; system test `test_route_actions_and_photo` |
| FTK-FC-032 | On `LAND`, or on the battery reserve, while moving, the component shall stop at the point where it can stop (not at the point where the command found it), holding its height until the horizontal speed is below 0.4 m/s, then come down | Unit test `Landing.WhileCruising`; system test `test_mars_drone_flies` |
| FTK-FC-033 | The vehicle model of the component shall cover two coaxial rotors and a quadcopter (`ROTOR_COUNT`) | Unit test `Performance.QuadcopterModel`; system test `test_mars_drone_flies` |
| FTK-FC-034 | The component shall apply the behaviors chosen by parameters (the rules of the behavior editor): below the battery reserve land here or, with `LOW_BATTERY_ACTION` 1, fly home and land there unless below `BATTERY_CRITICAL`; with the camera lost search, fly back, or with `NAV_LOST_ACTION` 2 land at once | Unit tests `Behaviors.LowBatteryReturnHome`, `Behaviors.LowBatteryCritical`, `Behaviors.NavLostLandAtOnce`; system test `test_behavior_rules_low_battery` |

## 3. Design

### 3.1 Ports

| Port Data Type | Name | Direction | Kind | Usage |
|---|---|---|---|---|
| `Svc.Sched` | `schedIn` | Input | Synchronous | 1 Hz tick: dispatch commands, run 50 control steps, write telemetry |
| `MissionTestKit.HeliStep` | `stepOut` | Output | n/a | Thrust and torque commands to the vehicle; returns the raw sensor measurements (`MissionTestKit.HeliState`) |
| Standard (`Fw.Command`) | `cmdIn`, `cmdRegOut`, `cmdResponseOut` | | | Commands |
| Standard (`Fw.Event`, `Fw.Channel`) | `logOut`, `logTextOut`, `tlmOut`, `timeCaller` | | | Events, telemetry, time |
| Standard | `prmGetOut`, `prmSetOut` | | | Parameters |

The component is queued: commands are queued and dispatched at the start of each tick,
so command handlers never run concurrently with the control loop.

### 3.2 Functional Description

Each `schedIn` tick runs `CONTROL_STEPS_PER_TICK` (50) control steps of `CONTROL_PERIOD`
(20 ms). Each step:

1. computes the thrust (height loop) and the torques (position, speed and attitude loops)
   from the current estimate;
2. calls `stepOut`, which returns the sensor measurements of the end of the step;
3. if the sample is new, updates the navigation filter (`StateEstimator`) and then the
   flight mode.

**Navigation filter (`StateEstimator`).** It is a fixed-gain, Kalman-like filter: gyro
integration, accelerometer prediction corrected by the visual odometry (velocity,
position, heading; tilt and gyro bias from the velocity error), and height and vertical
speed from the rangefinder with a vertical accelerometer bias estimate. On the ground it
levels from the accelerometers and calibrates the gyro biases. Visual odometry is used as a
relative measurement: after an interruption its reference is re-anchored on the filter and
its motion rotated into the filter frame. Gains: `NAV_*` parameters.

**Controllers.**

* **Height:** height error → vertical speed setpoint → thrust, with gravity feed-forward
  and tilt compensation. The thrust never drops below (1 − `MIN_THRUST_DROP`) of the hover
  thrust.
* **Horizontal:** position error → speed setpoint, limited to `CRUISE_SPEED` → acceleration,
  with an integral term for the wind, limited to the largest horizontal acceleration of the
  performance model → roll/pitch setpoints, limited to `MAX_TILT` (`FINAL_APPROACH_TILT` near
  the ground when landing).
* **Attitude:** PID on the estimated angles and bias-corrected rates. The integrators are
  limited to a share (`MAX_INTEGRAL_SHARE`) of the control torque at the hover thrust
  (`CONTROL_TORQUE_ARM` × `VEHICLE_MASS` × gravity): the steady torque of the rotor flapping
  grows with the thrust, so does the limit.

**Performance model.** The gravity is measured by the accelerometers at rest on the ground
(`GRAVITY` is only used before that), the air density comes from the air data sensors. With the
vehicle model (`VEHICLE_MASS`, `ROTOR_RADIUS`, `THRUST_COEFF`, `COAXIAL_LOSS`, `MAX_ROTOR_RPM`,
`ROTOR_DRAG_COEFF`, `FLAP_MOMENT_ARM`, `CONTROL_TORQUE_ARM`) they give the hover rotor speed, the
thrust margin, the induced speed, the largest air speed at which the attitude can be held
(blade flapping against the control torque), the largest horizontal acceleration
(min(g tan `MAX_TILT`, g √(margin² − 1))) and the blind landing thrust (descent at
`BLIND_DESCENT_SPEED`: r = 1 / (1 + v / 2v_i)). All are telemetry. Nothing is set per world: a
modified Mars (thinner or warmer air) is handled by itself.

**Heading on the ground.** At rest on the ground, when the sun sensor gives a heading (daylight,
thin dust), the filter aligns its heading on it: the heading error of a flight does not pile up
into the next one.

### 3.3 State: flight modes

| Mode | Meaning | Leaves to |
|---|---|---|
| LANDED | On the ground, rotors idle | CLIMBING (`TAKEOFF`) |
| CLIMBING | Climbing to the target; on the pad first waits for the IMU calibration | HOVERING (target reached), LANDED (takeoff aborted or cancelled), EMERGENCY_LANDING |
| HOVERING | Holding position and height | CLIMBING / DESCENDING (`GOTO_ALTITUDE`), CRUISING (`GOTO_POSITION`, `RETURN_HOME`), LANDING (`LAND`), EMERGENCY_LANDING |
| DESCENDING | Descending to the target | HOVERING, EMERGENCY_LANDING |
| CRUISING | Flying to a waypoint or to the next route point, following the terrain | HOVERING (waypoint or last route point reached), CRUISING (next route point), LANDING (home reached), EMERGENCY_LANDING |
| LANDING | Commanded landing | LANDED (touchdown) |
| EMERGENCY_LANDING | Autonomous landing (battery, sensor lost) | LANDED (touchdown) |
| CRASHED | Vehicle lost | LANDED (vehicle recovered by a world reset) |

From any mode, a world reset (the vehicle clock goes back) returns to LANDED.

**Camera search.** When the camera is lost in HOVERING or CRUISING above `NAV_MIN_AGL`, the
component enters the search (telemetry `NavSearching`): the mode becomes HOVERING with a
changed target height and a figure-eight flown by dead reckoning; the cruise or route in
progress is remembered. If the camera recovers, the target height and the cruise are
restored; after `NAV_SEARCH_TIME` it goes to EMERGENCY_LANDING. `NAV_SEARCH_TIME` = 0 lands at
once.

## 4. Dictionaries

The authoritative definitions are in [`FlightCtrl.fpp`](../FlightCtrl.fpp).

* **Commands:** `TAKEOFF(altitude)`, `GOTO_ALTITUDE(altitude)`, `GOTO_POSITION(x, y)`,
  `RETURN_HOME`, `LAND`, `ROUTE_ADD(x, y, altitude)`, `ROUTE_CLEAR`, `ROUTE_START`.
* **Events:**
  * flight: mode changes, takeoff, waypoints, landing;
  * route: point added, route full, cleared, started, leg started, completed, abandoned, empty;
  * refusals: altitude, geofence, low cruise, battery, sensor, command refused;
  * emergencies: battery, sensor lost/recovered, camera search started/succeeded/failed,
    takeoff aborted, vehicle lost/recovered.
* **Telemetry:**
  * mode, targets, estimated position, height and vertical speed;
  * attitude and commanded attitude, wind compensation;
  * sensor validity, tracked features, estimated gyro biases, camera search in progress;
  * route length and point being flown to;
  * flight statistics;
  * performance: measured gravity, air density, hover rotor speed, thrust margin, largest air
    speed, largest horizontal acceleration, blind landing thrust.
* **Parameters (tunable from the ground with `PRM_SET`):**
  * vehicle model (mass, inertias, rotor, blade flapping, control torque);
  * gravity used until it is measured on the pad;
  * loop gains, speeds and limits (`MAX_TILT`, `MIN_THRUST_DROP`, `MAX_INTEGRAL_SHARE`, final
    approach);
  * tolerances, geofence, minimum heights, battery reserve;
  * sensor timeouts, blind landing settings, camera search (`NAV_SEARCH_*`);
  * navigation filter gains and calibration time, rangefinder mounting height.

## 5. Unit Testing

The unit tests are in `test/ut/` (`fprime-util check`). The tester plays the vehicle: a
rigid body with the blade flapping of the simulator, configurable terrain (flat or a hill),
disturbances, battery, thrust scale and sensors (gyro biases, dropouts, frozen world, air
density of Jezero or no air data, sun sensor, a sand field where the camera sees nothing). Its
accelerometers measure the rotor H-force too (without it the dead reckoning drifted for a reason that
the real vehicle does not have). 43 tests cover FTK-FC-001 to FTK-FC-034; see the verification column above and
[TESTING](../../../docs/TESTING.md).

System tests (`test/int/test_heli_flight.py`) fly the component against `MissionTestKit::HeliSim` in
the `Ref` deployment through the F´ GDS.

## 6. Change Log

| Date | Description |
|---|---|
| 2026-10-05 | Initial version: modes, controllers, safety logic |
| 2026-10-06 | Navigation filter (IMU, rangefinder, visual odometry), sensor fault handling, takeoff abort |
| 2026-10-07 | World reset as power-on, IMU calibration before takeoff, commands before liftoff, rangefinder mounting height; controller limits, tolerances and filter settings moved to parameters |
| 2026-10-08 | Routes (`ROUTE_ADD` / `ROUTE_CLEAR` / `ROUTE_START`), camera search before the emergency landing, slower landing without the camera; queue of the `Ref` instance enlarged to 64 (a whole route arrives at once); the search goes lower by default (`NAV_SEARCH_CLIMB` −1.5 m, floor at `MIN_CRUISE_AGL`) with a wider, slower figure-eight (3 m, 20 s); shorter search (8 s) and blind landing at 0.4 m/s, so that the whole blind phase stays short enough for the drift of the dead reckoning; the search ends only after 2 s of steady camera tracking and a search soon after the last one goes on with the time left (a flickering camera had caused long blind phases and crashes in the Monte Carlo campaign); performance model (gravity measured on the pad, air density from the air data, vehicle model): `MAX_TILT_ACCEL` and `BLIND_THRUST_RATIO` replaced by derived values (`BLIND_DESCENT_SPEED`), attitude integrators limited to a share of the control torque (`MAX_INTEGRAL_SHARE`, `CONTROL_TORQUE_ARM`); heading aligned on the sun sensor on the ground (an 18° heading error piled up over flights without a reset had sent a route off course) |
| 2026-10-09 | Values from the ground (`AUTO_ADAPT`, `AIR_DENSITY`, `ParameterMismatch`) and `SET_HEADING`, for Ingenuity as it was; flight back out of the sand (`NAV_LOST_ACTION`, `NAV_RETURN_*`); actions at the route points (`ROUTE_POINT_ACTION`) and the color camera trigger (`TAKE_PHOTO`, `photos` in the status); a landing while moving stops first, ahead; quadcopter in the vehicle model (`ROTOR_COUNT`) |
| 2026-10-09 | Behaviors chosen by parameters for the behavior editor: `LOW_BATTERY_ACTION` (land here / fly home), `BATTERY_CRITICAL`, `NAV_LOST_ACTION` 2 (land at once) |
