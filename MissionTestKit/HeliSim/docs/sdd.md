# MissionTestKit::HeliSim Component

## 1. Introduction

`MissionTestKit::HeliSim` is the simulated world of MissionTestKit: a coaxial helicopter in the style
of NASA's Ingenuity, its environment (configurable world, atmosphere, wind, dust, sun,
procedural terrain) and its sensors (IMU, laser rangefinder, navigation camera with visual
odometry, leg contact switches).

At each step it receives the thrust and torque commands of the flight software through
the `MissionTestKit.HeliStep` port, integrates the physics, and returns only what the onboard sensors
measure. It also records every session in a flight recording (JSON Lines) that the
dashboard replays.

It is a ground/test component: on a real vehicle it would be replaced by the sensor and
motor drivers behind the same port.

## 2. Requirements

| Requirement | Description | Verification Method |
|---|---|---|
| FTK-SIM-001 | The component shall generate the same terrain (hills, rocks, texture, sand) for the same seed, identical to the Python twin `tools/terrain.py` | Unit tests `Terrain.GoldenValues`, `Terrain.Properties`, `Terrain.SeedParameter`; system test `test_terrain_matches_simulator` |
| FTK-SIM-002 | The component shall compute the air density from the pressure, the gas constant and a day/night temperature cycle | Unit test `Atmosphere.DensityAndTemperature`; system test `test_hot_thin_air` |
| FTK-SIM-003 | The component shall model the rotors: thrust ∝ ρ(ΩR)², momentum and profile power, motor lag, coaxial losses, ground effect, blade flapping, control torque proportional to the thrust | Unit tests `Rotor.ThinAirModel`, `Rotor.MotorLag`, `Rotor.GroundEffect`, `Rotor.CoaxialRotors`, `Rotor.Flapping` |
| FTK-SIM-004 | The component shall integrate the rigid body with 6 degrees of freedom: resting on the ground, liftoff, attitude dynamics, horizontal flight | Unit tests `Physics.RestsOnGround`, `Physics.Liftoff`, `Physics.AttitudeDynamics`, `Physics.HorizontalFlight` |
| FTK-SIM-005 | The component shall detect touchdowns and crashes: hard landing above `CRASH_SPEED`, collision above `MAX_CONTACT_SPEED`, tip-over above `MAX_SLOPE` | Unit tests `Physics.GentleTouchdown`, `Physics.FreeFallCrash`, `Contact.ObstacleCollision`, `Contact.TipOver` |
| FTK-SIM-006 | The component shall model a steady wind with turbulence and commanded vertical gusts | Unit tests `Environment.Wind`, `Environment.WindGust`; system tests `test_crosswind_hold`, `test_wind_gust_rejection` |
| FTK-SIM-007 | The component shall drain the battery with the electrical power and stop the rotors when it is empty | Unit tests `Battery.Drain`, `Battery.Depleted`; system test `test_crash_detection_and_recovery` |
| FTK-SIM-008 | The component shall model the IMU: gyro bias at turn-on, random walk and temperature dependence; accelerometer bias and noise; specific force | Unit test `Sensors.Imu`; system test `test_imu_calibration_on_pad` |
| FTK-SIM-009 | The component shall render the ground seen by the navigation camera and compute visual odometry from tracked features; the odometry shall fail on featureless ground, at night and in thick dust; without the rangefinder it shall go on with the last distance carried on by the zoom of the pictures while the features stay tracked | Unit tests `Sensors.NavcamOdometry`, `Sensors.NavcamWithoutRangefinder`, `Sensors.FeaturelessGround`, `Sensors.DustAndBrownout`; system tests `test_navcam_sees_terrain`, `test_dust_storm_blinds_navcam` |
| FTK-SIM-010 | The component shall measure the slant range from the sensor height `SENSOR_HEIGHT`, with noise growing with the dust and a maximum range | Unit tests `Sensors.Noise`, `Sensors.DustAndBrownout` |
| FTK-SIM-011 | The component shall delay the measurements by `SENSOR_DELAY`, and inject the faults `NOISY` and `DROPOUT` on command | Unit tests `Sensors.Delay`, `Sensors.Faults`; system tests `test_rangefinder_failure`, `test_noisy_rangefinder` |
| FTK-SIM-012 | The component shall report a touchdown through the leg contact switches even if the vehicle bounced off within the same step | System test `test_rangefinder_failure` |
| FTK-SIM-013 | The component shall pause, resume and reset the simulation on command, and reject invalid command arguments | Unit tests `Simulation.PauseResume`, `Simulation.Reset`, `Simulation.InvalidCommands`; system test `test_pause_and_resume` |
| FTK-SIM-014 | The component shall compute its physics from its world parameters (gravity, atmosphere, day length), so that the values of Mars can be changed | Unit test `World.EarthAndMoon`; system test `test_modified_mars` |
| FTK-SIM-015 | The component shall record each active session in a JSON Lines file (header, 20 frames/s, events, one camera picture per second), and drop any line that does not fit its buffer | Unit test `Recorder.FlightRecording` |
| FTK-SIM-016 | The component shall cover the share `TERRAIN_SAND` of the terrain with smooth sand, keeping the pad area textured, identically to the Python twin | Unit test `Terrain.Properties`; system test `test_terrain_matches_simulator` |
| FTK-SIM-017 | The component shall generate `TERRAIN_ROCKS` rocks (the seed's number when negative) scaled by `TERRAIN_ROCK_SIZE`, the first rocks being the same for every number and none reaching the pad | Unit test `Terrain.Rocks` |
| FTK-SIM-018 | The component shall place rocks on `SIM_PLACE_ROCK` (at most 16, refused outside the map, under the vehicle or with a size out of range), keep them across resets and new terrains, remove them on `SIM_CLEAR_ROCKS`, and write them at the start of each recording | Unit test `Terrain.Rocks` |
| FTK-SIM-019 | The component shall report the terrain in use (seed, sand, rocks, rock size, placed rocks) at every telemetry tick | Unit tests `Terrain.SeedParameter`, `Terrain.Rocks` |
| FTK-SIM-020 | The component shall follow a change of the steady wind setting gradually (first-order lag `WIND_CHANGE_TIME`) | Unit tests `Environment.Wind`, `Rotor.Flapping` |
| FTK-SIM-021 | The component shall measure the air density (air data, 1% error) and, at rest on the ground in daylight through thin dust, the absolute heading (sun sensor, `SUN_SENSOR_NOISE`, `SUN_SENSOR_MAX_DUST`), on the vehicles that have these sensors (`AIR_DATA_SENSOR`, `SUN_SENSOR`) | Unit test `Sensors.VehicleSensors`; system test `test_modified_mars`; unit test `Navigation.SunHeading` (flight software) |
| FTK-SIM-022 | The component shall model a quadcopter (`ROTOR_COUNT` 4): a motor mixer sharing the commanded thrust and torques among four rotors on arms of `ROTOR_ARM`, each with its speed limit and its motor lag, the yaw from their reaction torques (`ROTOR_TORQUE_COEFF`) | Unit test `Physics.Quadcopter`; system test `test_mars_drone_flies` |
| FTK-SIM-023 | The component shall take a picture with the color camera each time the counter of the flight software status grows, with an event and a recording entry at the true pose of that moment | Unit test `Sensors.ColorCamera`; system test `test_route_actions_and_photo` |
| FTK-SIM-024 | The component shall charge the battery with a solar panel (height of the Sun, dust), keep the electronics warm with heaters below `HEATER_SETPOINT` while the battery has energy, and lose the vehicle below `ELECTRONICS_MIN_TEMP` (crash reason `FROZEN`) | Unit tests `Energy.MartianDay`, `Energy.NightWithoutEnergy`; system test `test_martian_night` |
| FTK-SIM-025 | On `SIM_WAIT`, on the ground with the rotors stopped, the component shall let up to 48 hours of local time go by, with the slow processes of the day (Sun, temperature, charging, heaters) | Unit test `Energy.MartianDay`; system test `test_martian_night` |

## 3. Design

### 3.1 Ports

| Port Data Type | Name | Direction | Kind | Usage |
|---|---|---|---|---|
| `MissionTestKit.HeliStep` | `step` | Input | Guarded | Advance the world by `dt` under the given commands, return the sensor measurements |
| Standard (`Fw.Command`) | `cmdIn`, `cmdRegOut`, `cmdResponseOut` | | | Simulation commands |
| Standard (`Fw.Event`, `Fw.Channel`) | `logOut`, `logTextOut`, `tlmOut`, `timeCaller` | | | Events, telemetry, time |
| Standard | `prmGetOut`, `prmSetOut` | | | Parameters |

The component is passive: `step` and the commands are guarded by the component mutex.

### 3.2 Functional Description

A `step` call integrates the world in sub-steps of `INTEGRATION_STEP` (5 ms) up to `dt`,
then measures the sensors.

1. **Rotors:**
   * the rotor speed follows the thrust command with a motor lag;
   * thrust and power depend on the air density;
   * the ground effect raises the thrust near the ground;
   * the control torques follow the commands through a servo lag, limited by an authority
     proportional to the thrust.
2. **Forces:**
   * thrust along the body axis;
   * rotor H-force (blade flapping) opposing the air speed in the rotor plane, also pitching
     the vehicle;
   * vertical inflow damping;
   * gravity.
3. **Ground contact:**
   * resting, liftoff when the thrust exceeds the weight;
   * touchdown with the crash checks of FTK-SIM-005.
4. **Environment:**
   * Gauss–Markov turbulence and gusts;
   * gyro bias random walk;
   * temperature and solar time from the simulation clock;
   * the battery drains.
5. **Sensors** (on a delayed copy of the true state):
   * IMU;
   * slant range;
   * navigation camera at `NAV_PERIOD`: rendering, feature tracking, similarity fit;
   * battery, contact switches.

The terrain (`Terrain` library) and the navigation camera (`NavCamera` library) are plain
C++ classes owned by the component.

### 3.3 Configuration outside the parameters

The flight recorder is a ground-side function configured by the process environment:

| Variable | Meaning |
|---|---|
| `FLIGHTTESTKIT_RECORD_DIR` | Directory of the recordings; unset: no recording (unit tests) |
| `FLIGHTTESTKIT_RECORD_NAME` | Forced file name of the next recording (Monte Carlo runner) |
| `FLIGHTTESTKIT_RECORD_IMAGES` | `0`: no camera pictures in the recordings |

Files are written with the F´ OS layer (`Os::File`), and lines are formatted with
`Fw::stringFormat` into fixed-size buffers.

## 4. Dictionaries

The authoritative definitions are in [`HeliSim.fpp`](../HeliSim.fpp).

* **Commands:** `SIM_RESET`, `SIM_PAUSE`, `SIM_RESUME`, `SIM_SET_BATTERY(level)`,
  `SIM_WIND_GUST(acceleration, duration)`, `SIM_SENSOR_FAULT(sensor, fault)`,
  `SIM_SET_POSITION(x, y)`, `SIM_PLACE_ROCK(x, y, radius, height)`, `SIM_CLEAR_ROCKS`.
* **Events:**
  * liftoff, touchdown, crash (reason), battery depleted;
  * reset, pause, resume, terrain generated;
  * forced battery, gust, sensor fault injected, camera visibility, position forced, rock
    placed, placed rocks removed;
  * invalid argument.
* **Telemetry:**
  * true state (time, position, height, speeds, attitude);
  * rotors (speed, thrust, maximum thrust, power), battery;
  * environment (gravity, solar time, temperature, density, wind, gust, dust);
  * sensors (range, validity, faults, tracked features, ground effect, IMU temperature, true
    gyro biases);
  * last touchdown speed; terrain in use: seed, sand, rocks, rock size, placed rocks (every tick).
* **Parameters:**
  * vehicle: mass, inertias, rotors, motors, servos, aerodynamics, power, battery, landing
    gear limits, sensor height;
  * world: gravity, gas constant, day length, pressure, temperatures, solar hour;
  * terrain: seed, sand, number and size of the rocks;
  * environment: wind, turbulence, dust, brownout height;
  * sensors: delay, noises, biases, maximum range, camera period/noise/features, noise seed.

## 5. Unit Testing

The unit tests are in `test/ut/` (`fprime-util check`). The tester drives the `step` port
directly and checks the physics against analytic expectations. 40 tests cover FTK-SIM-001
to FTK-SIM-025 (see the verification column above and [TESTING](../../../docs/TESTING.md)). The Python twin of the terrain is
checked against golden values.

## 6. Change Log

| Date | Description |
|---|---|
| 2026-10-05 | Initial version: vertical flight, terrain, battery, crash detection |
| 2026-10-06 | 6-DOF rigid body, Mars rotor aerodynamics, wind, dust, sensors with noise/delay/faults, pause, flight recorder, configurable worlds; IMU with drift, ground effect, flapping, coaxial rotors, rendering navigation camera |
| 2026-10-07 | Leg contact switches, control authority proportional to the thrust, realistic flapping coefficient; recorder on `Os::File`; `SENSOR_HEIGHT` and `MAX_CONTACT_SPEED` moved to parameters; optional camera pictures in the recordings |
| 2026-10-08 | Amount of sand (`TERRAIN_SAND`); number and size of the rocks (`TERRAIN_ROCKS`, `TERRAIN_ROCK_SIZE`); rocks placed and removed on command; terrain telemetry at every tick; a vehicle at rest does not write in the recording of the last flight; visual odometry without the rangefinder (scale carried on by the zoom of the pictures: in the Monte Carlo campaign the emergency landings after a rangefinder failure no longer slide sideways while the camera sees the ground); share of sand as a real share of the ground; wind changes followed gradually (`WIND_CHANGE_TIME`: a step had overturned the vehicle); control torque per newton of thrust (`CONTROL_TORQUE_ARM`, no Mars reference); air data (density) and sun sensor heading in `HeliState`; recording version 3 |
| 2026-10-09 | Sensors per vehicle (`AIR_DATA_SENSOR`, `SUN_SENSOR`); quadcopter with a motor mixer (`ROTOR_COUNT`, `ROTOR_ARM`, `ROTOR_TORQUE_COEFF`); color camera triggered by the flight software (`PhotoTaken`); the Martian day: solar panel, warm box of the electronics with heaters, frozen electronics (`FROZEN`), accelerated time (`SIM_WAIT`); telemetry `SolarPower`, `HeaterPower`, `ElectronicsTemp`; recordings version 4 |
| 2026-10-09 | The line writer of the recordings moved to `Recorder/RecordLine.hpp`, shared with the rover simulator (no change of the format) |
