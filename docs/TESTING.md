# MissionTestKit – Testing

*Author: Maurizio Pagano, Italy — mpagano81@gmail.com*

MissionTestKit is tested at three levels:

| Level | What | How many | Time |
|---|---|---|---|
| Unit tests | Each component alone, on the autocoded F´ tester (`fprime-util check`) | 40 `HeliSim` + 43 `FlightCtrl` + 10 `RoverSim` + 13 `DriveCtrl` + 8 `OrbitSim` + 9 `AdcsCtrl` | about 1 minute each |
| End-to-end tests | The real software of each vehicle against its simulator, in the `Ref` deployment, through the F´ GDS (pytest + F´ Integration Test API) | 33 helicopter + 9 rover + 3 rover with helicopter + 4 CubeSat | about 1 h 40 min, real time |
| Monte Carlo campaigns | Complete missions with random terrain, weather, sensors and faults, faster than real time | as many as wanted | about 40 flights per 100 s per process |

The requirements of each component and the tests that verify them are in the Software
Design Documents: [`FlightCtrl`](../MissionTestKit/FlightCtrl/docs/sdd.md), [`HeliSim`](../MissionTestKit/HeliSim/docs/sdd.md),
[`DriveCtrl`](../MissionTestKit/DriveCtrl/docs/sdd.md), [`RoverSim`](../MissionTestKit/RoverSim/docs/sdd.md),
[`AdcsCtrl`](../MissionTestKit/AdcsCtrl/docs/sdd.md), [`OrbitSim`](../MissionTestKit/OrbitSim/docs/sdd.md).

## 1. Unit tests

```bash
source <parent>/fprime/.venv/bin/activate
cd <parent>/MissionTestKit/MissionTestKit/HeliSim    && fprime-util generate --ut && fprime-util check -j 8
cd <parent>/MissionTestKit/MissionTestKit/FlightCtrl && fprime-util check -j 8
# the same in RoverSim, DriveCtrl, OrbitSim, AdcsCtrl
```

### 1.1 `HeliSim` (40)

The tester drives the `step` port directly and checks the physics against analytic
expectations.

| Group | Tests | What they check |
|---|---|---|
| Terrain | `GoldenValues`, `Properties`, `SeedParameter`, `Rocks` | Same values as the Python twin; flat pad, rocks away from it, sand and rough ground both present; `TERRAIN_SEED` regenerates the terrain under the vehicle; number and size of the rocks, rocks placed by command (kept by a new terrain, refused under the vehicle, removed) |
| Atmosphere | `DensityAndTemperature` | Ideal gas density, day/night cycle |
| Rotor | `ThinAirModel`, `MotorLag`, `GroundEffect`, `CoaxialRotors`, `Flapping` | Thrust and power in Martian air, motor lag, Cheeseman–Bennett ground effect, coaxial losses, H-force and pitching from blade flapping |
| Physics | `RestsOnGround`, `Liftoff`, `FreeFallCrash`, `GentleTouchdown`, `AttitudeDynamics`, `HorizontalFlight`, `Quadcopter` | Ground contact, liftoff, crash on hard landing, soft touchdown, attitude and horizontal dynamics; the Mars drone: thrust and rotor speed of the model, roll and yaw from differential thrust through the mixer, no rotor beyond its limit |
| Contact | `ObstacleCollision`, `TipOver` | Collision with a rock, tip-over on a slope |
| Environment | `Wind`, `WindGust` | Steady wind with turbulence, a change of the wind followed gradually (`WIND_CHANGE_TIME`), commanded gusts |
| Battery | `Drain`, `Depleted` | Energy drained by the power; rotors stop when empty |
| Energy | `MartianDay`, `NightWithoutEnergy` | Solar charging at noon, a whole day from half a battery (the Sun gives more than the heaters take), midnight without sunlight, no waiting in the air; an empty battery at dusk: the electronics freeze, the vehicle is lost (`FROZEN`) |
| Sensors | `Imu`, `NavcamOdometry`, `NavcamWithoutRangefinder`, `FeaturelessGround`, `Delay`, `Noise`, `Faults`, `DustAndBrownout`, `VehicleSensors`, `ColorCamera` | Air data and sun sensor only on the vehicles that have them; a picture of the color camera each time the counter of the flight software grows; IMU biases and drift, visual odometry (also without the rangefinder, scaled by the zoom of the pictures), no features on smooth sand, latency, noise, `NOISY` / `DROPOUT` faults, dust and brown-out |
| Simulation | `InvalidCommands`, `PauseResume`, `Reset` | Argument checks, pause, reset |
| Recorder | `FlightRecording` | One file per active session, header, frames, events, pictures |
| World | `EarthAndMoon` | The physics follows the world parameters (gravity, gas, pressure): a dense air and no air at all |

### 1.2 `FlightCtrl` (43)

The tester plays the vehicle: a rigid body with the blade flapping of the simulator (its H-force also
felt by the accelerometers), configurable terrain, disturbances, battery, thrust scale and sensors
(air density of Jezero or no air data, a sand field where the camera sees nothing).

| Group | Tests | What they check |
|---|---|---|
| Vertical | `TakeoffAndHover`, `GotoAltitude`, `GentleLanding` | Takeoff and height hold, height changes, landing slower than the landing gear limit |
| Horizontal | `GotoPosition`, `AttitudeControl`, `WindCompensation`, `TerrainFollowing`, `ReturnHome` | Waypoints, tilt limit and heading, wind integral, height kept over a hill, return and landing on the pad |
| Route | `FlyRoute`, `Validation`, `Actions` | A route of several points flown in order at their heights; refusals (outside the geofence, too low, more than 16 points, empty route, on the ground); clearing a route in flight stops the vehicle where it is; actions at the points: hold 3 s, a full turn in place, a picture (its trigger reaches the camera), land at the last point |
| Landing | `WhileCruising` | LAND at cruise speed: no descent while braking, stop ahead, no flying back, gentle touchdown |
| Performance | `GroundValues`, `QuadcopterModel` | Ingenuity: the loaded gravity and air density are used, a different measured gravity raises `ParameterMismatch`; the performance model of a quadcopter |
| Safety | `AltitudeLimit`, `MaxAltitudeParameter`, `Geofence`, `CruiseTooLow`, `CommandsRefusedOnGround`, `TakeoffRefusedLowBattery`, `TakeoffRefusedSensor`, `EmergencyLanding`, `CrashDetection`, `TakeoffAborted`, `CommandsDuringCalibration` | Command refusals, low battery emergency landing, vehicle loss, takeoff abort without lift, commands before the liftoff |
| Sensors | `RangefinderLost`, `NavcamLost`, `RangeTiltCorrection` | Blind landing without the rangefinder (thrust computed for the air: about 95% of the hover thrust on Mars); camera lost: search, then emergency landing; slant range correction |
| Navigation | `GyroCalibration`, `GyroBiasInFlight`, `SunHeading`, `HeadingFromGround`, `NavSearchRecovery`, `NavSearchFlicker`, `NavSearchBudget`, `DeadReckoning`, `NavReturnFromSand`, `NavReturnThenSearch` | Gyro biases calibrated on the ground and in flight; heading aligned on the ground by the sun sensor (a flight to the east then goes east); camera found again during the search (route resumed after 2 s of steady tracking); a flickering camera does not end the search; a new search soon after the last one goes on with the time left; dead reckoning across a gap; heading given from the ground (`SET_HEADING`, refused in flight); out of a sand field the vehicle flies back and hovers on textured ground, or searches if it still sees nothing |
| Behaviors | `LowBatteryReturnHome`, `LowBatteryCritical`, `NavLostLandAtOnce` | The rules of the behavior editor: below the reserve it flies home and lands there, or lands where it is below the critical level or with the other rule; camera lost: landing at once, no search |
| Simulation | `PausedWorld`, `WorldResetInFlight` | Frozen world: no decisions; world reset in flight treated as a power-on |

### 1.3 `RoverSim` (10)

| Group | Tests | What they check |
|---|---|---|
| Drive | `Straight`, `TurnInPlace` | Skid steering: 3% slip on firm ground, the wheels count the turn, the visual odometry the motion; turning in place measured by the gyro |
| Ground | `SandSlip`, `RockBlocks`, `Rollover` | On sand 30% slip, the odometry over-reports, no visual odometry; a rock 1 m high seen by the hazard cameras blocks the rover, backing off frees it; a low rock is climbed (14° of pitch), beyond the tilt limit the rover rolls over and is lost |
| Energy | `BatteryAndRtg` | −110 W driving, +40 W parked from the RTG; empty without the RTG: the wheels stop |
| Sensors | `SunSensor`, `Faults` | The sun heading at rest in daylight only (not moving, not at night, not in a dust storm); faults of the visual odometry and of the hazard cameras |
| Simulation | `Control` | Invalid arguments, pause, reset (also to another start position), placed rocks, a new terrain seed |
| Recorder | `DriveRecording` | A drive recorded at 5 Hz with the placed rocks; a reset starts a new file |

### 1.4 `DriveCtrl` (13)

The tester plays a simple rover whose slip, slope, battery, gyro bias, visual odometry and sun can be
set at will.

| Group | Tests | What they check |
|---|---|---|
| Drive | `DriveToPoint`, `TurnThenDrive`, `TurnTo`, `Route` | Driving to a point, turning first when it is to the side, turning to a heading at the limited rate, a route of three points, STOP and ROUTE_CLEAR |
| Safety | `ObstacleStop`, `Slip`, `NavigationLost`, `TiltStop`, `BatteryReserve`, `Lost` | Stop 1 m before a rock, back up and go around it; 20% slip measured and corrected, 80% stops the drive; no visual odometry: the wheels alone fall short, after 10 s the drive stops; 30° of tilt stops it; no drive below the reserve, a drive stops at the reserve; a roll-over: every drive refused |
| Navigation | `HeadingSources`, `PowerOn` | Gyro bias learned at rest, heading from the sun and from the ground; a new power-on at the origin or at another start position |
| Commands | `Invalid` | Invalid arguments, empty and full routes |

### 1.5 `OrbitSim` (8)

| Group | Tests | What they check |
|---|---|---|
| Orbit | `Circular`, `Eclipse` | One orbit at 400 km (period, height within the J2 oscillation, back to the start), the shadow of Mars half an orbit later |
| Attitude | `MomentumExchange`, `WheelsAndThrusters` | The wheels damp a rotation keeping the total angular momentum; a wheel saturates; the thrusters use propellant until empty |
| Sensors | `All` | Star tracker (accuracy, fault, rate limit), sun sensors, gyro bias, orbit from the ground |
| Camera | `Images` | A picture of the black sky, then of the south pole; one picture per request |
| Energy | `Power` | Solar charging with the panels to the Sun; an empty battery in the shadow stops the wheels |
| Simulation | `Control` | Invalid arguments, tumble, pause, reset |

### 1.6 `AdcsCtrl` (9)

In closed loop with `OrbitSim`; the tester degrades the measurements (star tracker lost, low battery, a
false rate or wheel momentum, the clock of a power-on).

| Group | Tests | What they check |
|---|---|---|
| Modes | `DetumbleThenSunSafe`, `PowerOn` | 4°/s out of the deployer damped in less than a minute, then the panels to the Sun within 2°; a power-on detumbles again |
| Pointing | `Nadir`, `TargetAndImage` | The camera on the nadir within 0.3°, attitude and rate estimates against the truth; a target on Mars and a picture; refused before pointing or below the horizon |
| Wheels | `MomentumDump` | A dump on command and by itself, the panels held on the Sun |
| Safety | `Battery`, `StarTracker`, `Rate` | Low battery, star tracker lost for 5 minutes, a high rate: back to the Sun or detumbling |
| Commands | `Refusals` | Camera modes refused while detumbling or without a target; invalid targets |

## 2. End-to-end flight tests

The demo (or at least the GDS with the `MtkDeployment` deployment) must be running.

```bash
source <parent>/fprime/.venv/bin/activate
cd <parent>/MissionTestKit/MissionTestKitProject
python -m pytest ../test/int/test_heli_flight.py \
    --dictionary build-artifacts/Linux/MtkDeployment/dict/MtkDeploymentTopologyDictionary.json \
    --logs /tmp/mtk-int-logs -q
```

All the files at once: `python -m pytest ../test/int --dictionary …` (about 1 h 40 min).

* Select tests with `-k "<expression>"`, e.g. `-k "modified_mars or crosswind"`.
* From the dashboard: **▶ Run the tests**; each test is linked to the recording of its
  flight (▶ flight). **■ Stop** stops them.
* Every test starts from the `vehicle` fixture: world resumed, sensors nominal, placed rocks
  removed, vehicle landed, Ingenuity as it was, standard pilot and Mars parameters
  (`config/vehicles.json`, `config/pilots.json`, `config/worlds.json`), default terrain (seed 1, 3% sand, rocks from the seed), vehicle back
  on the pad.
* The tests use `tools/terrain.py`, the Python twin of the terrain, as a mission map: their
  paths avoid sand and rocks, like a mission planner.

| Test | What it checks |
|---|---|
| `test_first_flight` | Replica of Ingenuity flight 1: climb to 3 m, hover, land |
| `test_altitude_limit_parameter` | Operators lower `MAX_ALTITUDE`: higher targets are rejected |
| `test_terrain_matches_simulator` | Same seed, same terrain: the C++ simulator agrees with the Python model |
| `test_cruise_follows_terrain` | A 50 m flight over the hills keeps the height above the terrain |
| `test_overfly_rock` | Flying over a tall rock: the rangefinder sees it and the vehicle climbs over it |
| `test_landing_on_rock_tips_over` | Landing on the flank of a rock: tip-over detected |
| `test_geofence_and_low_cruise_refused` | Waypoints outside the geofence and cruises below the minimum height are refused |
| `test_return_home` | Out to a waypoint, then `RETURN_HOME` lands back on the pad |
| `test_emergency_landing_on_low_battery` | Battery below the reserve in flight: autonomous landing, then no takeoff |
| `test_wind_gust_rejection` | Downdrafts: compensated within the thrust margin, survived beyond it |
| `test_crash_detection_and_recovery` | Battery failure in flight: free fall, crash detected, vehicle recovered by reset |
| `test_crosswind_hold` | Strong steady wind: the vehicle leans into the wind and holds its position |
| `test_rangefinder_failure` | Rangefinder lost in flight: blind landing at fixed thrust, no crash |
| `test_dust_storm_blinds_navcam` | A dust storm hides the ground: navigation lost, short search for features, emergency landing, no crash |
| `test_pause_and_resume` | Pausing the world freezes the vehicle and the flight software decisions |
| `test_hot_thin_air` | Hot afternoon air: less thrust margin, more power than in the cold morning |
| `test_noisy_rangefinder` | A noisy rangefinder (10× noise) does not destabilize the hover |
| `test_modified_mars` | Ingenuity+ on a thinner, warmer Mars, nothing told to the flight software: it measures the gravity and the air density, predicts the rotor speed to hover (the simulator agrees within 5%), has less thrust margin, and flies |
| `test_mars_drone_flies` | The Mars drone hovers at the rotor speed of its model, flies out and back, and a landing commanded at cruise speed stops first, then comes down |
| `test_ingenuity_uses_values_from_the_ground` | Ingenuity: the air density loaded from the ground; the heading given from the ground; a heavier Mars than loaded is reported at the takeoff, and the vehicle still flies |
| `test_imu_calibration_on_pad` | On the pad the flight software measures the gyro biases of this power-on |
| `test_navcam_sees_terrain` | Hovering over the pad the camera tracks many features and the estimate is accurate |
| `test_route_flight` | A route of three points at different heights is flown in order and ends hovering on the last point |
| `test_rock_on_the_route_is_hit_when_flying_low` | A tall, narrow placed rock on a route flown at 3 m: the vehicle climbs only once the rock is under it, too late — collision, as the route planner predicts |
| `test_rock_on_the_route_is_cleared_at_the_planned_height` | The same rock at the height the route planner suggests: the vehicle climbs over it |
| `test_camera_search_over_sand` | Over a large sand field the camera is lost: the vehicle goes 1.5 m lower, flies the figure-eight, then lands gently |
| `test_sand_safe_pilot_flies_back` | The Sand-safe pilot over the same sand field: it flies back to textured ground and hovers there (no search, no emergency landing) |
| `test_route_actions_and_photo` | A route with hold, a full turn, a picture (taken at the right point and height) and a landing at the last point |
| `test_martian_night` | From 17:00 to 9:00 in a few seconds: the heaters keep the electronics warm on the battery; with an empty battery the electronics freeze and the vehicle is lost |
| `test_saved_route_sequence` | A route saved as an F´ command sequence (takeoff, route, wind change) is flown by the command sequencer (`CS_RUN`) |
| `test_pilot_profiles` | Fast cruises at about 4 m/s, Cautious at 1 m/s |
| `test_terrain_sand_and_rocks_match_simulator` | More sand, 30 rocks twice as big: the simulator and the Python mission map still agree |
| `test_behavior_rules_low_battery` | The same low battery in flight with the two rules of the behavior editor: land here, or fly home and land there |

### 2.2 The rover (`test_rover_drive.py`)

The fixture `rover`: world resumed, sensors repaired, placed rocks removed, the rover of
`config/vehicles.json` (Curiosity-like), terrain seed 1, reset (a new power-on of the drive software).
The drives stay on the flat ground around the origin; the slopes are rocks placed by the tests.

| Test | What it checks |
|---|---|
| `test_drive_to_point` | 3 m ahead, parked within the tolerance, the estimate agrees with the truth |
| `test_turn_in_place_then_drive` | A point to the left: a turn in place first; then `TURN_TO` back to the east |
| `test_route` | Three points around a square |
| `test_obstacle_stop_and_back_up` | A rock 1 m high: stop 1 m before it, back up |
| `test_slip_stop_on_a_slope` | Loose ground on a slope: the slip measured with the visual odometry stops the drive |
| `test_tilt_stop` | The same slope with a low tilt limit: stop before it is too steep |
| `test_rollover_lost_then_reset` | A roll-over: lost, every drive refused, a reset brings it back |
| `test_battery_reserve` | No drive below the reserve; a drive stops at the reserve |
| `test_visual_odometry_lost` | Without visual odometry for 10 s the drive stops; repaired, it goes on |

### 2.3 Rover and helicopter together (`test_rover_and_helicopter.py`)

| Test | What it checks |
|---|---|
| `test_both_vehicles_start_at_their_places` | The helicopter on its pad, the rover 3 m south, its software knowing it |
| `test_scout_then_drive` | The helicopter flies to a point and takes a picture; while it flies back the rover drives there |
| `test_a_shared_rock` | A rock in both worlds: the rover stops before it, the helicopter flies over it |

### 2.4 The CubeSat (`test_cubesat.py`)

| Test | What it checks |
|---|---|
| `test_detumble_then_sun` | Out of the deployer: detumbled, panels to the Sun, charging |
| `test_nadir_and_picture` | The camera to the nadir within 0.5°, a picture of the point under the CubeSat |
| `test_safety_battery_and_tumble` | No camera pointing below the reserve; a sudden rotation: detumbling, then the Sun |
| `test_eclipse` | The shadow of Mars: no sun sensor, no solar power, the rates held, the battery drains |

### 2.5 Dashboard profiles (no demo needed)

`test/int/test_dashboard_profiles.py`: every channel and command of every profile exists in the F´
dictionary; every vehicle that can be flown has a profile; every key the page uses is in a profile,
every profile has the keys of the parts of the page shown for every vehicle (the orbit view its own),
and the page names no component directly; the functions of the page resolve a
profile with other components into the names the GDS expects (needs `node`).

## 3. Monte Carlo campaigns

From the dashboard (*Monte Carlo campaigns* panel), or directly:

```bash
cd <parent>/MissionTestKit/MissionTestKitProject/build-fprime-automatic-native-ut
./bin/Linux/FlightTestKitBatch --out /tmp/mc --runs 40 --seed 7 --faults 1 --world mars
```

| Option | Meaning |
|---|---|
| `--out DIR` | Output: `run-NNNNN.jsonl` recordings + `summary-*.jsonl` |
| `--runs N` / `--first K` | Number of runs / index of the first one (to split a campaign between processes) |
| `--seed S` | Campaign seed: every scenario is derived from it (reproducible) |
| `--world NAME` | A world of `config/worlds.json` (`mars`) |
| `--faults 0\|1` | Random faults in part of the runs (rangefinder, camera, gust, battery) |
| `--images 0\|1` | Camera pictures in the recordings (default 1) |
| `--worlds FILE`, `--campaign FILE` | Configuration files (default: those in `config/`) |
| `--fsw NAME=VALUE` | Override a flight software parameter (repeatable), e.g. `--fsw NAV_SEARCH_TIME=0` to compare with and without the camera search. Allowed: `GRAVITY`, `MAX_TILT`, `ATT_GAIN`, `RATE_GAIN`, `HVEL_GAIN`, `HVEL_INT_GAIN`, `POS_GAIN`, `MAX_INTEGRAL_SHARE`, `FLAP_MOMENT_ARM`, `NAV_SEARCH_TIME`, `NAV_SEARCH_CLIMB`, `NAV_SEARCH_RADIUS`, `NAV_SEARCH_PERIOD`, `BLIND_LANDING_SPEED`, `BLIND_DESCENT_RATE`, `BLIND_DESCENT_SPEED`, `FLARE_ALTITUDE`, `POSITION_TOLERANCE`, `HSPEED_TOLERANCE` |
| `--sim NAME=VALUE` | Override a simulator world parameter (repeatable): `GRAVITY`, `GAS_CONSTANT`, `SURFACE_PRESSURE`, `TEMP_MEAN`, `TEMP_AMPLITUDE`, `DAY_LENGTH`, `WIND_CHANGE_TIME` |
| `--wind-change T,SPEED,DIR` | Experiment: new wind setting T seconds after the start of the outbound cruise |
| `--dust-probe THRESHOLD` | Camera against the dust: the largest dust opacity with a valid odometry, by height, local time and texture (feature threshold, e.g. 12) |
| `--quiet` | Less console output |

Each run: calibration, takeoff, flight to a random waypoint, return home, landing. The
scenario ranges, the fault probabilities and the mission timing are in
`config/campaign.json`. Outcomes: `SUCCESS`, `EMERGENCY_LANDING`, `LANDED_OFF_TARGET`,
`NO_TAKEOFF`, `CRASH`, `TIMEOUT` (see the [user guide](USER_GUIDE.md#15-monte-carlo-campaigns)).
Any run can be replayed in the dashboard.

## 4. What the tests found

The value of a realistic simulator is that it finds real problems. Problems found by these
tests, and fixed, include: the visual odometry taking the zoom of a climb for a rotation, the
estimator not restarted after a world reset, a touchdown and bounce within one step not seen by
the flight software, takeoff before the end of the gyro calibration, two errors of the rotor *model*, the command
queue overflowing with a long route, a route check that trusted ground that the camera cannot
see, a heading error piling up from flight to flight, and a wind change as a step that
overturned the vehicle in a dense air. The list, with how each was
found, is in the [report](REPORT_IT.md).

The new vehicles brought their own: the drive counter of the rover not restarted at a power-on; the
visual odometry blended at less than full weight let the slip of the wheels pile up (`VO_GAIN` 1); a
CubeSat slew faster than the star tracker can follow, and faster than the detumbling threshold, sent it
back to detumbling in a loop (`MAX_SLEW_RATE`); and during a slew of a few minutes Mars crosses the
field of the star tracker, longer than the first time limit (`STAR_LOST_LIMIT` 300 s).
