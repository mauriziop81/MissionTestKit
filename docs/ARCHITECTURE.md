# MissionTestKit – Architecture

*Author: Maurizio Pagano, Italy — mpagano81@gmail.com*

MissionTestKit is a software-in-the-loop (SIL) environment for the flight software of an
Ingenuity-like helicopter, built entirely out of [F´ (F Prime)](https://github.com/nasa/fprime)
components. The flight software that would run on board and the simulated world it flies in
are two ordinary F´ components connected through an F´ port, inside the F´ `Ref` reference
deployment.

## 1. Big picture

```
            Ground (operator)                          MtkDeployment deployment (one Linux process)
  ┌───────────────────────────────┐       ┌──────────────────────────────────────────────────────┐
  │ F´ GDS (web UI, :5000)        │◄─────►│ CdhCore (commands, events, telemetry, parameters)    │
  │ pytest Integration Test API   │       │ cmdSeq (command sequencer: saved routes)              │
  │ MissionTestKit dashboard :8800 │       │                                                      │
  └───────────────────────────────┘       │  rateGroup1 (1 Hz) ──schedIn──► flightCtrl            │
                ▲                         │                                   │ stepOut (HeliStep)│
                │  flight recordings      │                                   ▼                  │
                └─────────────────────────┴──────────────────────────── heliSim ──► recorder ─────┼──► recordings/*.jsonl
                                          └──────────────────────────────────────────────────────┘
```

* **`MtkDeployment.flightCtrl`** (`FlightCtrl/`): the flight software. It sees only raw sensor
  measurements and produces thrust and torque commands.
* **`MtkDeployment.heliSim`** (`HeliSim/`): the simulated vehicle and world: physics, environment,
  terrain, sensors, flight recorder. On a real vehicle it would be replaced by the sensor and
  motor drivers behind the same port.
* **`HeliStep`** (`Ports/HeliPorts.fpp`): the only link between the two.

Both components declare their commands, events, telemetry channels and parameters in FPP,
so everything is commandable and observable from the standard F´ GDS, scriptable with the F´
Integration Test API, and sequenceable with the F´ command sequencer.

How the data moves between all these parts (port, telemetry, events, commands, recordings,
dashboard, tests, sequences), with diagrams and rates: [DATA_FLOWS](DATA_FLOWS.md).

### 1.1 Other vehicles

The same pattern, a software component and a simulator joined by one port, is repeated for each
kind of vehicle; all of them run in the same deployment at the same time:

| Vehicle | Software (rate group 1) | Port | Simulator | Design |
|---|---|---|---|---|
| Helicopter, drone | `MtkDeployment.flightCtrl` | `HeliStep` | `MtkDeployment.heliSim` | §5, §6 |
| Rover | `MtkDeployment.driveCtrl` | `RoverStep` (`Ports/RoverPorts.fpp`) | `MtkDeployment.roverSim` | [DriveCtrl](../MissionTestKit/DriveCtrl/docs/sdd.md), [RoverSim](../MissionTestKit/RoverSim/docs/sdd.md) |
| CubeSat | `MtkDeployment.adcsCtrl` | `SatStep` (`Ports/SatPorts.fpp`) | `MtkDeployment.orbitSim` | [AdcsCtrl](../MissionTestKit/AdcsCtrl/docs/sdd.md), [OrbitSim](../MissionTestKit/OrbitSim/docs/sdd.md) |

The rover and the helicopter share the procedural terrain (`Terrain/`): for the same seed they drive
and fly over the same ground, which is how the pair rover + Ingenuity works. The CubeSat has its own
world (Mars as a sphere, its orbit, the Sun); its mathematics is in `Space/SpaceMath.hpp`. The
dashboard shows the vehicle in use through its profile (`config/profiles.json`): the page asks for
"the mode" or "the battery", the profile names the channel of the right component.

## 2. Modules

| Directory | F´ module | Content |
|---|---|---|
| `Ports/` | `MissionTestKit_Ports` | `SensorId`, `FlightMode` enums; `HeliState` (raw sensors) and `FswStatus` structs; `HeliStep` port |
| `FlightCtrl/` | `MissionTestKit_FlightCtrl` | Queued component `FlightCtrl` + `StateEstimator` class |
| `HeliSim/` | `MissionTestKit_HeliSim` | Passive component `HeliSim` |
| `Vision/` | `MissionTestKit_Vision` | `NavCamera`: rendering of the ground and visual odometry |
| `Terrain/` | `MissionTestKit_Terrain` | `Terrain`: hills, rocks (generated and placed), texture, sand |
| `DriveCtrl/` | `MissionTestKit_DriveCtrl` | Queued component `DriveCtrl`: the drive software of the rover |
| `RoverSim/` | `MissionTestKit_RoverSim` | Passive component `RoverSim`: the simulated rover |
| `AdcsCtrl/` | `MissionTestKit_AdcsCtrl` | Queued component `AdcsCtrl`: the attitude software of the CubeSat |
| `OrbitSim/` | `MissionTestKit_OrbitSim` | Passive component `OrbitSim`: the simulated CubeSat in orbit |
| `Space/` | – (header only) | `SpaceMath.hpp`: vectors, quaternions, the constants of Mars |
| `Recorder/` | – (header only) | `RecordLine.hpp`: one line of a recording, shared by the simulators |
| `Batch/` | `FlightTestKitBatch` executable | Monte Carlo runner (components linked without the GDS) |
| `config/` | – | `worlds.json`, `pilots.json`, `vehicles.json`, `profiles.json`, `campaign.json`, `env.sh`; F´ configuration overrides of the project: `CommandDispatcherImplCfg.hpp` (800 commands), `AcConstants.fpp` (12 rate group outputs, 40 command components); see [CONFIGURATION](CONFIGURATION.md) |
| `test/int/` | – | End-to-end flight tests |
| `tools/` | – | `terrain.py`: Python twin of the terrain |
| `viz/` | – | Dashboard (Python HTTP server + three.js page), `start_demo.sh` |

The deployment is `MtkDeployment`, in `MissionTestKitProject/` of the repository (see
[BUILD_AND_RUN](BUILD_AND_RUN.md#changes-to-the-ref-deployment)). `flightCtrl` has a queue of 64
messages: a whole route (up to 18 commands) arrives within milliseconds and is dispatched at
the next tick; `driveCtrl` too (routes of up to 32 points), `adcsCtrl` 16. F´ itself is not changed:
the larger tables are configuration overrides of the project, the way F´ provides for it.

## 3. Execution model

* `rateGroup1Comp` (1 Hz) calls `flightCtrl.schedIn`.
* At each tick `FlightCtrl` dispatches the pending commands (queued component: handlers never
  run during the control loop), then runs **50 control steps of 20 ms**. Each step calls
  `stepOut` → `HeliSim.step` synchronously: one second of simulated flight per tick.
* `HeliSim` integrates the physics in 5 ms sub-steps inside each 20 ms step and returns the
  sensor measurements of the end of the step.
* Telemetry is written once per tick (1 Hz in the GDS). The flight recorder stores 20 frames
  per second.
* **Pause**: `SIM_PAUSE` freezes the world; `HeliSim` returns the same sample, and `FlightCtrl`
  detects the repeated `sampleTime` and stops estimating and deciding.
* **Reset**: `SIM_RESET` puts the vehicle back on the pad and restarts the clock; `FlightCtrl`
  sees the clock go backwards and treats it as a power-on.

## 4. The `HeliStep` interface

```
port HeliStep(thrust, torqueRoll, torquePitch, torqueYaw, dt, status: FswStatus) -> HeliState
```

* **Commands** (flight software → vehicle): total rotor thrust [N], body torques [N m].
* **`HeliState`** (vehicle → flight software): only what the onboard sensors measure: gyros
  (bias, drift, noise), accelerometers (specific force), IMU temperature, air density (air
  data: pressure and temperature sensors, 1% error), rangefinder slant range and validity,
  visual odometry (pose, velocity, heading, features, solution counter), sun sensor heading
  (on the ground in daylight, 1°), battery, leg contact switches, crash flag. The true state
  never reaches the flight software.
* **`FswStatus`**: the flight software's estimate (mode, attitude, position, height, biases).
  It does not affect the physics: the recorder stores it, so that true and estimated states
  can be compared in a replay.

## 5. Flight software (`FlightCtrl`)

### 5.1 Modes and commands

`LANDED → CLIMBING → HOVERING ⇄ DESCENDING / CRUISING → LANDING → LANDED`, plus
`EMERGENCY_LANDING` and `CRASHED`.

Commands: `TAKEOFF`, `GOTO_ALTITUDE`, `GOTO_POSITION`, `RETURN_HOME`, `LAND`, and the route
commands `ROUTE_ADD(x, y, height)` (up to 16 points), `ROUTE_CLEAR`, `ROUTE_START`.

**Routes.** `ROUTE_START` flies the points in order: each leg is a cruise at the height of its
destination point (above the terrain); on arrival (position and speed tolerances) the next leg
starts; after the last one the vehicle hovers (`RouteCompleted`). `GOTO_POSITION`,
`RETURN_HOME`, `LAND`, an emergency or `ROUTE_CLEAR` abandon the route. Telemetry:
`RouteLength`, `RouteIndex` (point being flown to, 0 when no route is active).

### 5.2 Safety logic

* **Refusals:** height outside `[min, MAX_ALTITUDE]`, waypoint or route point outside the
  geofence, cruise below `MIN_CRUISE_AGL`, takeoff with low battery or without valid sensors,
  commands during an emergency, position commands without the camera.
* **Emergency landing:** battery below `BATTERY_RESERVE`; rangefinder silent for
  `SENSOR_TIMEOUT`; camera lost and not found again (§5.3).
* **Blind landing** (rangefinder lost): fixed thrust below the hover thrust, at the value that
  gives `BLIND_DESCENT_SPEED` in the air of the moment (performance model, §5.6); the descent is
  slowed by the rotor inflow and the ground effect.
* **Takeoff aborted** if still on the ground after `TAKEOFF_TIMEOUT` (e.g. an air too thin).
* **Pre-flight alignment:** after a power-on the rotors stay idle until the IMU calibration is
  complete (3 × `NAV_CALIBRATION_TIME`).
* **World reset during a flight:** treated as a power-on (mode, filter, targets, home, route
  and integrators cleared).

### 5.3 Camera lost: search, then a gentle landing

Gaps of the visual odometry up to `NAV_TIMEOUT` are bridged by the IMU. Beyond that, above
`NAV_MIN_AGL`, the flight software:

1. **searches**: target height changed by `NAV_SEARCH_CLIMB` (−1.5 m by default: closer to the
   ground the camera resolves smaller details; never below `MIN_CRUISE_AGL`), a figure-eight of size
   `NAV_SEARCH_RADIUS` and period `NAV_SEARCH_PERIOD` flown by dead reckoning, for up to
   `NAV_SEARCH_TIME` (`NavSearchStarted`, telemetry `NavSearching`);
2. if the camera tracks the ground again for `NAV_STABLE_TIME` (2 s) without a break: previous height
   restored, cruise or route resumed (`NavSearchSucceeded`); a search started within
   `SEARCH_BUDGET_RESET` (15 s) of the last one goes on with the time left;
3. otherwise: emergency landing where it is (`NavSearchFailed`), with the final descent at
   `BLIND_LANDING_SPEED` so that the vehicle touches down level.

With `NAV_LOST_ACTION` 1 (the Sand-safe pilot) a **flight back** comes first: the filter keeps the
last point where the camera tracked steadily; the vehicle flies there on the dead reckoning, at
`NAV_RETURN_SPEED`, to `NAV_RETURN_MARGIN` beyond it (that point is at the edge of the poor ground,
where the camera comes and goes), and hovers as soon as the camera tracks without a break for 2 s
(`NavReturnStarted` / `NavReturnSucceeded`, telemetry `NavReturning`). Farther than
`NAV_RETURN_MAX_DISTANCE`, still blind there, or out of time: the search above.

### 5.3b Routes: actions at the points, landing while moving

Each route point carries an action (`ROUTE_POINT_ACTION`): on arrival the vehicle hovers and does
it — hold N seconds, a turn in place (the held heading turns at `LOOK_AROUND_RATE`), a picture
after `PHOTO_SETTLE_TIME` of steady hover, or a landing that ends the route — then flies on
(`RouteActionStarted` / `RouteActionDone`, telemetry `RouteActionNow`). The color camera is a payload
of the simulated vehicle: the flight software asks for a picture with a counter in the status it
sends with each step (`photos`).

A **landing while moving** (`LAND`, battery reserve) aims at the point where the vehicle can stop,
v²/2a ahead with 70% of the largest horizontal acceleration, and holds the height until the
horizontal speed is below 0.4 m/s: coming down while braking touched down sliding sideways, and
aiming at the point where the command found the vehicle made it fly back and swing.

### 5.4 Control loops

* **Height:** height error → vertical speed setpoint → thrust, with gravity feed-forward and
  tilt compensation; never below (1 − `MIN_THRUST_DROP`) of the hover thrust.
* **Horizontal:** position error → velocity setpoint (≤ `CRUISE_SPEED`) → acceleration with a
  wind integral (≤ the largest horizontal acceleration of the performance model) → tilt
  (≤ `MAX_TILT`; `FINAL_APPROACH_TILT` near the ground when landing).
* **Attitude:** PID on the estimated angles and bias-corrected rates; integrators limited to
  a share (`MAX_INTEGRAL_SHARE`) of the control torque at the hover thrust (`CONTROL_TORQUE_ARM` ×
  mass × gravity), so that they hold the rotor flapping in the wind whatever the gravity.

### 5.6 Performance model

Nothing is set per world. On the pad the accelerometers measure the **gravity**; the air data
sensors give the **air density**. With `AUTO_ADAPT` 0, or on a vehicle without air data sensors
(Ingenuity as it was), the `GRAVITY` and `AIR_DENSITY` loaded from the ground are used instead, and
the takeoff warns (`ParameterMismatch`) when the measurement differs by more than 5%. The vehicle
model covers two coaxial rotors and a quadcopter (`ROTOR_COUNT`: four rotors, no coaxial loss). With the vehicle model (mass, rotor radius, thrust
coefficient, coaxial loss, highest rotor speed, blade flapping, control torque — the same
vehicle as the simulator's) the flight software derives, at every step:

| Quantity | From | Used for |
|---|---|---|
| Hover tip speed / rotor speed | T = C_T ρ A (ΩR)² = weight | telemetry `HoverRpm` |
| Thrust margin | (highest / hover tip speed)² | largest acceleration; route check (vertical acceleration over rocks) |
| Induced speed v_i | momentum theory √(W / 2ρA) | blind landing thrust r = 1 / (1 + v / 2v_i) |
| Largest air speed | flapping torque `FLAP_MOMENT_ARM` k T v / ΩR = control torque `CONTROL_TORQUE_ARM` T | telemetry `MaxAirspeed`; route check (wind) |
| Largest horizontal acceleration | min(g tan `MAX_TILT`, g √(margin² − 1)) | horizontal loop |

**Heading on the ground.** The heading has no absolute reference in flight (gyros, camera
motion): its error would pile up from flight to flight. At rest on the ground, in daylight, the
sun sensor gives the absolute heading and the filter aligns on it before the next takeoff. A
vehicle without a sun sensor receives it from the ground (`SET_HEADING`), as Ingenuity did.

### 5.5 Navigation filter (`StateEstimator`)

A fixed-gain, Kalman-like filter in the spirit of Ingenuity's MAVeN:

1. **On the ground:** leveling from the accelerometers and gyro-bias calibration.
2. **Attitude:** integration of the bias-corrected gyros.
3. **Velocity and position:** accelerometers rotated to the world frame minus gravity,
   corrected by the visual odometry; the velocity error also corrects the tilt and, slowly,
   the gyro biases.
4. **Height and vertical speed:** accelerometers corrected by the tilt-compensated
   rangefinder (mounted `RANGEFINDER_HEIGHT` above the landing gear), plus a vertical
   accelerometer bias estimate.
5. **Visual odometry as a relative measurement:** after an interruption its reference is
   re-anchored on the filter and its motion rotated into the filter frame.

All gains are F´ parameters (`NAV_*`).

## 6. Simulator (`HeliSim`)

### 6.1 Physics

* Rigid body with 6 degrees of freedom (Euler equations, semi-implicit integration).
* **Coaxial rotors:** thrust `C_T ρ A (ΩR)²`; momentum and profile power; coaxial thrust loss
  and extra power; motor and servo lags; control torque proportional to the thrust; residual
  yaw torque.
* **Ground effect** (Cheeseman–Bennett), **blade flapping** (H-force `k T v / (ΩR)` at the
  hubs, which also pitches the vehicle), **vertical inflow damping**.
* **Ground contact:** resting, liftoff, touchdown; crash on hard landing, on contact while
  moving sideways (obstacle), on tip-over (slope + tilt > `MAX_SLOPE`). Leg contact switches
  report a touchdown even if the vehicle bounced off within the same step.
* **Quadcopter** (`ROTOR_COUNT` 4): no swashplate; a motor mixer shares the commanded thrust and
  torques among four rotors on arms of `ROTOR_ARM` (front, left, back, right), each with its speed
  limit and its motor lag; roll and pitch from the differences of thrust, yaw from the reaction
  torques (`ROTOR_TORQUE_COEFF`). The thrust and torques applied are those of the rotors, not the
  commanded ones (a saturated rotor costs authority on every axis).
* **Battery** drained by the electrical power, charged by the **solar panel**: sunlight at the top
  of the atmosphere (`SOLAR_FLUX`) × height of the Sun × transmission through the dust (direct
  exp(−τ / sin h) plus 40% of what the dust removes, scattered to the ground) × area × efficiency.
* **Warm box of the electronics:** heat capacity, losses to the air (`THERMAL_CONDUCTANCE`), half
  of the avionics power while the rotors spin, heaters (`HEATER_POWER`) below `HEATER_SETPOINT`
  while the battery has energy; below `ELECTRONICS_MIN_TEMP` the vehicle is lost (`FROZEN`).
* **Accelerated time** (`SIM_WAIT`, on the ground with the rotors stopped): the slow processes of
  the day only (Sun, temperature, charging, heaters, gyro bias walk) in steps of 10 s; hours of
  local time (1/24 of `DAY_LENGTH`).

### 6.2 Environment

* **World:** gravity, gas constant, surface pressure, mean temperature and day/night swing,
  day length; density from the ideal gas law. Presets in `config/worlds.json`.
* **Wind:** steady wind, Gauss–Markov turbulence, commanded vertical gusts.
* **Dust:** opacity reduces the camera contrast; below `BROWNOUT_HEIGHT` the downwash raises a
  brown-out cloud.
* **Sun:** position from the local solar time (shading of the camera pictures, night).

### 6.3 Terrain (`Terrain/` + `tools/terrain.py`)

* Value-noise hills on three octaves, flat landing pad at the origin.
* **Generated rocks**: dome-shaped, drawn from the seed; their number (`TERRAIN_ROCKS`, the
  seed's 10–16 by default, up to 40) and size (`TERRAIN_ROCK_SIZE`) are parameters; the first
  rocks are the same for every number, and they never reach the pad.
* **Placed rocks** (`SIM_PLACE_ROCK`, up to 16): kept across resets and new terrains until
  `SIM_CLEAR_ROCKS`; written in each recording (as `RockPlaced` events at its start) so that
  replays show them.
* **Texture**: patches of rough ground and of smooth sand about 40 m across; `TERRAIN_SAND` is the
  share of the ground covered by sand (threshold on the patch field from its distribution, the same
  table in `Terrain.cpp` and `tools/terrain.py`); the pad area is always textured.

The same parameters give the same terrain in C++ and in Python. The flight tests use the
Python twin as a mission map, and `test_terrain_matches_simulator` checks that they agree.

### 6.4 Sensors

| Sensor | Model |
|---|---|
| Gyros | Turn-on bias, random walk, temperature coefficient (the IMU warms up in flight), noise |
| Accelerometers | Specific force + bias + noise |
| Laser rangefinder | Slant range along the body axis from `SENSOR_HEIGHT`, noise growing with dust, maximum range, faults `NOISY` / `DROPOUT` |
| Navigation camera | §6.5; faults `NOISY` / `DROPOUT` |
| Leg contact switches | Touchdown, also bounced within a step |
| Air data | Air density with 1% error, only with `AIR_DATA_SENSOR` |
| Sun sensor | Absolute heading on the ground, in daylight, through thin dust, only with `SUN_SENSOR` |
| Color camera | A picture each time the `photos` counter of the flight software grows: event `PhotoTaken` and a recording entry at the true pose; the dashboard renders the picture from it (forward, 22° down, 36° of vertical field of view) |
| Latency | `SENSOR_DELAY` buffer on the measurements |

### 6.5 Navigation camera (`Vision/NavCamera`)

1. **Rendering:** 96×96 downward picture, 60° field of view; relief shaded by the sun; albedo
   texture at several scales plus gravel grains and pebbles, with a level of detail by pixel
   footprint (details smaller than two pixels fade out — so from higher up the ground looks
   smoother); dark basalt rocks; smooth sand; dust washes out the contrast; sensor noise;
   automatic gain.
2. **Features:** Shi–Tomasi corners on an 8×8 grid, above the amplified noise.
3. **Tracking:** patch matching around the predicted position, ratio test, sub-pixel refinement.
4. **Motion:** least-squares similarity fit (rotation + zoom + translation), twice with outlier
   rejection; translation converted to meters with the rangefinder height (without the rangefinder,
   with its last value carried on by the zoom of the pictures, until the tracking is lost).
5. **Validity:** at least `NAV_MIN_FEATURES` tracked features.

Measured on the recordings (Mars, daytime), the share of time with a valid odometry is about
0% on ground with a texture below 0.3 (sand), 73–95% between 0.4 and 0.6 at 4–6 m, 0–50%
there at 8–10 m, and 94–99% above 0.6. The route check of the dashboard uses these limits.

### 6.6 Flight recorder

One JSON Lines file per flight in `$FLIGHTTESTKIT_RECORD_DIR`: a header with the session
settings (seed, sand, rocks, world, wind, mass …) and the field names; 20 frames/s with the
true state, the measurements, the flight software estimate, the commands, the environment and
rotor quantities; one line per simulator event; the camera picture with its tracked features
once per second. Only activity is recorded: a vehicle at rest does not write, and changes made
at rest (e.g. placed rocks) go to the next file. Files are written with `Os::File` and lines
formatted with `Fw::stringFormat` in fixed buffers.

## 7. Monte Carlo runner (`Batch/BatchMain.cpp`)

`FlightCtrl` and `HeliSim` linked directly; a small "ground segment" object connects the
command, event, parameter and time ports, with no GDS. Runs are split between processes and
are much faster than real time.

* Scenario drawn from the campaign seed (`config/campaign.json`): terrain, sensor noise, wind,
  turbulence, dust, solar hour, height, waypoint, optional fault; world from
  `config/worlds.json`; flight software overrides with `--fsw NAME=VALUE`; the vehicle with
  `--vehicle NAME` (`config/vehicles.json`, F32 and U8 parameters of both components).
* Mission: calibrate, take off, fly to the waypoint, return home, land.
* Outcomes: `SUCCESS`, `EMERGENCY_LANDING`, `LANDED_OFF_TARGET`, `NO_TAKEOFF`, `CRASH`,
  `TIMEOUT`; one recording per run plus `summary-*.jsonl` with the metrics.

## 8. Dashboard (`viz/`)

`heli_dashboard.py` (Python `http.server`, `127.0.0.1` only):

* polls the GDS REST API for telemetry and events, and keeps the list of placed rocks from the
  `RockPlaced` / `RocksCleared` events;
* serves the terrain (Python twin), the recordings and their camera pictures, the worlds and
  the pilots, the saved routes, the test runner (pytest) and the Monte Carlo campaigns;
* relays commands to the GDS (only to the components of the vehicle profiles, `config/profiles.json`);
* serves the **vehicle profiles**: the page reads every channel and sends every command by meaning
  through the profile of the type of the vehicle (`gvp("battery")`, `cmdName("takeoff")`), so that a
  vehicle with other components only needs its profile;
* keeps the **vehicle** in use (`config/vehicles.json`, `recordings/vehicle.json`) and sends its
  parameters again when the flight software starts again (a new GDS session with telemetry flowing)
  and after the flight tests, one command every 0.1 s (a burst overflows the command dispatcher);
* keeps the Mars values and the pilot profiles saved from the page (`recordings/mars.json`,
  `recordings/pilots.json`, checked against the ranges of `config/pilots.json`), and gives the pilot
  editor the default and the description of each parameter from the F´ dictionary;
* serves the user guide, the architecture, the roadmap and the change log (`docs/`, with the pictures
  of `docs/img/`), rendered by the page;
* saves routes as command sequences: it builds the `.seq` lines (route, takeoff, timed weather
  commands, from typed values — the page never chooses the commands), compiles them with
  `fprime-seqgen` and runs them with `MtkDeployment.cmdSeq.CS_RUN`.

POST requests must be JSON from a local origin (protection against cross-site requests).

`index.html` (three.js, vendored, works offline) draws the 3D scene (a model per vehicle type), the
player and timeline, the charts, the telemetry table, the navigation camera picture, the pictures of
the color camera (the 3D terrain rendered off screen from the true pose of each `PhotoTaken` of the
recording, with only the terrain and the sky visible), the route planner and the test and campaign
lists. The route planner checks every leg twice, as advice only: the **camera check** (ground
texture along the leg, limits measured on the recordings, §6.5) and the **obstacle check** (a
simple simulation of the terrain following of the flight software — vertical speed following the slope
of the ground plus the height error, climb and descent rates and cruise speed of the pilot, vertical
acceleration limited to about 1 m/s² by the thrust margin; checked on real flights over a 5 m rock — tells whether the landing gear or the rotors, up to
0.6 m ahead of the rangefinder, would touch a rock, and the lowest height that clears it). A second window (`?view=3d`) shows only the
3D view and follows the main page through `BroadcastChannel` (player, route and weather);
routes, weather, pilot and minimized panels are kept in `localStorage`.

## 9. Conventions

The code follows the F´ conventions (`AGENTS.md` of the framework):

* **Model first:** commands, events, telemetry and parameters in the `.fpp` files.
* **Documentation:** a `docs/sdd.md` per component, with requirements and their verification.
* **Unit tests** on the autocoded tester bases.
* **Formatting:** `clang-format` with the framework `.clang-format`.
* **`FW_ASSERT`** only for invariants guaranteed by the code, never for ground inputs (which
  are validated and answered with a command error).
* **Flight software:** no dynamic allocation, no standard library containers.
* **Ground tools** (Monte Carlo runner, dashboard) are not flight code.

## 10. Design choices and limits

* **Sensors only through the port:** the flight software must estimate the state, which makes
  the simulator useful to find estimation bugs.
* **Determinism:** every random source is seeded; the same parameters give the same flight.
* **Everything tunable is an F´ parameter or a configuration file.**
* **Known limits:** the camera does not rotate with roll and pitch; the filter is fixed-gain,
  not a full EKF; the flight software does not choose a safe landing site; the models are
  plausible but not validated against flight data; the camera works on small details, so it
  sees less from higher up (on Ingenuity larger features help at height).
