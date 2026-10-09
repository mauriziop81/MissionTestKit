# MissionTestKit – Configuration

*Author: Maurizio Pagano, Italy — mpagano81@gmail.com*

Everything that can be tuned without touching the code is either an **F´ parameter**
(changed from the ground with `<component>.<NAME>_PRM_SET`, from the dashboard or the GDS) or a
**configuration file** in `config/` (edited, no rebuild needed). This document lists both.

## 1. Where things are set

| Where | What | Used by |
|---|---|---|
| F´ parameters of `MtkDeployment.flightCtrl` (§6) | Gains, limits, tolerances, timeouts, navigation filter, camera search | The flight software |
| F´ parameters of `MtkDeployment.heliSim` (§7) | Vehicle, rotors, sensors, world, atmosphere, wind, dust, terrain | The simulator |
| `config/worlds.json` (§2) | Mars: the simulator parameters of its environment | Dashboard, flight tests, Monte Carlo runner |
| `config/profiles.json` (§2c) | The vehicle profiles: by meaning, the telemetry channels and the commands the dashboard uses for each type of vehicle | Dashboard |
| `config/vehicles.json` (§2b) | The vehicles: sensors and model of the vehicle, in the simulator and in the flight software | Dashboard (header **🚁**), flight tests, Monte Carlo runner (`--vehicle`) |
| `config/pilots.json` (§3) | The pilot profiles: flight software tunings, with the allowed range of each setting | Dashboard, flight tests (standard pilot) |
| `config/campaign.json` (§4) | How Monte Carlo runs draw their scenario | Monte Carlo runner |
| `config/terrains.json` (§4b) | Ready-made terrains (seed, sand, rocks, placed rocks) | Dashboard |
| `config/env.sh` (§5) | Paths and ports | `start_demo.sh`, sync scripts |
| `config/CommandDispatcherImplCfg.hpp` | Command table of the deployment enlarged to 600 entries (the two components add many parameter commands; a full table stops the application at its start) | `Ref` build |
| Environment variables `FLIGHTTESTKIT_RECORD_*` (§5) | Flight recorder | Simulator |

What stays in the code: constants that size arrays or fix the timing (camera picture size,
feature grid, history buffer, integration step, control steps per tick, at most 16 route
points and 16 placed rocks), the terrain generator (identical in C++ and Python, checked by
golden values), and the look of Mars in the 3D view.

## 2. Mars — `config/worlds.json`

MissionTestKit flies on Mars: the vehicle and its flight software are designed for it. The file
holds its environment: a label and a description (shown by the dashboard), the simulator
parameters (`sim`) and, if ever needed, flight software parameters (`fsw`, empty). Names are F´
parameter names.

```json
"mars": {
  "label": "Mars",
  "description": "Jezero crater: thin CO2 air (720 Pa, about 1.5% of the air on Earth) and 0.38 g ...",
  "sim": { "GRAVITY": 3.721, "GAS_CONSTANT": 188.9, "SURFACE_PRESSURE": 720.0,
           "TEMP_MEAN": 220.0, "TEMP_AMPLITUDE": 30.0, "DAY_LENGTH": 88775.0,
           "WIND_SPEED": 2.0, "TURBULENCE": 0.5, "DUST_OPACITY": 0.5 },
  "fsw": {}
}
```

Gravity 3.721 m/s², CO₂ at 720 Pa: air density about 0.0173 kg/m³ at 220 K, about 0.0155 at noon
(246 K); about 2400 rpm and 360 W in hover.

**Nothing is set for the flight software here.** Ingenuity+ and the Mars drone measure the gravity
with their accelerometers on the pad and the air density with their air data sensors, and derive
from their vehicle model the hover rotor speed, the thrust margin, the largest air speed, the
largest horizontal acceleration and the blind landing thrust (see [ARCHITECTURE](ARCHITECTURE.md)
§5.6). Ingenuity as it was has no air data sensors: it uses the `GRAVITY` and `AIR_DENSITY`
loaded from the ground (`AUTO_ADAPT` 0), as its team did for each season, and warns at the takeoff
when its accelerometers measure another gravity. The values of Mars can be changed (dashboard:
**🔴 Mars**; flight tests and Monte Carlo: this file or `--sim NAME=VALUE`). In an
air too thin the rotors cannot reach the hover speed (`flightCtrl.HoverRpm` above
`MAX_ROTOR_RPM` 2800): no takeoff.

Earth, Titan and the Moon were removed on 2026-10-08: in a dense air the slow rotors of an
Ingenuity-like vehicle are pushed by every move of the air more than its controls can correct,
and in the simulator it crashed in turbulence with any tuning (the Moon has no air at all).

## 2b. Vehicles — `config/vehicles.json`

One entry per vehicle: label, icon, type (`helicopter`, `multirotor`, `rover`, `rover-helicopter`,
`cubesat`), the F´ component that flies it, a description and its sensors (shown in the **🚁 Vehicle**
popup with a 3D model), and the parameters of each role of its profile (§2c): `sim` for the simulator
(the vehicle of the simulated world: rotors, mass, inertia, battery, which sensors it has) and `fsw`
for its software (its model of the vehicle, `AUTO_ADAPT`); the pair rover + Ingenuity adds `roverSim`
and `roverFsw` (the rover starts at `START_X`, `START_Y`: 3 m south of the pad). Every vehicle sets the same parameters, so that switching always gives the
same vehicle. `groundHeading`: no sun sensor, the dashboard gives the heading (`SET_HEADING`)
before each takeoff. `"available": false`: shown, not selectable (a planned vehicle).

| Vehicle | Rotors | Mass | Air data | Sun sensor | `AUTO_ADAPT` |
|---|---|---|---|---|---|
| `ingenuity` (the default, and the vehicle of the flight tests) | 2 coaxial, 0.605 m | 1.8 kg | no | no | 0 |
| `ingenuity-plus` | 2 coaxial, 0.605 m | 1.8 kg | yes | yes | 1 |
| `mars-drone` (a concept) | 4 on arms of 0.8 m, 0.55 m, 3200 rpm | 3.0 kg | yes | yes | 1 |
| `curiosity` | rover, six wheels | about 900 kg | – | yes | – |
| `rover-ingenuity` | Ingenuity and the rover together | | no | rover only | 0 |
| `cubesat` | 3U CubeSat, three reaction wheels | 4 kg | – | coarse sun sensors | – |
| `ai-revolution` (planned, not selectable) | rover | – | – | – | – |

The dashboard keeps the vehicle in use in `recordings/vehicle.json` and sends its parameters again
whenever the flight software starts again and after the flight tests. The Monte Carlo runner flies
one with `--vehicle NAME`; without it, the defaults of the components (Ingenuity+).

## 2c. Vehicle profiles — `config/profiles.json`

The dashboard reads the telemetry and sends the commands **by meaning** (`mode`, `battery`, `posX`,
`takeoff`, `simReset` …), never by the name of a component. A profile, one per type of vehicle, gives
the F´ components of each role (`fsw`: its flight or drive software, `sim`: its simulator) and maps each
meaning to `role.Channel` or `role.COMMAND`. A vehicle uses the profile whose `types` has its type
(`rotorcraft`: helicopter and multirotor; `rover`; `rover-helicopter`: the roles of the rotorcraft plus
`roverFsw` and `roverSim`, its keys prefixed with `rover`; `cubesat`, with `"view": "orbit"`: the orbit
view instead of the terrain). A meaning missing from a profile is a part of the page that does not
apply to that vehicle (its commands are refused with *Not available for this vehicle*). The dashboard
server reads and commands only the components named by the profiles.

## 3. Pilot profiles — `config/pilots.json`

One entry per profile: label, description and the flight software parameters. Every profile
sets the same parameters, so switching profile always gives the same result. The dashboard
sends them with **Apply**; the flight tests use `standard`. `_ranges` gives the allowed range of
each setting: the pilot editor (**✎ Modify**) shows it on its sliders and the dashboard refuses to
save a value outside it. Profiles changed from the dashboard are kept in `recordings/pilots.json`.

| Parameter | Standard | Fast | Cautious | Windy | Sand-safe |
|---|---|---|---|---|---|
| `CRUISE_SPEED` [m/s] | 2.0 | 4.0 | 1.0 | 1.5 | 2.0 |
| `MAX_TILT` [rad] | 0.5 | 0.6 | 0.3 | 0.55 | 0.5 |
| `POS_GAIN` [1/s] | 0.6 | 0.8 | 0.5 | 0.7 | 0.6 |
| `CLIMB_RATE` [m/s] | 1.5 | 2.5 | 1.0 | 1.5 | 1.5 |
| `DESCENT_RATE` [m/s] | 1.0 | 1.5 | 0.7 | 1.0 | 1.0 |
| `LANDING_SPEED` [m/s] | 0.5 | 0.6 | 0.3 | 0.5 | 0.5 |
| `HVEL_INT_GAIN` [1/s²] | 0.3 | 0.3 | 0.3 | 0.8 | 0.3 |
| `ATT_INT_GAIN` [1/s³] | 6.0 | 6.0 | 6.0 | 10.0 | 6.0 |
| `NAV_SEARCH_TIME` [s] | 8 | 6 | 10 | 8 | 8 |
| `NAV_SEARCH_CLIMB` [m] (negative: lower) | −1.5 | −1.5 | −1 | −1 | −1.5 |
| `BLIND_LANDING_SPEED` [m/s] | 0.4 | 0.4 | 0.3 | 0.4 | 0.4 |
| `BATTERY_RESERVE` [%] | 25 | 25 | 35 | 30 | 25 |
| `NAV_LOST_ACTION` (0 search, 1 fly back, 2 land at once) | 0 | 0 | 0 | 0 | 1 |
| `NAV_TIMEOUT` [s] | 3 | 3 | 3 | 3 | 1.5 |
| `NAV_RETURN_SPEED` [m/s] | 1 | 1 | 1 | 1 | 2 |
| `NAV_RETURN_MARGIN` [m] | 2 | 2 | 2 | 2 | 3 |
| `LOW_BATTERY_ACTION` (0 land here, 1 fly home) | 0 | 0 | 0 | 0 | 0 |
| `BATTERY_CRITICAL` [%] | 12 | 12 | 12 | 12 | 12 |

`_rules` gives the **behaviors** of the pilot editor: for each rule parameter, when it applies and the
meaning of each value (shown as *When… then…* menus). A profile saved before a setting existed gets
the value of the reference `standard` profile for it.

The route time shown by the dashboard uses `CRUISE_SPEED`, `CLIMB_RATE`, `DESCENT_RATE` and
`POS_GAIN` of the profile in use; the route check uses `CRUISE_SPEED`.

## 4. Monte Carlo campaigns — `config/campaign.json`

| Section | Key | Meaning |
|---|---|---|
| `scenario` | `windSpeed`, `windDirection`, `turbulence` | Ranges [min, max] of the wind of each run |
| | `dustStormProbability`, `dustStorm`, `dust` | Chance of a dust storm, its opacity range, the normal opacity range |
| | `solarHour` | Range of the local time at the start |
| | `altitude`, `waypointDistance` | Cruise height and distance of the waypoint |
| `faults` | `rangefinder`, `navcam`, `gust`, `battery` | Probability of each fault in a run (when faults are enabled) |
| | `faultDelay` | When the fault starts after the start of the cruise [s] |
| | `gustAcceleration`, `gustDuration`, `batteryLevel` | Size of the gust, its duration, battery level forced by the battery fault |
| `worldScale` | `<world>`: `windSpeed`, `turbulence`, `dust` | Factors on the drawn values for a world of `worlds.json` (none for Mars) |
| `mission` | `takeoffTick`, `maxTicks`, `homeTolerance` | Takeoff time, time limit of a run, distance from the pad under which a landing is a SUCCESS |

The same campaign seed with the same file always gives the same runs.

## 4b. Terrains — `config/terrains.json`

Ready-made terrains of the dashboard (*Terrain* menu). One entry per terrain:

```json
"slalom": {
  "label": "Obstacle slalom",
  "description": "The default ground without generated rocks, with five tall rocks ...",
  "seed": 1, "sand": 0.03, "rocks": 0, "rockSize": 1.0,
  "placed": [[15, 0, 2.0, 3.0], [24, 7, 2.0, 4.0], [33, -6, 2.5, 4.0]]
}
```

| Key | Meaning | Parameter / command |
|---|---|---|
| `seed` | Terrain seed | `TERRAIN_SEED` |
| `sand` | Share of the ground covered by smooth sand [0..1] | `TERRAIN_SAND` |
| `rocks` | Number of generated rocks (-1: from the seed) | `TERRAIN_ROCKS` |
| `rockSize` | Size factor of the generated rocks [0.2..3] | `TERRAIN_ROCK_SIZE` |
| `placed` | Rocks placed by hand: `[x, y, radius, height]` in meters (at most 16) | `SIM_PLACE_ROCK` |

The terrains saved from the dashboard (*💾 Save current*) are written, with the same format,
in `terrains.json` of the recordings directory (`recordings/` of the repository): the
sync scripts do not touch it. To share a saved terrain, copy its entry into
`config/terrains.json`.

## 5. Paths, ports and the flight recorder

`config/env.sh` (every value can be overridden: `FTK_DASHBOARD_PORT=8900 bash viz/start_demo.sh`):

| Variable | Default | Meaning |
|---|---|---|
| `FTK_LIBRARY` | `~/MissionTestKit` | The repository (the library); F´ goes next to it |
| `FTK_PROJECT` | `$FTK_LIBRARY/MissionTestKitProject` | F´ project with the `MtkDeployment` deployment |
| `FTK_VENV` | `~/fprime/.venv` | Python environment with the F´ tools |
| `FTK_GDS_HOST` / `FTK_GDS_PORT` | `127.0.0.1` / `5000` | F´ GDS web server |
| `FTK_DASHBOARD_PORT` | `8800` | Dashboard |
| `FTK_LOG_DIR` | `/tmp` | GDS log |

### Changing the addresses and the ports

| Case | What to do |
|---|---|
| Port 8800 (dashboard) is busy | `FTK_DASHBOARD_PORT=8900 bash viz/start_demo.sh`, then open http://localhost:8900 |
| Port 5000 (GDS) is busy | `FTK_GDS_PORT=5100 bash viz/start_demo.sh`: the GDS starts on 5100 and the dashboard connects to it |
| Both | `FTK_GDS_PORT=5100 FTK_DASHBOARD_PORT=8900 bash viz/start_demo.sh` |
| Always other values | Change the defaults in `config/env.sh` (synced into WSL with the sources) |
| The GDS (with `Ref`) already runs elsewhere, e.g. `http://10.0.0.5:5000` | Do not use `start_demo.sh` (it starts its own GDS): start only the dashboard and point it there: `python3 viz/heli_dashboard.py --dictionary <RefTopologyDictionary.json of that deployment> --gds http://10.0.0.5:5000 --port 8800` |

Notes:

* `FTK_GDS_HOST` is the address the local GDS listens on (`127.0.0.1`: this computer only).
* The dashboard always listens on `127.0.0.1` (this computer only): its commands reach the
  vehicle, so it is not exposed to the network. From Windows, `localhost:<port>` reaches it
  in WSL.
* The dictionary must be the one of the deployment the GDS runs, otherwise the dashboard
  cannot decode the telemetry.
* The saved routes are written next to the `Ref` binary of the local build: with a remote GDS
  the sequences must be copied to the machine that runs `Ref` (or uplinked from the GDS,
  *Sequences* tab).

Flight recorder (process environment of the simulator; set by `start_demo.sh` and the Monte
Carlo runner):

| Variable | Meaning |
|---|---|
| `FLIGHTTESTKIT_RECORD_DIR` | Directory of the recordings; unset: no recording (unit tests) |
| `FLIGHTTESTKIT_RECORD_NAME` | Forced file name of the next recording (Monte Carlo runner) |
| `FLIGHTTESTKIT_RECORD_IMAGES` | `0`: no camera pictures in the recordings |

## 6. Flight software parameters — `MtkDeployment.flightCtrl`

Set with `MtkDeployment.flightCtrl.<NAME>_PRM_SET <value>`. The definitions are in
[`FlightCtrl.fpp`](../MissionTestKit/FlightCtrl/FlightCtrl.fpp).

| Parameter | Type | Default | Meaning |
|---|---|---|---|
| `MAX_ALTITUDE` | F32 | 24.0 | Maximum allowed height above the terrain [m] (Ingenuity record: 24 m) |
| `CLIMB_RATE` | F32 | 1.5 | Maximum climb rate [m/s] |
| `DESCENT_RATE` | F32 | 1.0 | Maximum descent rate [m/s] |
| `LANDING_SPEED` | F32 | 0.5 | Descent rate during the final landing approach [m/s] |
| `FLARE_ALTITUDE` | F32 | 2.0 | Height below which the final landing approach starts [m] |
| `BATTERY_RESERVE` | F32 | 25.0 | Battery level that triggers an emergency landing [%] |
| `LOW_BATTERY_ACTION` | U8 | 0 | Behavior below the battery reserve in flight: 0 = land here; 1 = fly back home and land there (above BATTERY_CRITICAL only: below it the vehicle lands wherever it is) |
| `BATTERY_CRITICAL` | F32 | 12.0 | Battery level below which the vehicle always lands at once, even on its way home [%] |
| `VEHICLE_MASS` | F32 | 1.8 | Vehicle mass used by the controller [kg] |
| `ALT_GAIN` | F32 | 0.8 | Height loop gain [1/s] |
| `VEL_GAIN` | F32 | 3.0 | Vertical speed loop gain [1/s] |
| `CRUISE_SPEED` | F32 | 2.0 | Horizontal cruise speed [m/s] |
| `POS_GAIN` | F32 | 0.6 | Position loop gain [1/s] |
| `HVEL_GAIN` | F32 | 1.5 | Horizontal speed loop gain [1/s] |
| `GEOFENCE` | F32 | 90.0 | Half size of the square flight area centered on the pad [m] |
| `MIN_CRUISE_AGL` | F32 | 3.0 | Minimum height above the terrain to start a horizontal flight [m] |
| `HVEL_INT_GAIN` | F32 | 0.3 | Integral gain of the horizontal speed loop, compensates the wind [1/s^2] |
| `ATT_GAIN` | F32 | 16.0 | Roll and pitch angle gain [1/s^2] |
| `RATE_GAIN` | F32 | 7.2 | Roll and pitch rate gain [1/s] |
| `YAW_GAIN` | F32 | 4.0 | Heading angle gain [1/s^2] |
| `YAW_RATE_GAIN` | F32 | 4.0 | Heading rate gain [1/s] |
| `VEHICLE_INERTIA_XY` | F32 | 0.035 | Roll and pitch inertia used by the controller [kg m^2] |
| `VEHICLE_INERTIA_Z` | F32 | 0.045 | Yaw inertia used by the controller [kg m^2] |
| `SENSOR_TIMEOUT` | F32 | 0.5 | The rangefinder without valid data for longer than this is declared lost [s] |
| `NAV_TIMEOUT` | F32 | 3.0 | The visual odometry without a valid solution for longer than this is declared lost [s]; shorter gaps are bridged by the navigation filter (IMU dead reckoning) |
| `BLIND_DESCENT_RATE` | F32 | 1.5 | Descent rate of an emergency landing without the camera, down to the flare height [m/s] (the horizontal drift of the dead reckoning grows with time) |
| `BLIND_DESCENT_SPEED` | F32 | 0.9 | Descent speed of a landing without the rangefinder [m/s]: the thrust is fixed below the hover thrust (the descent does not depend on the drifting vertical speed estimate), at the value that gives this speed in the air of the world (rotor inflow damping, see the performance model) |
| `NAV_MIN_AGL` | F32 | 2.0 | Below this height a navigation camera dropout is expected (rotor dust) and tolerated [m] |
| `GRAVITY` | F32 | 3.721 | Surface gravity used until the accelerometers have measured it on the pad [m/s^2] (Mars 3.721). The world does not need to be told: at rest the accelerometers measure its gravity |
| `AIR_DENSITY` | F32 | 0.0173 | Air density loaded from the ground for the performance model [kg/m^3] (Jezero at the mean temperature: 720 Pa, 220 K). Used when AUTO_ADAPT is 0 or the vehicle has no air data sensors |
| `AUTO_ADAPT` | U8 | 1 | 1: the gravity measured on the pad and the air density of the air data sensors set the performance model (the vehicle adapts by itself). 0: the GRAVITY and AIR_DENSITY loaded from the ground are used, as on Ingenuity, whose team updated them for the season; the measured values only raise a warning at the takeoff when they differ (ParameterMismatch) |
| `ROTOR_RADIUS` | F32 | 0.605 | Radius of each rotor [m] |
| `ROTOR_COUNT` | U8 | 2 | Rotors: 2 = coaxial pair (the lower rotor loses COAXIAL_LOSS in the wake of the upper one), 4 = quadcopter |
| `THRUST_COEFF` | F32 | 0.0085 | Thrust coefficient: T = C_T * rho * A * (Omega R)^2, A the total disk area of the two rotors |
| `COAXIAL_LOSS` | F32 | 0.15 | Thrust lost by the lower rotor in the wake of the upper one |
| `MAX_ROTOR_RPM` | F32 | 2800.0 | Highest rotor speed [rpm] |
| `ROTOR_DRAG_COEFF` | F32 | 1.0 | Rotor H-force from blade flapping: horizontal force = k * T * v / (Omega R) |
| `FLAP_MOMENT_ARM` | F32 | 0.3 | Height of the rotor hubs above the center of mass [m] (the H-force there pitches the vehicle) |
| `TAKEOFF_TIMEOUT` | F32 | 8.0 | The takeoff is aborted if the vehicle is still on the ground after this time [s] |
| `ATT_INT_GAIN` | F32 | 6.0 | Integral gain of the attitude controller (removes steady torques: rotor flapping, imbalance) [1/s^3] |
| `NAV_VEL_GAIN` | F32 | 0.15 | Navigation filter: visual odometry velocity correction per solution [0..1] |
| `NAV_POS_GAIN` | F32 | 0.2 | Navigation filter: visual odometry position correction per solution [0..1] |
| `NAV_TILT_GAIN` | F32 | 0.06 | Navigation filter: tilt correction per solution from the velocity error [rad per (m/s / g)] |
| `NAV_BIAS_GAIN` | F32 | 0.001 | Navigation filter: gyro bias correction per solution from the tilt error [1/s] |
| `NAV_HEADING_GAIN` | F32 | 0.1 | Navigation filter: heading correction per solution [0..1] |
| `NAV_HEIGHT_GAIN` | F32 | 0.08 | Navigation filter: rangefinder height correction per control step [0..1] |
| `NAV_CLIMB_GAIN` | F32 | 7.5 | Navigation filter: rangefinder vertical speed correction [1/s^2] |
| `RANGEFINDER_HEIGHT` | F32 | 0.235 | Height of the rangefinder above the bottom of the landing gear [m]: the slant range is measured from there, so the tilt correction applies to the range plus this height |
| `NAV_CALIBRATION_TIME` | F32 | 1.5 | Navigation filter: time constant of the leveling and of the gyro bias calibration on the ground [s]; the takeoff waits 3 time constants (95% convergence) |
| `NAV_ACCEL_BIAS_GAIN` | F32 | 0.5 | Navigation filter: gain of the vertical accelerometer bias estimate from the rangefinder [1/s^3] |
| `MAX_TILT` | F32 | 0.5 | Largest tilt the attitude controller may command [rad] |
| `MIN_THRUST_DROP` | F32 | 0.7 | Largest thrust reduction below the hover thrust, as a fraction of it: with idle rotors there is no attitude control authority (matters at low gravity) |
| `CONTROL_TORQUE_ARM` | F32 | 0.06 | Maximum control torque of the vehicle per newton of thrust [N m/N] (the cyclic tilts the thrust) |
| `MAX_INTEGRAL_SHARE` | F32 | 0.375 | Limit of each attitude integrator, as a share of the control torque at the hover thrust: the integrators hold the steady torques (rotor flapping in the wind grows with the thrust, so does the limit, on any world). 0.375 = 0.15 N m on Mars |
| `FINAL_APPROACH_HEIGHT` | F32 | 1.5 | Height below which a landing is in its final approach: tilt limited to what the wind needs [m] |
| `FINAL_APPROACH_TILT` | F32 | 0.05 | Tilt allowed in the final approach above the one the wind needs [rad] |
| `ALTITUDE_TOLERANCE` | F32 | 0.15 | Height error under which the target height is considered reached [m] |
| `SPEED_TOLERANCE` | F32 | 0.15 | Vertical speed under which the vehicle is considered steady [m/s] |
| `POSITION_TOLERANCE` | F32 | 0.3 | Distance under which a waypoint is considered reached [m] |
| `HSPEED_TOLERANCE` | F32 | 0.2 | Horizontal speed under which the vehicle is considered stopped at a waypoint [m/s] |
| `NAV_SEARCH_TIME` | F32 | 8.0 | Navigation camera lost while flying: time spent searching for ground features before an emergency landing [s] (0: no search, land at once). Without the camera the velocity estimate drifts by about 0.07 m/s every second (accelerometer errors): a long search ends with a landing sliding sideways |
| `NAV_SEARCH_CLIMB` | F32 | -1.5 | Height change during the search [m]: negative = lower, where the camera resolves the small details of the ground (never below MIN_CRUISE_AGL); positive = higher, a wider view |
| `NAV_SEARCH_RADIUS` | F32 | 3.0 | Size of the figure-eight flown during the search (dead reckoning) [m] |
| `NAV_SEARCH_PERIOD` | F32 | 20.0 | Period of the figure-eight flown during the search [s] (slow: gentle accelerations keep the dead reckoning accurate) |
| `BLIND_LANDING_SPEED` | F32 | 0.4 | Final descent rate of a landing without the navigation camera [m/s]: slower, the vehicle touches down level even if it cannot see where it lands; not too slow, the sideways drift grows with time |
| `NAV_LOST_ACTION` | U8 | 0 | Navigation camera lost while flying: 0 = search for ground features where the vehicle is, then land; 1 = first fly back (dead reckoning) to the last point where the camera saw the ground well, and hover there as soon as it sees it again (e.g. out of a sand field); the search follows if it does not; 2 = land at once, where the vehicle is (no search) |
| `NAV_RETURN_SPEED` | F32 | 1.0 | Speed of the flight back to the last point where the camera saw the ground [m/s] (slow: gentle accelerations keep the dead reckoning accurate) |
| `NAV_RETURN_MAX_DISTANCE` | F32 | 20.0 | Farthest flight back without the camera [m]: farther away the dead reckoning is too inaccurate, the vehicle searches where it is instead |
| `NAV_RETURN_MARGIN` | F32 | 2.0 | The flight back goes this far beyond the last point where the camera saw the ground [m]: that point is at the edge of the poor ground, where the camera comes and goes |
| `LOOK_AROUND_RATE` | F32 | 30.0 | Turn rate of the LOOK_AROUND action of a route point [deg/s] |
| `PHOTO_SETTLE_TIME` | F32 | 1.5 | PHOTO action of a route point: steady hover before the picture [s] (no motion blur) |

## 7. Simulator parameters — `MtkDeployment.heliSim`

Set with `MtkDeployment.heliSim.<NAME>_PRM_SET <value>`. Terrain parameters (`TERRAIN_*`) are applied at
the next simulation step, the others immediately (`NOISE_SEED` at the next `SIM_RESET`). The
definitions are in [`HeliSim.fpp`](../MissionTestKit/HeliSim/HeliSim.fpp).

| Parameter | Type | Default | Meaning |
|---|---|---|---|
| `MASS` | F32 | 1.8 | Vehicle mass [kg] (Ingenuity: 1.8 kg) |
| `INERTIA_XY` | F32 | 0.035 | Moment of inertia about the roll and pitch axes [kg m^2] |
| `INERTIA_Z` | F32 | 0.045 | Moment of inertia about the yaw axis [kg m^2] |
| `ROTOR_RADIUS` | F32 | 0.605 | Radius of each of the two coaxial rotors [m] (Ingenuity: 0.605 m) |
| `THRUST_COEFF` | F32 | 0.0085 | Thrust coefficient: T = C_T × rho × A × (Omega R)^2, with A the total disk area |
| `MAX_ROTOR_RPM` | F32 | 2800.0 | Maximum rotor speed [rpm] (Ingenuity: about 2800 rpm) |
| `MOTOR_TIME_CONSTANT` | F32 | 0.05 | Time constant of the rotor speed response [s] |
| `ACTUATOR_TIME_CONSTANT` | F32 | 0.04 | Time constant of the swashplate servos (torque response) [s] |
| `CONTROL_TORQUE_ARM` | F32 | 0.06 | Maximum control torque per newton of thrust [N m/N] (the cyclic tilts the thrust: the torque is proportional to it, on any world). 0.06 = 0.4 N m at the hover thrust on Mars |
| `ROTOR_DRAG_COEFF` | F32 | 1.0 | Rotor H-force from blade flapping: horizontal force = k × T × v / (Omega R), v the air speed in the rotor plane (flap-back angle of the disk about 2 mu (4/3 theta + lambda), i.e. k about 1 for Ingenuity's collective) |
| `FLAP_MOMENT_ARM` | F32 | 0.3 | Height of the rotor hubs above the center of mass [m]: the H-force acting there pitches the vehicle |
| `COAXIAL_LOSS` | F32 | 0.15 | Thrust lost by the lower rotor working in the wake of the upper one (coaxial interference) |
| `COAXIAL_POWER_FACTOR` | F32 | 1.16 | Extra induced power of the coaxial pair over two isolated rotors |
| `YAW_IMBALANCE` | F32 | 0.003 | Residual yaw torque per newton of thrust from the imperfect torque balance of the rotors [N m/N] |
| `ROTOR_COUNT` | U8 | 2 | Rotors: 2 = coaxial helicopter (two rotors on one mast, attitude by the swashplates, Ingenuity); 4 = quadcopter (four rotors on arms, attitude by differential thrust, no swashplate; a motor mixer shares the commanded thrust and torques among the rotors). ROTOR_RADIUS is then the radius of each of the four |
| `ROTOR_ARM` | F32 | 0.75 | Quadcopter: distance of each rotor from the center [m] (roll and pitch torque per newton of difference) |
| `ROTOR_TORQUE_COEFF` | F32 | 0.03 | Quadcopter: reaction torque of a rotor per newton of its thrust [N m/N] (yaw by speeding up one pair) |
| `GROUND_EFFECT` | F32 | 1.0 | Ground effect (1 = Cheeseman-Bennett model, 0 = off): more thrust close to the ground |
| `ROTOR_HEIGHT` | F32 | 0.63 | Height of the rotors above the landing gear [m] (ground effect) |
| `BODY_DRAG_AREA` | F32 | 0.1 | Fuselage drag area Cd × A [m^2] |
| `INDUCED_POWER_FACTOR` | F32 | 1.15 | Induced power factor (1 = ideal momentum theory) |
| `PROFILE_POWER_COEFF` | F32 | 0.00225 | Profile power coefficient sigma × Cd0 / 8 (low Reynolds number blades) |
| `AVIONICS_POWER` | F32 | 20.0 | Avionics power while the rotors spin [W] |
| `BATTERY_CAPACITY` | F32 | 35.0 | Usable battery energy [Wh] (Ingenuity: 6 Li-ion cells, about 35-40 Wh) |
| `SOLAR_PANEL_AREA` | F32 | 0.068 | Solar panel area [m^2] (Ingenuity: about 680 cm^2, on top of the rotors); 0: no panel |
| `SOLAR_PANEL_EFFICIENCY` | F32 | 0.24 | Solar panel efficiency (sunlight to battery) |
| `SOLAR_FLUX` | F32 | 590.0 | Sunlight at the top of the atmosphere [W/m^2] (Mars: about 590; the dust dims it on the way down) |
| `THERMAL_CAPACITY` | F32 | 800.0 | Heat capacity of the warm box of the electronics and of the battery [J/K] (with THERMAL_CONDUCTANCE: without heaters it follows the air in about 7 hours) |
| `THERMAL_CONDUCTANCE` | F32 | 0.03 | Heat lost by the warm box per kelvin of difference with the air [W/K] (the insulation) |
| `HEATER_POWER` | F32 | 4.0 | Power of the heaters, switched on below HEATER_SETPOINT while the battery has energy [W] |
| `HEATER_SETPOINT` | F32 | -15.0 | The heaters keep the electronics above this temperature [degC] |
| `ELECTRONICS_MIN_TEMP` | F32 | -40.0 | Colder than this the electronics and the battery are damaged: the vehicle is lost [degC] |
| `CRASH_SPEED` | F32 | 2.0 | Touchdown speed above which the landing gear fails [m/s] |
| `MAX_SLOPE` | F32 | 15.0 | Steepest slope plus tilt the landing gear tolerates [deg] |
| `MAX_CONTACT_SPEED` | F32 | 1.0 | Horizontal speed above which a ground contact is a collision [m/s] |
| `SENSOR_HEIGHT` | F32 | 0.235 | Height of the navigation camera and of the rangefinder above the bottom of the landing gear [m] |
| `GRAVITY` | F32 | 3.721 | Surface gravity [m/s^2] (Mars 3.721) |
| `GAS_CONSTANT` | F32 | 188.9 | Specific gas constant of the atmosphere [J/(kg K)] (CO2 188.9) |
| `DAY_LENGTH` | F32 | 88775.0 | Length of the solar day [s] (Mars 88775) |
| `TERRAIN_SEED` | U32 | 1 | Seed of the procedural terrain (same seed, same terrain) |
| `TERRAIN_SAND` | F32 | 0.03 | Share of the terrain covered by smooth sand [0..1]: 0 none, 0.03 default (a few patches), 1 all. The navigation camera finds no features on smooth sand |
| `TERRAIN_ROCKS` | I32 | -1 | Number of rocks generated from the seed: -1 as the seed says (10 to 16), otherwise 0 to 40. The first rocks are the same for every number |
| `TERRAIN_ROCK_SIZE` | F32 | 1.0 | Size factor of the generated rocks (radius and height) [0.2..3] |
| `SURFACE_PRESSURE` | F32 | 720.0 | Surface pressure [Pa] (Jezero: about 700-750 Pa; 0 means no atmosphere) |
| `TEMP_MEAN` | F32 | 220.0 | Mean air temperature over a sol [K] |
| `TEMP_AMPLITUDE` | F32 | 30.0 | Amplitude of the day/night temperature cycle [K] (peak at 15:00 local time) |
| `START_SOLAR_HOUR` | F32 | 12.0 | Local solar time at the start of the simulation [h] |
| `WIND_SPEED` | F32 | 2.0 | Mean horizontal wind speed [m/s] |
| `WIND_DIRECTION` | F32 | 60.0 | Direction the wind blows towards, clockwise from north [deg] |
| `WIND_CHANGE_TIME` | F32 | 3.0 | Time constant of a change of the steady wind [s]: a new WIND_SPEED / WIND_DIRECTION is reached gradually, as a real wind changes (gusts are separate, SIM_WIND_GUST) |
| `TURBULENCE` | F32 | 0.5 | Standard deviation of the horizontal turbulence [m/s] (vertical: half) |
| `TURBULENCE_TIME` | F32 | 2.0 | Correlation time of the turbulence [s] |
| `DUST_OPACITY` | F32 | 0.5 | Atmospheric dust optical depth (clear sky 0.3-0.8, dust storm above 3) |
| `BROWNOUT_HEIGHT` | F32 | 1.0 | Below this height the rotor downwash raises dust and blinds the navigation camera [m] |
| `SENSOR_DELAY` | F32 | 0.02 | Latency of all sensor measurements [s] |
| `RANGE_NOISE` | F32 | 0.02 | Rangefinder noise standard deviation [m] (grows with dust) |
| `MAX_RANGE` | F32 | 40.0 | Rangefinder maximum range [m] |
| `AIR_DATA_SENSOR` | U8 | 1 | The vehicle has air data sensors (pressure, temperature) giving the air density: 1 yes, 0 no (Ingenuity had none; config/vehicles.json sets it per vehicle) |
| `SUN_SENSOR` | U8 | 1 | The vehicle has a sun sensor giving the absolute heading on the ground: 1 yes, 0 no (Ingenuity had none; config/vehicles.json sets it per vehicle) |
| `SUN_SENSOR_NOISE` | F32 | 1.0 | Sun sensor: standard deviation of the heading it gives on the ground [deg] |
| `SUN_SENSOR_MAX_DUST` | F32 | 2.0 | Sun sensor: dust opacity above which the sun is too dim for a heading |
| `IMU_NOISE` | F32 | 0.002 | Gyro noise standard deviation per sample [rad/s] |
| `GYRO_BIAS` | F32 | 0.003 | Standard deviation of the gyro bias at power on [rad/s] (0.003 rad/s = 0.17 deg/s) |
| `GYRO_BIAS_WALK` | F32 | 0.00002 | Gyro bias random walk [rad/s/sqrt(s)] |
| `GYRO_TEMP_COEFF` | F32 | 0.00003 | Gyro bias change per kelvin of IMU temperature away from 20 degC [rad/s/K] |
| `ACCEL_NOISE` | F32 | 0.02 | Accelerometer noise standard deviation per sample [m/s^2] |
| `ACCEL_BIAS` | F32 | 0.03 | Standard deviation of the accelerometer bias at power on [m/s^2] |
| `IMU_HEATING` | F32 | 30.0 | The heated avionics keep the IMU this much warmer than the air [K] |
| `NAV_PERIOD` | F32 | 0.1 | Navigation camera frame period [s] (visual odometry rate) |
| `NAVCAM_NOISE` | F32 | 2.0 | Navigation camera sensor noise [gray levels, 0-255] |
| `NAV_MIN_FEATURES` | U32 | 6 | Minimum number of tracked features for a valid visual odometry solution |
| `NAV_FEATURE_THRESHOLD` | F32 | 12.0 | Minimum corner response for a ground feature [gray levels^2 per pixel] |
| `NOISE_SEED` | U32 | 7 | Seed of the sensor noise and turbulence generator (applied at SIM_RESET) |

## 7b. Rover parameters — `MtkDeployment.driveCtrl` and `MtkDeployment.roverSim`

The drive software ([`DriveCtrl.fpp`](../MissionTestKit/DriveCtrl/DriveCtrl.fpp)):

| Parameter | Type | Default | Meaning |
|---|---|---|---|
| `DRIVE_SPEED` | F32 | 0.15 | Driving speed [m/s] |
| `TURN_RATE` | F32 | 6.0 | Turn rate in place [deg/s] |
| `HEADING_GAIN` | F32 | 1.0 | Heading correction: turn rate per radian of heading error [1/s] |
| `TURN_IN_PLACE_ANGLE` | F32 | 20.0 | Heading error beyond which the rover stops and turns in place instead of steering while driving [deg] |
| `POSITION_TOLERANCE` | F32 | 0.2 | Distance from the target at which a drive ends [m] |
| `HEADING_TOLERANCE` | F32 | 1.0 | Heading error at which a turn ends [deg] |
| `TRACK_WIDTH` | F32 | 2.2 | Distance between the left and the right wheels [m] (skid steering) |
| `HAZARD_DISTANCE` | F32 | 1.0 | An obstacle closer than this ahead stops the drive [m] |
| `SLIP_LIMIT` | F32 | 0.6 | Measured slip above this stops the drive (0..1) |
| `TILT_LIMIT` | F32 | 25.0 | Tilt above this stops the drive [deg] |
| `BATTERY_RESERVE` | F32 | 20.0 | Battery reserve: no drive below it, a drive in progress stops [%] |
| `VO_LOST_LIMIT` | F32 | 10.0 | Without visual odometry for longer than this while driving the rover stops [s] |
| `VO_GAIN` | F32 | 1.0 | Weight of the motion measured by the visual odometry against the one of the wheels (0: wheels only, 1: visual odometry only; below 1 a share of the wheel errors, slip included, adds up) |
| `SUN_GAIN` | F32 | 0.5 | Heading correction from the sun sensor at rest [1/s] |
| `BIAS_GAIN` | F32 | 0.2 | Gyro bias learning at rest [1/s] |
| `START_X` | F32 | 0.0 | East position of the rover at the power-on, known by the ground (landing site) [m] |
| `START_Y` | F32 | 0.0 | North position of the rover at the power-on [m] |

The simulated rover ([`RoverSim.fpp`](../MissionTestKit/RoverSim/RoverSim.fpp)):

| Parameter | Type | Default | Meaning |
|---|---|---|---|
| `TRACK_WIDTH` | F32 | 2.2 | Distance between the left and the right wheels [m] (Curiosity: about 2.2 m) |
| `WHEELBASE` | F32 | 2.0 | Length of the rover between the front and the rear wheels [m] |
| `MAX_WHEEL_SPEED` | F32 | 0.15 | Highest wheel speed [m/s] (Curiosity: 0.04 m/s; faster here to keep drives and tests short) |
| `GROUND_CLEARANCE` | F32 | 0.6 | Ground clearance [m]: a rock higher than this under the front (or the rear) blocks the rover |
| `ROLLOVER_TILT` | F32 | 35.0 | Tilt beyond which the rover rolls over [deg] |
| `AVIONICS_POWER` | F32 | 70.0 | Power of the avionics, always on [W] |
| `DRIVE_POWER` | F32 | 150.0 | Power of the wheel motors at the highest speed on flat ground [W]; climbing costs more |
| `RTG_POWER` | F32 | 110.0 | Power of the radioisotope generator, day and night [W] (Curiosity: about 110 W) |
| `BATTERY_CAPACITY` | F32 | 1600.0 | Battery energy [Wh] |
| `START_X` | F32 | 0.0 | East position of the rover at the reset [m] (its landing site; beside the helicopter pad when they travel together) |
| `START_Y` | F32 | 0.0 | North position of the rover at the reset [m] |
| `SLIP_FIRM` | F32 | 0.03 | Slip of the wheels on firm ground (share of their turn lost) |
| `SLIP_SAND` | F32 | 0.3 | Slip of the wheels on sand |
| `SLIP_PER_DEG` | F32 | 0.02 | Extra slip per degree of uphill slope |
| `SINK_SLOPE` | F32 | 12.0 | On sand, uphill steeper than this the wheels dig in: they turn without moving the rover [deg] |
| `GYRO_BIAS` | F32 | 0.0005 | Gyro bias at the power-on (standard deviation) [rad/s] |
| `GYRO_NOISE` | F32 | 0.0005 | Gyro noise per sample [rad/s] |
| `ACCEL_NOISE` | F32 | 0.01 | Accelerometer noise per sample [m/s^2] |
| `ODOMETRY_NOISE` | F32 | 0.01 | Wheel odometry noise, relative to the distance turned |
| `VO_PERIOD` | F32 | 1.0 | Period of the visual odometry solutions [s] |
| `VO_NOISE` | F32 | 0.01 | Visual odometry error per meter driven [m] |
| `VO_MIN_TEXTURE` | F32 | 0.12 | Ground texture below which the visual odometry finds too few features (smooth sand) |
| `HAZCAM_RANGE` | F32 | 4.0 | Range of the hazard cameras [m] |
| `HAZCAM_HALF_FOV` | F32 | 35.0 | Half field of view of the hazard cameras [deg] |
| `HAZARD_ROCK_HEIGHT` | F32 | 0.25 | Rocks lower than this are not hazards (the wheels climb them) [m] |
| `SUN_SENSOR_NOISE` | F32 | 1.0 | Sun sensor: standard deviation of the heading at rest [deg] |
| `NOISE_SEED` | U32 | 11 | Seed of the sensor noise and of the biases |
| `TERRAIN_SEED` | U32 | 1 | Seed of the procedural terrain |
| `TERRAIN_SAND` | F32 | 0.03 | Share of the terrain covered by smooth sand |
| `TERRAIN_ROCKS` | I32 | -1 | Number of generated rocks (negative: the number of the seed) |
| `TERRAIN_ROCK_SIZE` | F32 | 1.0 | Scale of the generated rocks |
| `GRAVITY` | F32 | 3.721 | Surface gravity [m/s^2] |
| `START_SOLAR_HOUR` | F32 | 12.0 | Local solar time at the start [h] |
| `DAY_LENGTH` | F32 | 88775.0 | Length of the day [s] (Mars: 88775) |
| `DUST_OPACITY` | F32 | 0.5 | Dust opacity: above 2 the sun is too dim for the sun sensor |

## 7c. CubeSat parameters — `MtkDeployment.adcsCtrl` and `MtkDeployment.orbitSim`

The attitude software ([`AdcsCtrl.fpp`](../MissionTestKit/AdcsCtrl/AdcsCtrl.fpp)):

| Parameter | Type | Default | Meaning |
|---|---|---|---|
| `BANDWIDTH` | F32 | 0.15 | Bandwidth of the attitude control [rad/s] |
| `DAMPING` | F32 | 0.9 | Damping of the attitude control |
| `MAX_SLEW_RATE` | F32 | 0.8 | Highest rate of a slew [deg/s] (the attitude error is limited so that the control never asks more: below DETUMBLE_START_RATE, and slow enough for the star tracker to find the stars again soon) |
| `DETUMBLE_GAIN` | F32 | 0.02 | Detumbling: torque per rate [N m per rad/s] |
| `DETUMBLE_DONE_RATE` | F32 | 0.2 | Rate below which the detumbling is over (held for 10 s) [deg/s] |
| `DETUMBLE_START_RATE` | F32 | 3.0 | Rate above which the software detumbles by itself [deg/s] |
| `INERTIA_X` | F32 | 0.035 | Moment of inertia about X known by the software [kg m^2] |
| `INERTIA_Y` | F32 | 0.035 | Moment of inertia about Y [kg m^2] |
| `INERTIA_Z` | F32 | 0.008 | Moment of inertia about Z [kg m^2] |
| `WHEEL_MAX_TORQUE` | F32 | 0.002 | Highest torque of a reaction wheel [N m] |
| `WHEEL_MAX_MOMENTUM` | F32 | 0.01 | Highest momentum of a reaction wheel [N m s] |
| `DUMP_START` | F32 | 0.8 | A dump starts by itself above this share of the highest wheel momentum |
| `DUMP_STOP` | F32 | 0.1 | A dump ends below this share |
| `THRUSTER_TORQUE` | F32 | 0.001 | Torque of the thrusters for the dumps [N m] |
| `STAR_GAIN` | F32 | 0.2 | Correction of the attitude by each star tracker solution (share) |
| `BIAS_GAIN` | F32 | 0.05 | Correction of the gyro bias by the star tracker [1/s] |
| `BATTERY_RESERVE` | F32 | 30.0 | Battery reserve: below it the software goes to the safe mode (Sun) [%] |
| `STAR_LOST_LIMIT` | F32 | 300.0 | Without star tracker for longer than this while pointing the camera: safe mode [s] (a slew lasts a few minutes and Mars may cross the field of the star tracker meanwhile: the gyros keep the attitude) |
| `IMAGE_POINTING_LIMIT` | F32 | 1.0 | A picture needs the camera within this angle of its target [deg] |

The simulated CubeSat ([`OrbitSim.fpp`](../MissionTestKit/OrbitSim/OrbitSim.fpp)):

| Parameter | Type | Default | Meaning |
|---|---|---|---|
| `ORBIT_ALTITUDE` | F32 | 400.0 | Height of the circular orbit at the start [km] |
| `INCLINATION` | F32 | 93.0 | Inclination of the orbit [deg] (93: a polar orbit, over the whole planet) |
| `ASCENDING_NODE` | F32 | 0.0 | Longitude of the ascending node from the direction of the Sun [deg] (0: the Sun lies in the orbit plane, the orbit crosses the shadow of Mars each revolution; 90: a dawn-dusk orbit, always in sunlight) |
| `START_ANOMALY` | F32 | 0.0 | Position along the orbit at the start [deg from the ascending node] |
| `TIME_WARP` | F32 | 1.0 | The orbit runs this many times faster than real time (the attitude stays real time) |
| `INERTIA_X` | F32 | 0.035 | Moment of inertia about the body axis X [kg m^2] |
| `INERTIA_Y` | F32 | 0.035 | Moment of inertia about the body axis Y [kg m^2] |
| `INERTIA_Z` | F32 | 0.008 | Moment of inertia about the body axis Z (the long axis) [kg m^2] |
| `WHEEL_MAX_TORQUE` | F32 | 0.002 | Highest torque of a reaction wheel [N m] |
| `WHEEL_MAX_MOMENTUM` | F32 | 0.01 | Highest angular momentum of a reaction wheel [N m s] (above it the wheel is saturated) |
| `THRUSTER_TORQUE` | F32 | 0.001 | Highest torque of the cold gas thrusters [N m] |
| `PROPELLANT_PER_IMPULSE` | F32 | 20.0 | Propellant used per unit of angular impulse [% per N m s] |
| `DISTURBANCE_TORQUE` | F32 | 0.000002 | Solar pressure torque in sunlight, about the body axis Y [N m] |
| `START_RATE` | F32 | 4.0 | Rotation at the deployment and after a reset [deg/s] |
| `SOLAR_PANEL_AREA` | F32 | 0.09 | Area of the solar panels (deployed, facing +X) [m^2] |
| `SOLAR_EFFICIENCY` | F32 | 0.28 | Efficiency of the solar cells |
| `SOLAR_FLUX` | F32 | 590.0 | Sunlight at Mars [W/m^2] |
| `AVIONICS_POWER` | F32 | 4.0 | Power of the avionics, always on [W] |
| `WHEEL_POWER` | F32 | 2.0 | Power of the wheels at the highest torque [W] |
| `BATTERY_CAPACITY` | F32 | 40.0 | Battery energy [Wh] |
| `GYRO_BIAS` | F32 | 0.02 | Gyro bias at the power-on (standard deviation) [deg/s] |
| `GYRO_NOISE` | F32 | 0.005 | Gyro noise per sample [deg/s] |
| `STAR_NOISE` | F32 | 0.01 | Star tracker noise [deg] |
| `STAR_SUN_EXCLUSION` | F32 | 35.0 | No star tracker solution with the Sun closer than this to its boresight [deg] |
| `STAR_MAX_RATE` | F32 | 1.0 | No star tracker solution above this rate [deg/s] |
| `SUN_SENSOR_NOISE` | F32 | 1.0 | Sun sensor noise [deg] |
| `EPHEMERIS_NOISE` | F32 | 50.0 | Error of the orbit known from the ground [m] |
| `NOISE_SEED` | U32 | 7 | Seed of the sensor noise and of the biases |

## 8. Commands

| Command | Arguments | Effect |
|---|---|---|
| `MtkDeployment.flightCtrl.TAKEOFF` | height [m] | Take off and climb to the height above the terrain |
| `MtkDeployment.flightCtrl.GOTO_ALTITUDE` | height [m] | Change the target height in flight |
| `MtkDeployment.flightCtrl.GOTO_POSITION` | x, y [m] | Fly to a position keeping the height above the terrain |
| `MtkDeployment.flightCtrl.RETURN_HOME` | | Fly back to the takeoff point and land |
| `MtkDeployment.flightCtrl.LAND` | | Land where the vehicle is |
| `MtkDeployment.flightCtrl.ROUTE_ADD` | x, y, height [m] | Append a point to the route (at most 16) |
| `MtkDeployment.flightCtrl.ROUTE_CLEAR` | | Delete the route (in flight: hover where the vehicle is) |
| `MtkDeployment.flightCtrl.ROUTE_START` | | Fly the route (vehicle in the air, camera valid) |
| `MtkDeployment.heliSim.SIM_RESET` | | Vehicle back on the pad, full battery, clock restarted (a new power-on) |
| `MtkDeployment.heliSim.SIM_PAUSE` / `SIM_RESUME` | | Freeze / resume the simulated world |
| `MtkDeployment.heliSim.SIM_SET_BATTERY` | level [%] | Force the battery level |
| `MtkDeployment.heliSim.SIM_WIND_GUST` | acceleration [m/s²], duration [s] | Vertical gust |
| `MtkDeployment.heliSim.SIM_SENSOR_FAULT` | `RANGEFINDER` / `NAVCAM`, `NOMINAL` / `NOISY` / `DROPOUT` | Inject a sensor fault |
| `MtkDeployment.heliSim.SIM_SET_POSITION` | x, y [m] | Move the vehicle (test setup) |
| `MtkDeployment.heliSim.SIM_PLACE_ROCK` | x, y, radius, height [m] | Place a rock (at most 16; radius 0.3–10 m, height 0.1–8 m, not under the vehicle) |
| `MtkDeployment.heliSim.SIM_CLEAR_ROCKS` | | Remove the placed rocks |
| `MtkDeployment.cmdSeq.CS_RUN` | file, `BLOCK` / `NO_BLOCK` | Run a command sequence, e.g. a saved route `seq/<name>.bin` |
| `MtkDeployment.driveCtrl.DRIVE_TO` | x, y [m] | The rover drives to a point (turning in place first if needed) |
| `MtkDeployment.driveCtrl.TURN_TO` | heading [deg] | Turn in place |
| `MtkDeployment.driveCtrl.BACK_UP` | distance [m], 0.1–10 | Drive straight backwards |
| `MtkDeployment.driveCtrl.STOP` | | Stop and park |
| `MtkDeployment.driveCtrl.ROUTE_ADD` / `ROUTE_CLEAR` / `ROUTE_START` | x, y [m] / – / – | The route of the rover (at most 32 points) |
| `MtkDeployment.driveCtrl.SET_HEADING` | heading [deg] | The heading given by the ground |
| `MtkDeployment.roverSim.SIM_RESET` / `SIM_PAUSE` / `SIM_RESUME` / `SIM_SET_BATTERY` | | As for the helicopter (the rover back at `START_X`, `START_Y`) |
| `MtkDeployment.roverSim.SIM_SENSOR_FAULT` | `VISUAL_ODOMETRY` / `HAZCAM`, failed | Fail or repair a sensor of the rover |
| `MtkDeployment.roverSim.SIM_PLACE_ROCK` / `SIM_CLEAR_ROCKS` | as for the helicopter | Rocks in the world of the rover |
| `MtkDeployment.adcsCtrl.SET_MODE` | `DETUMBLE` / `SUN_SAFE` / `NADIR` / `TARGET` | Attitude mode of the CubeSat |
| `MtkDeployment.adcsCtrl.POINT_TARGET` | latitude, east longitude [deg] | The camera to a point of Mars (mode TARGET) |
| `MtkDeployment.adcsCtrl.TAKE_IMAGE` | | A picture (the camera on its target) |
| `MtkDeployment.adcsCtrl.DUMP_MOMENTUM` | | Unload the wheels with the thrusters |
| `MtkDeployment.orbitSim.SIM_RESET` / `SIM_PAUSE` / `SIM_RESUME` / `SIM_SET_BATTERY` | | The start of the orbit, out of the deployer |
| `MtkDeployment.orbitSim.SIM_SENSOR_FAULT` | `STAR_TRACKER` / `SUN_SENSOR`, failed | Fail or repair a sensor of the CubeSat |
| `MtkDeployment.orbitSim.SIM_TUMBLE` | rate [deg/s], 0–30 | A sudden rotation |
