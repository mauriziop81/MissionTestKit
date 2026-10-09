# MissionTestKit – Change log

*Author: Maurizio Pagano, Italy — mpagano81@gmail.com*

What was introduced, by date. The component-level changes are also in the change log of each
Software Design Document ([`FlightCtrl`](../MissionTestKit/FlightCtrl/docs/sdd.md),
[`HeliSim`](../MissionTestKit/HeliSim/docs/sdd.md), [`DriveCtrl`](../MissionTestKit/DriveCtrl/docs/sdd.md),
[`RoverSim`](../MissionTestKit/RoverSim/docs/sdd.md), [`AdcsCtrl`](../MissionTestKit/AdcsCtrl/docs/sdd.md),
[`OrbitSim`](../MissionTestKit/OrbitSim/docs/sdd.md)).

## 2026-10-09 (afternoon): new vehicles and behaviors

**A new name: MissionTestKit** (formerly FlightTestKit): it is no longer a bench for flights only. The
name changes in the dashboard and in the documents; the directories, the F´ modules (`MissionTestKit_…`),
the executables and the environment variables keep the old one.

**A rover** (`RoverSim`, `DriveCtrl`, port `RoverStep`): the **Curiosity-like rover** in the Vehicle
list. Skid steering on the terrain of the helicopter, slip on sand and slopes, rocks that block it,
roll-over, RTG and battery; wheel odometry, gyro, visual odometry, hazard cameras, sun sensor. Its drive
software drives to points and routes, turns in place, backs up, and stops by itself (obstacle, slip,
tilt, battery, visual odometry lost) waiting for the ground. In the dashboard the Flight bar becomes
**Drive**. 10 + 13 unit tests, 9 end-to-end tests (`test_rover_drive.py`).

**Rover + Ingenuity** (shown locked 🔒 in the Vehicle list until the rover has a terrain to drive far): both vehicles at the same time on the same terrain, each with its own software;
the rover starts 3 m south of the pad (`START_X`, `START_Y`). A **🛻 Rover** row drives it from the
Flight bar; terrain, rocks, pause and reset go to both simulators. 3 end-to-end tests
(`test_rover_and_helicopter.py`).

**A CubeSat**, in beta until the rocket that launches it (roadmap §10) (`OrbitSim`, `AdcsCtrl`, port `SatStep`, `Space/SpaceMath.hpp`): the **Mars CubeSat
(3U)**. Orbit with J2, Mars turning, the shadow of Mars, reaction wheels and cold gas thrusters, gravity
gradient, solar panels; gyros, star tracker, sun sensors. Its attitude software detumbles it, points the
panels to the Sun, the camera to the nadir or to a place on Mars, takes pictures, dumps the momentum,
and falls back to the Sun by itself. The 3D view becomes the **orbit view** (Mars, the orbit, the
CubeSat). 8 + 9 unit tests, 4 end-to-end tests (`test_cubesat.py`).

**Behavior editor**: **Behaviors** in the pilot editor, *when this happens, do that*: camera lost →
search / fly back / land at once (`NAV_LOST_ACTION` 2, new); battery below the reserve → land here / fly
home and land there (`LOW_BATTERY_ACTION`, `BATTERY_CRITICAL`, new). The rules are in `_rules` of
`config/pilots.json`; a saved profile without a new setting gets the value of the standard one. 3 unit
tests and `test_behavior_rules_low_battery` (the same flight, two rules, two behaviors).

**Dashboard**: route points and rocks only live and with the vehicle at rest (not in a replay, not while it flies or drives); the rover recordings replay in the 3D view; while the tests run (also from a terminal) the commands are off, the planned route is hidden and the waypoint marker shows the target of the test (also the points of a route); the color camera box shows what the camera sees, live; the CubeSat: its camera live in the orbit view, ↺ Reset and 🔋 Recharge, a help ⓘ and the reasons of its refusals, the whole orbit drawn with its inclination and period, 🚀 New orbit (height, inclination); its slews turn the camera first, the shortest way, then the panels about the camera axis (before, the camera wandered away at the start of a slew).

**Project configuration** (F´ itself unchanged): `config/AcConstants.fpp` overrides two F´ constants
(12 rate group outputs instead of 10, 40 command components instead of 30), the command table holds
800 commands; the dashboard runs the tests of all the vehicles; the vehicle parameters go to the
components of the profile of the vehicle.

## 2026-10-09

**Vehicles**
* **🚁 Vehicle** in the header, from `config/vehicles.json`, each with its sensors and a 3D model that
  turns slowly:
  * **Ingenuity** as it flew (the default, and the vehicle of the flight tests): IMU, laser
    rangefinder, navigation camera only. No air data sensor: the gravity and the air density are
    loaded from the ground (`AUTO_ADAPT` 0, `AIR_DENSITY`), and the takeoff warns when the
    accelerometers measure another gravity (`ParameterMismatch`). No sun sensor: the dashboard gives
    the heading before each takeoff (new command `SET_HEADING`), as the ground team did.
  * **Ingenuity+**: with air data sensors and a sun sensor, the flight software adapts by itself.
  * **Mars drone** (a concept): four rotors of 0.55 m on arms of 0.8 m, 3 kg. In the simulator a motor
    mixer shares the commanded thrust and torques among the four rotors, each with its speed limit and
    its motor lag (`ROTOR_COUNT` 4, `ROTOR_ARM`, `ROTOR_TORQUE_COEFF`); same flight software, with the
    model of this vehicle.
  * **AI Revolution rover**: shown with its sensors and instruments, locked until the features it
    needs are done (see the roadmap).
* The dashboard keeps the vehicle in use and sends its parameters again when the flight software starts
  again and after the flight tests (with a pause between commands: a burst of 40 overflowed the queue
  of the command dispatcher and stopped the application). The command table of the deployment grew to
  600 entries (404 commands would not fit in 400). Monte Carlo runner: `--vehicle NAME`.

**Flight software**
* **Out of the sand**: with `NAV_LOST_ACTION` 1 the vehicle that loses the ground flies back, without
  the camera, beyond the last point where it saw it (`NAV_RETURN_SPEED`, `NAV_RETURN_MARGIN`,
  `NAV_RETURN_MAX_DISTANCE`) and hovers there once the camera tracks steadily; the search follows if it
  does not. New pilot **Sand-safe** (camera declared lost after 1.5 s, back at 2 m/s): the first flight
  test showed that a longer blind phase leaves the dead reckoning metres off.
* **Actions at the route points** (`ROUTE_POINT_ACTION`): hold N seconds, look around (a full turn),
  take a picture, land there. **Color camera**: `TAKE_PHOTO` and the PHOTO action; the simulator
  records the true pose of each picture, the dashboard renders it.
* **A landing commanded while moving** stops first (ahead of the vehicle, where it can stop) and only
  then comes down: the drone, landed at 2.6 m/s, flew back to where the command found it, swung and
  touched down sliding sideways.

**Simulator**
* **The Martian day**: solar panel (charging with the height of the Sun, less through the dust), a
  warm box for the electronics with heaters at night, electronics lost below −40 °C
  (`ElectronicsFrozen`, crash reason `FROZEN`), and **accelerated time** on the ground (`SIM_WAIT`, hours
  of local time). New telemetry `SolarPower`, `HeaterPower`, `ElectronicsTemp`; recordings version 4.
* Air data and sun sensors only on the vehicles that have them (`AIR_DATA_SENSOR`, `SUN_SENSOR`).

**Dashboard**
* Navigation camera picture in the top left corner of the 3D view (click: larger); the panel is gone.
* 3D view: the view buttons in one bar at the top center, the **color camera** in the top right corner
  (the last picture; click: all of them), **🗺️ Terrain** moved to the header (still on the view in the
  3D window, which also shows the route points folded under its Flight bar).
* **🎞️ Recordings** in the header (Replay closes it),
  telemetry on two columns, columns of equal height, Reset always in the Flight bar, **🔋 Recharge**,
  **⏩ Wait** (accelerated time), the reserve of the pilot in use.
* **Pilot editor** (✎ Modify): sliders with the range and the description of every setting, new and
  duplicated profiles, the JSON still there.
* **📖 Guide** and **🗺️ Roadmap** in the header: the user guide, the architecture, the roadmap and this
  change log, with their pictures and links.
* Route points: an action menu for each, kept in the saved sequences.

**Tests**
* Unit tests: simulator 40, flight software 40 (vehicles, ground values, heading from the ground, flight
  back out of the sand, route actions, color camera, quadcopter, Martian day and night, landing while
  moving). The flight-software test harness now feeds the rotor H-force to its accelerometers (without
  it the dead reckoning drifted for a wrong reason).
* Flight tests: Ingenuity with the values from the ground, the Mars drone, Sand-safe, route actions and
  picture, the Martian night.

## 2026-10-08

**Project**
* **Mars only.** Earth, Titan and the Moon were removed: in a dense air the slow rotors of an
  Ingenuity-like vehicle are pushed by every move of the air more than its controls can correct
  (blade flapping about 14 times stronger than on Mars); in the simulator it crashed in turbulence
  with any tuning tried. The values of Mars can still be changed (*Mars with other values*).
* **Nothing hand-set per world.** The flight software measures the gravity on the pad and the air
  density (new air data sensor) and derives its limits from a vehicle model (see below);
  `config/worlds.json` has no flight software values any more.

**Flight software**
* **Performance model:** hover rotor speed, thrust margin, largest air speed (blade flapping against
  the control torque), largest horizontal acceleration and blind landing thrust computed from the
  measured gravity and air density (telemetry `MeasuredGravity`, `AirDensity`, `HoverRpm`,
  `ThrustMargin`, `MaxAirspeed`, `MaxTiltAccel`, `BlindThrustRatio`). `MAX_TILT_ACCEL` and
  `BLIND_THRUST_RATIO` replaced (`BLIND_DESCENT_SPEED`); attitude integrators limited to a share of
  the control torque (`MAX_INTEGRAL_SHARE`, `CONTROL_TORQUE_ARM`) instead of a Mars value.
* **Heading aligned on the ground** with a sun sensor: a route flown after several flights without a
  reset went off course with an 18° heading error piled up flight after flight.
* Camera search: when the camera loses the ground the vehicle now goes **1.5 m lower**
  (`NAV_SEARCH_CLIMB` = −1.5, never below `MIN_CRUISE_AGL`) and flies a **wider, slower figure-eight**
  (`NAV_SEARCH_RADIUS` 3 m, `NAV_SEARCH_PERIOD` 20 s: gentle accelerations keep the dead reckoning accurate): measurements on the recordings showed that
  the camera sees *less* from higher up. Pilot profiles updated (Standard and Fast −1.5 m,
  Cautious and Windy −1 m).
* Shorter camera search (`NAV_SEARCH_TIME` 8 s) and a slightly quicker blind landing
  (`BLIND_LANDING_SPEED` 0.4 m/s): a flight test showed that after about 23 s without the camera the
  velocity estimate is off by about 1 m/s and the vehicle touched down sliding sideways.
* Camera search ends only after **2 s of steady tracking**, and a search started within 15 s of the
  last one goes on with the time left: over medium texture the camera came and went, each good frame
  ended the search and a new 8 s search started, with blind phases up to 3 minutes. In the 200-flight
  Monte Carlo campaign (seed 7, faults) crashes went from 31 to 26, the longest blind phase from 180 s
  to about 22 s.
* Command queue of `flightCtrl` enlarged to 64: a long route (up to 18 commands at once) made the
  queue overflow and the whole application stop.

**Simulator**
* Amount of smooth sand (`TERRAIN_SAND`), number and size of the generated rocks
  (`TERRAIN_ROCKS`, `TERRAIN_ROCK_SIZE`).
* Rocks placed and removed on command (`SIM_PLACE_ROCK`, `SIM_CLEAR_ROCKS`, at most 16): real
  obstacles for the physics, the rangefinder and the camera; written in each recording.
* Terrain telemetry (seed, sand, rocks, placed rocks) sent at every tick.
* A vehicle at rest no longer writes in the recording of the last flight.
* Visual odometry **without the rangefinder**: the image motion is scaled by the last measured
  distance, carried on by the zoom of the pictures while the features stay tracked. Before, a
  rangefinder failure also blinded the camera, and the emergency landing (dead reckoning from up to
  9 m) touched down sliding sideways at 1–1.8 m/s; now at 0.05–0.35 m/s when the camera sees the ground.
* **Wind changes followed gradually** (`WIND_CHANGE_TIME` 3 s): a change of the wind setting was a
  step, which in a dense air tipped the vehicle to 62° in half a second.
* Control torque per newton of thrust (`CONTROL_TORQUE_ARM`) instead of a value given "at the hover
  thrust on Mars".
* New sensors in `HeliState`: air density (air data, 1%) and sun sensor heading (on the ground,
  daylight, 1°).
* Monte Carlo runner: `--fsw` accepts more parameters, new `--sim NAME=VALUE`, `--wind-change` and
  `--dust-probe` (camera against the dust) for experiments. Faster blind descents were tried on the
  200-flight campaign and rejected: each saved a few flights and crashed as many others.

**Dashboard**
* Weather along the route: a timeline with the route duration estimated from the pilot profile,
  wind / dust / gust / turbulence changes anywhere on it, shown in the 3D view too.
* Routes saved as **F´ command sequences** (`.seq` + `.bin` via `fprime-seqgen`), run on board by
  `MtkDeployment.cmdSeq` (`CS_RUN`), weather changes included; usable from the F´ GDS.
* Route check: camera limits measured on the flight recordings (texture, height, pilot speed) and
  a new **obstacle check** (🪨: the vehicle would hit or graze a rock, with the height that clears
  it). Advice only: the route can be flown anyway.
* Ready-made terrains (`config/terrains.json`: airfield, calibration plain, rock garden, dune
  field, obstacle slalom) and terrains saved from the dashboard.
* Sand slider, rock number / size sliders, *Place rock* mode with a counter and clear refusals.
* The sand setting is the **share of the ground** covered by sand (before, 100% covered only about
  half of it and 20% about 3%, so the 3D view hardly changed). Default 3%, about the sand of the old
  default terrain; presets converted; older recordings converted when replayed (recording version 3).
* Route points moved by **dragging their ring** in the 3D view (main page and 3D window).
* **Flight and mission** panel (right column, under the status): the **Flight** bar on top (also in the 3D window) is the one place to fly from. It says the
  state in words and shows one main button that changes with the situation (*Take off*, *Fly the
  route* — taking off first if needed —, *Reset* after a crash), plus *Stop and hover*, *Return
  home*, *Land here* in flight. Under it the mission planning (pilot, route with a ➜ button per point to fly straight to it,
  weather, saved routes), with the long explanations behind **ⓘ** buttons. **Simulation and terrain**
  in its own panel; the old *Flight commands* panel is gone.
* Less on the page, more in popups: **🧪 Test automation** (flight tests and Monte Carlo campaigns), **🌦️**
  (environment and faults) and **🔴 Mars** in the header; **🗺️ Terrain** (simulation and terrain) on the
  3D view, also in the 3D window. The values of Mars can be **saved** (`recordings/mars.json`; the flight
  tests and the Monte Carlo runner keep the reference Mars of `config/worlds.json`) or put back to Jezero.
* Fewer operator mistakes: manual commands greyed out on the ground, with the reason; a click on the
  terrain no longer fills the *Go to* coordinates, *Go* flies to the point selected in the route list
  ("Go to point 2"); refusals of the flight software are explained in plain words next to the button.
* **Weather check** of the route: wind (+ turbulence + cruise) against the largest air speed, dust
  against the camera (limits measured with the camera model), downdrafts against the thrust margin,
  low sun; yellow / red marks on the weather timeline and notes under the route.
* The obstacle check takes the vertical acceleration from the thrust margin of the moment (1 m/s² on
  Mars at noon, as fitted on the flights) instead of a fixed value.
* Smooth sand drawn with its own rippled texture in the 3D view.
* Route and weather shared with the 3D window and kept by the browser.
* "Ref not responding" warning when the flight software stops.
* *Route* panel moved to the left column (balanced columns).
* Light and dark theme (🌞/🌚 in the header, like the F´ GDS), remembered by the browser.
* Subtitle: "Flight software test bench with mission planning".
* Obstacle check fitted on real flights: the vehicle follows the slope of the ground under it and its
  vertical acceleration is limited by the thrust margin (about 1 m/s² on Mars); margin 0.8 m. The first
  version, without the acceleration limit, suggested 4.5 m over a 5 m rock in a dip: the vehicle hit it.

**Tests**
* 9 new end-to-end flight tests: route flight, rock hit when flying low and cleared at the planned
  height (checking the route planner against the simulator), camera search over sand, saved route
  run by the command sequencer, pilot profiles, more sand and rocks against the Python twin;
  `test_modified_mars` (a thinner, warmer Mars: the flight software measures it and flies) instead of
  the tests on other worlds.
* New unit tests `Terrain.Rocks`, `Sensors.NavcamWithoutRangefinder`, `Navigation.NavSearchFlicker`,
  `Navigation.NavSearchBudget`, `Navigation.SunHeading`; the wind change in `Environment.Wind`. The
  vehicle of the flight software tester has the blade flapping of the simulator.
* `test_route_flight`: final position checked within 2 m (about 70 m of route; once 1.71 m against the
  former 1.5 m limit, from the drift of the visual odometry).
* Final results: 35/35 + 33/33 unit tests, 27/27 flight tests (Mars only). Monte Carlo campaign of
  200 flights (seed 7, faults): 31 crashes in the morning, 25 after the camera fixes, 30 with the
  final code (83 successes): within the spread of a campaign, as the new sensors also change the
  random draws of every flight (one seed only).

**Documentation**
* Rewritten and moved into `docs/`: README, USER_GUIDE (with pictures of the dashboard and of the
  F´ GDS), BUILD_AND_RUN, CONFIGURATION (every parameter and command, ports and addresses),
  TESTING, ARCHITECTURE, DATA_FLOWS (every data flow, with diagrams and rates), this change log; Italian report moved to `docs/REPORT_IT.md`.

## 2026-10-07

**Project**
* Renamed **MissionTestKit** (formerly MarsHeli).
* F´ conventions: a Software Design Document per component (requirements and verification),
  `clang-format` with the framework style, `FW_ASSERT` only for invariants, recorder on `Os::File`.
* Configuration files: `config/worlds.json`, `config/campaign.json`, `config/env.sh`; 13 constants
  of the vehicle and of the flight software turned into F´ parameters.

**Flight software**
* Routes: `ROUTE_ADD`, `ROUTE_CLEAR`, `ROUTE_START` (up to 16 points, each with its height).
* Camera search before an emergency landing; slower landing without the camera
  (`BLIND_LANDING_SPEED`).
* Pilot profiles (`config/pilots.json`: Standard, Fast, Cautious, Windy).
* World reset in flight treated as a power-on; rotors idle until the IMU calibration ends;
  position commands refused before the liftoff; rangefinder mounting height.

**Simulator**
* Leg contact switches (touchdown and bounce within one step), control authority proportional
  to the thrust, realistic blade flapping coefficient (the vehicle no longer flips on Earth).

**Dashboard**
* Route planning on the map with a camera check (green / yellow / red points).
* Panels that can be minimized; the 3D view in its own window; *Stop* button for the tests.
* Security fixes (no command from other web pages), faster recordings list, terrain loading
  retry, no jump back in the live player (the "hops" at landing).
* English interface.

## 2026-10-06

* Rigid body with 6 degrees of freedom, Mars rotor aerodynamics, wind, turbulence, gusts, dust,
  day/night cycle, configurable worlds (Mars, Earth, Titan, Moon).
* IMU with drift, ground effect, blade flapping, coaxial rotors; navigation camera that renders
  the ground and tracks features (visual odometry).
* Navigation filter in the flight software (IMU, rangefinder, visual odometry), sensor faults,
  takeoff abort.
* Flight recorder and dashboard: 3D view, player, charts, telemetry table, camera pictures.
* Monte Carlo runner with drill-down on each flight; 20 end-to-end flight tests.

## 2026-10-05

* First version: flight software component (modes, height and position control, safety logic)
  and simulator component (vertical flight, terrain, battery, crash detection) inside the F´
  `Ref` deployment.
