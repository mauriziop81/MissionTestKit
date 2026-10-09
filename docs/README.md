# MissionTestKit

**Test bench for the software of space missions, with mission planning**

*Author: **Maurizio Pagano**, Italy — contacts and information: **mpagano81@gmail.com***

MissionTestKit (formerly FlightTestKit: the directories and the F´ modules keep that name) is a test
bench for the software of space vehicles written with [F´ (F Prime)](https://github.com/nasa/fprime),
NASA's flight software framework. Each vehicle is a pair of ordinary F´ components inside the F´ `Ref`
deployment, its software and its simulated world, so they are commanded and watched with the standard
F´ ground system, and the software runs exactly as it would on board:

* **helicopters on Mars**: Ingenuity as it flew, Ingenuity+ and a concept drone (also with other values of
  the air and the gravity: the flight software measures them and adapts);
* **a Curiosity-like rover** that drives and stops by itself in front of the hazards;
* **a 3U CubeSat** in orbit around Mars that points its camera and takes pictures;
* the rover with the helicopter together, and a rover with an AI on board, come next (see the
  [roadmap](FEATURES.md)).

![The MissionTestKit dashboard](img/dashboard.jpg)

## What is inside

| Part | What it does |
|---|---|
| **Flight software** of the helicopters (`FlightCtrl`) | Navigation filter (IMU, laser rangefinder, visual odometry), height / position / attitude control at 50 Hz, flight modes, waypoints and routes, safety logic (refusals, emergency landings, camera search, takeoff abort) |
| **Simulator** of the helicopters (`HeliSim`) | 6-DOF rigid body, coaxial rotors in thin air, ground effect, blade flapping, wind, turbulence, gusts, dust, day/night, battery, procedural terrain with sand and rocks, sensors with noise, delay and faults, a navigation camera that renders the ground and tracks features, flight recorder |
| **Rover** (`DriveCtrl`, `RoverSim`) | Drive software (wheel odometry, gyro, visual odometry, sun sensor; drives to points and routes; stops for obstacles, slip, tilt, battery, navigation lost) and the simulated rover (skid steering, slip on sand and slopes, rocks, roll-over, RTG) |
| **CubeSat** (`AdcsCtrl`, `OrbitSim`) | Attitude software (gyros and star tracker, reaction wheels, detumbling, Sun, nadir and targets on Mars, momentum dumps, safe mode) and the simulated CubeSat (orbit with J2, shadow of Mars, wheels, thrusters, solar panels) |
| **Dashboard** | 3D view, route planning with a camera check and a weather timeline, pilot profiles, worlds, ready-made and saved terrains, faults, replay of every flight with charts and camera pictures, flight tests, Monte Carlo campaigns |
| **Tests** | 123 unit tests, 49 end-to-end tests through the F´ GDS (helicopter, rover, rover with helicopter, CubeSat), Monte Carlo campaigns of hundreds of flights |

## Quick start

```bash
# Once installed and built (see ../INSTALL.md)
bash <parent>/MissionTestKit/viz/start_demo.sh
```

Then open the dashboard at http://localhost:8800 (the F´ GDS is at http://localhost:5000),
click a few points on the terrain and press **▶ Fly the route** in the Flight bar (panel *Flight and mission*).

## Documentation

| Document | For whom | Content |
|---|---|---|
| [USER_GUIDE.md](USER_GUIDE.md) | Operators, testers | Every function of the dashboard and of the GDS, with pictures: flying, routes, weather, saved sequences, terrain, worlds, faults, replays, tests, campaigns |
| [BUILD_AND_RUN.md](BUILD_AND_RUN.md) | Whoever installs it | Layout, prerequisites, build, start, files produced, troubleshooting |
| [CONFIGURATION.md](CONFIGURATION.md) | Testers, developers | Configuration files (worlds, pilots, campaigns, paths) and every F´ parameter with its default |
| [TESTING.md](TESTING.md) | Developers | Unit tests, end-to-end flight tests, Monte Carlo campaigns: how to run them and what each one checks |
| [ARCHITECTURE.md](ARCHITECTURE.md) | Developers | How it works inside: components, ports, flight software, simulator, camera, recorder, dashboard |
| [DATA_FLOWS.md](DATA_FLOWS.md) | Developers | Every data flow: flight software ↔ simulator, telemetry and events to the GDS, how the dashboard reads them, commands, flight recordings, tests, sequences, campaigns, rates |
| [CHANGELOG.md](CHANGELOG.md) | Everyone | What was introduced, by date |
| [FEATURES.md](FEATURES.md) | Everyone | Planned features: new worlds, other vehicle types, materials of the ground, missing sensors and instruments, the Martian day, a rover and the rover with Ingenuity, a CubeSat, a rocket from Mars, the AI Revolution rover |
| [REPORT_IT.md](REPORT_IT.md) | Project | Work report (in Italian): what was built, problems found by the simulator, comparison with other simulators, limits, next steps |
| [`FlightCtrl`](../MissionTestKit/FlightCtrl/docs/sdd.md), [`HeliSim`](../MissionTestKit/HeliSim/docs/sdd.md), [`DriveCtrl`](../MissionTestKit/DriveCtrl/docs/sdd.md), [`RoverSim`](../MissionTestKit/RoverSim/docs/sdd.md), [`AdcsCtrl`](../MissionTestKit/AdcsCtrl/docs/sdd.md), [`OrbitSim`](../MissionTestKit/OrbitSim/docs/sdd.md) | Developers | Software Design Document of each F´ component (requirements and their verification, ports, design, dictionaries). They stay next to their component, as the F´ conventions require |

## Folder layout

```
MissionTestKit/                the repository (F´ next to it: <parent>/fprime)
├── library.cmake              the F´ library
├── MissionTestKit/            its modules
│   ├── FlightCtrl/            flight software of the helicopters (FPP model, C++, unit tests, docs/sdd.md)
│   ├── HeliSim/               simulated helicopters (idem)
│   ├── DriveCtrl/             drive software of the rover (idem)
│   ├── RoverSim/              simulated rover (idem)
│   ├── AdcsCtrl/              attitude software of the CubeSat (idem)
│   ├── OrbitSim/              simulated CubeSat in orbit (idem)
│   ├── Ports/                 the ports HeliStep, RoverStep, SatStep and their types
│   ├── Terrain/ Vision/       procedural terrain, navigation camera (C++)
│   ├── Space/ Recorder/       vectors and quaternions, one line of a recording (headers)
│   └── Batch/                 Monte Carlo runner
├── MissionTestKitProject/     the F´ project: settings.ini, config/ (F´ overrides), MtkDeployment/
├── config/                    vehicles, pilots, worlds, profiles, terrains, campaigns, env.sh
├── test/int/                  end-to-end tests (pytest + F´ Integration Test API)
├── tools/                     terrain.py, the Python twin of the terrain
├── viz/                       dashboard (Python server + three.js page) and start_demo.sh
├── docs/                      this documentation and its pictures (img/)
└── INSTALL.md README.md LICENSE
```

## Use of generative AI

In the spirit of the [F´ AI policy](https://github.com/nasa/fprime/blob/devel/AI_POLICY.md), whose
disclosure rules apply to contributions to F´ itself:

| AI used | Tool | Assistance | Scope | Review |
|---|---|---|---|---|
| Yes | Claude (Anthropic), through Claude Code | Design and writing of code, tests and documents, on the author's requests and decisions | Most of MissionTestKit: the F´ components (FPP models, C++, unit tests), the dashboard, the integration tests, the documents | Every change built and run against its unit and end-to-end tests; the author directs, checks and is accountable for the result |

MissionTestKit is not part of F´ and changes none of its framework: a contribution of any part of it to F´
would follow the F´ process (an issue first, a focused pull request, the "AI Used" and "AI Usage"
sections of its template).

## Contact

Maurizio Pagano, Italy — mpagano81@gmail.com
