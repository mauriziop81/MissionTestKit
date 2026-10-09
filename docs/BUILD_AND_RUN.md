# MissionTestKit – Build and run

*Author: Maurizio Pagano, Italy — mpagano81@gmail.com*

How to set up, build and start MissionTestKit. The tests are in [TESTING](TESTING.md), the
configuration in [CONFIGURATION](CONFIGURATION.md).

## 1. Layout and prerequisites

One repository, **MissionTestKit**, holds the F´ library and the F´ project that deploys it; F´ itself is
next to it:

```
<parent>/
├── fprime/                      F´ (nasa/fprime), with its Python environment .venv
└── MissionTestKit/              this repository
    ├── library.cmake            the F´ library: its modules are in MissionTestKit/
    ├── MissionTestKit/          Ports, Terrain, Vision, Space, Recorder, HeliSim, FlightCtrl, RoverSim,
    │                            DriveCtrl, OrbitSim, AdcsCtrl, Batch
    ├── MissionTestKitProject/   the F´ project: settings.ini, config/ (F´ overrides), MtkDeployment/
    ├── config/ test/ tools/ viz/ docs/
    └── INSTALL.md README.md LICENSE
```

| Prerequisite | Version |
|---|---|
| System | Linux, macOS, or Windows with WSL 2 (Ubuntu) |
| F´ | `nasa/fprime`, branch `devel` (tested at commit `55f597d`) |
| Python | 3.10 or newer, with the F´ tools (`pip install -r fprime/requirements.txt`: `fprime-util`, `fprime-gds`, `fprime-seqgen`, pytest) |
| Build tools | git, CMake, GCC or Clang |
| Browser | Any recent browser (the 3D view needs WebGL) |

`MissionTestKitProject/settings.ini` points to the library (`library_locations: ..`) and to F´
(`framework_path: ../../fprime`). Paths and ports of the scripts are in `config/env.sh` (see
[CONFIGURATION](CONFIGURATION.md)). The step by step installation: [INSTALL](../INSTALL.md).

### The deployment MtkDeployment

`MissionTestKitProject/MtkDeployment/` is the application: the F´ core services (command dispatcher,
events, telemetry, parameters, files, command sequencer, rate groups) and the six components of
MissionTestKit.

| File | Content |
|---|---|
| `Top/instances.fpp` | `flightCtrl` (queued, queue of 64: a whole route arrives at once) and `heliSim`; `driveCtrl` (queue of 64) and `roverSim`; `adcsCtrl` (queue of 16) and `orbitSim` |
| `Top/topology.fpp` | `rateGroup1` (1 Hz) → `flightCtrl.schedIn`, `driveCtrl.schedIn`, `adcsCtrl.schedIn`; `flightCtrl.stepOut` → `heliSim.step`, `driveCtrl.stepOut` → `roverSim.step`, `adcsCtrl.stepOut` → `orbitSim.step`; command, event, telemetry, parameter and time connections |
| `Top/MtkPackets.fppi` | Telemetry packets |

F´ itself is not changed. Two tables of F´ are enlarged by configuration overrides of the project, in
`MissionTestKitProject/config/`: `CommandDispatcherImplCfg.hpp` (800 commands) and `AcConstants.fpp` (12
rate group outputs instead of 10, 40 components with commands instead of 30; everything else as the F´
default).

> **Note (Windows):** some corporate Windows machines refuse to start WSL after a reboot
> (`Wsl/Service/CreateInstance/CreateVm/HCS/ERROR_LOGON_TYPE_NOT_GRANTED`). Restarting the
> services from an elevated PowerShell usually fixes it:
> `wsl --shutdown; Stop-Service WslService -Force; Restart-Service vmcompute -Force; Start-Service WslService`.

## 2. Build

```bash
source <parent>/fprime/.venv/bin/activate
cd <parent>/MissionTestKit/MissionTestKitProject/MtkDeployment
```

**Deployment** (the software of the vehicles, their simulators and the F´ services):

```bash
fprime-util generate        # first time only (or after moving FPP types between modules)
fprime-util build -j 8
```

Binary: `MissionTestKitProject/build-artifacts/Linux/MtkDeployment/bin/MtkDeployment`. Dictionary:
`MissionTestKitProject/build-artifacts/Linux/MtkDeployment/dict/MtkDeploymentTopologyDictionary.json`.

**Monte Carlo runner** (built in the unit-test build cache, where the components expose their
ports):

```bash
fprime-util generate --ut   # first time only
cd ../build-fprime-automatic-native-ut && ninja FlightTestKitBatch
```

Binary: `MissionTestKitProject/build-fprime-automatic-native-ut/bin/Linux/FlightTestKitBatch`.

> If the build complains about a dependency cycle after FPP types were moved between
> modules, delete `build-fprime-automatic-native*` and generate again.

## 3. Start

```bash
bash <parent>/MissionTestKit/viz/start_demo.sh
```

The script:

1. stops leftovers of a previous run (`MtkDeployment`, GDS, dashboard);
2. starts the F´ GDS with the `MtkDeployment` deployment (`fprime-gds -g html`, log in `$FTK_LOG_DIR/gds.log`);
3. sets `FLIGHTTESTKIT_RECORD_DIR` to `recordings/` of the repository (flight recorder);
4. starts the dashboard (`viz/heli_dashboard.py`).

| Page | Address |
|---|---|
| MissionTestKit dashboard | http://localhost:8800 |
| F´ GDS | http://localhost:5000 |

Stop everything with `Ctrl+C`. A restart puts the vehicle back on the pad with the default
parameters (Mars, standard pilot); reload the dashboard page afterwards.

**Other ports or a GDS on another address:** `FTK_DASHBOARD_PORT=8900 FTK_GDS_PORT=5100 bash
viz/start_demo.sh`, or the defaults in `config/env.sh`; for a GDS that already runs elsewhere,
start only the dashboard with `--gds <url>`. All the cases:
[CONFIGURATION §5](CONFIGURATION.md#changing-the-addresses-and-the-ports).

Dashboard options (`python3 viz/heli_dashboard.py --help`):

| Option | Default | Meaning |
|---|---|---|
| `--dictionary` | (required) | `MtkDeploymentTopologyDictionary.json` |
| `--gds` | `http://127.0.0.1:5000` | GDS web server |
| `--port` | `8800` | Dashboard port |
| `--recordings` | `recordings/` of the repository | Flight recordings directory |
| `--batch` | `MissionTestKitProject/build-fprime-automatic-native-ut/bin/Linux/FlightTestKitBatch` | Monte Carlo runner |
| `--test-cwd` | `MissionTestKitProject/` | Working directory of pytest |

## 4. Files produced

| File | Producer | Content |
|---|---|---|
| `recordings/YYYYMMDD-HHMMSS-seedN-NNN.jsonl` | `HeliSim` flight recorder | One file per flight: header, 20 frames/s, events, camera pictures |
| `recordings/fsw_events.jsonl` | Dashboard | Flight software events received from the GDS |
| `recordings/test_runs.json` | Dashboard | Last test run and the recording of each test |
| `recordings/campaigns/` | Dashboard | Monte Carlo campaigns |
| `recordings/terrains.json` | Dashboard | Terrains saved with *💾 Save current* |
| `MissionTestKitProject/build-artifacts/Linux/MtkDeployment/bin/seq/<name>.seq`, `.bin` | Dashboard (`fprime-seqgen`) | Saved routes (command sequences). They live in the working directory of the deployment, because the file name argument of `CS_RUN` is at most 40 characters |
| `$FTK_LOG_DIR/gds.log`, `MissionTestKitProject/logs/fprime-gds-*/` | GDS | GDS and application logs (`MtkDeployment.log` has the asserts) |

## 5. The dashboard server

`viz/heli_dashboard.py` listens on `127.0.0.1` only. Its POST endpoints accept only JSON
requests from a local origin (protection against cross-site requests from other pages open in
the browser), and `/api/command` forwards only `MtkDeployment.flightCtrl.*` and `MtkDeployment.heliSim.*`
commands. Saved routes are run through their own endpoint, which builds the `CS_RUN` command
itself.

Main endpoints, for scripting:

| Endpoint | Method | Content |
|---|---|---|
| `/api/state` | GET | Latest telemetry, events, placed rocks |
| `/api/command` | POST `{command, args}` | Send a command through the GDS |
| `/api/terrain?seed=&sand=&rocks=&rockSize=` | GET | Terrain for the 3D view |
| `/api/worlds`, `/api/pilots` | GET | `config/worlds.json`, `config/pilots.json` |
| `/api/terrains` | GET | Ready-made and saved terrains |
| `/api/terrains/save`, `/api/terrains/delete` | POST `{name, description, terrain}` / `{name}` | Save / delete a terrain |
| `/api/recordings`, `/api/recording?name=` | GET | Flight recordings |
| `/api/sequences`, `/api/sequence?name=` | GET | Saved routes |
| `/api/sequences/save` | POST `{name, points, weather, takeoff}` | Save and compile a route |
| `/api/sequences/run` | POST `{name}` | Run a saved route (`CS_RUN`) |
| `/api/tests/run`, `/api/tests/stop` | POST | Flight tests |
| `/api/campaigns/run` | POST `{runs, seed, faults, world, workers}` | Monte Carlo campaign |

Example: `curl -H 'Content-Type: application/json' -d '{"command":"MtkDeployment.flightCtrl.TAKEOFF","args":[5]}' http://127.0.0.1:8800/api/command`.

## 6. Code conventions

Format the C++ sources with the F´ style:

```bash
clang-format -i --style=file:<parent>/fprime/.clang-format $(find MissionTestKit -name '*.cpp' -o -name '*.hpp')
```

When a command, event, channel or parameter changes: change the `.fpp` model first, then the
implementation, then the component's `docs/sdd.md`, then the telemetry packets in
`MissionTestKitProject/MtkDeployment/Top/MtkPackets.fppi` (every channel must be in a packet or the build fails).

## 7. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `wsl` hangs or refuses to start | `wsl --shutdown`, then restart the services (§1) |
| Dashboard shows "GDS not connected" | The GDS is not running or not on port 5000: `gds.log` |
| Dashboard shows the application not responding | The application stopped: `MissionTestKitProject/logs/fprime-gds-*/MtkDeployment.log` (look for `Assert`); restart the demo |
| Build error "telemetry channel … is neither used nor marked as omitted" | Add the new channel to `MtkDeployment/Top/MtkPackets.fppi` |
| `CS_RUN` fails with `FORMAT_ERROR` | File name longer than 40 characters: use the short `seq/<name>.bin` |
| Scripted POST to the dashboard returns 403 | Send `Content-Type: application/json` (and no foreign `Origin`) |
| Command rejected with an assert at start-up | Command dispatcher table too small: `MissionTestKitProject/config/CommandDispatcherImplCfg.hpp` (800 entries) |
| `PRM_SAVE` fails | The parameter database of the deployment is smaller than the number of parameters (`PRM_SET` works) |
| `fprime-util` cannot find F´ or the library | `MissionTestKitProject/settings.ini`: F´ must be at `../../fprime` (next to the repository) |
| Flight tests time out right after a reset | After a power-on the rotors wait 4.5 s for the IMU calibration |
