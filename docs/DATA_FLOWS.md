# MissionTestKit – Data flows

*Author: Maurizio Pagano, Italy — mpagano81@gmail.com*

Where every piece of data comes from, where it goes, how often, and in which format: inside the
`Ref` deployment, between the deployment and the ground (F´ GDS), between the GDS and the
MissionTestKit dashboard, and in the files that the components and the tools write. The components
themselves are described in [ARCHITECTURE](ARCHITECTURE.md).

## 1. Overview

```mermaid
flowchart LR
  subgraph Ref["MtkDeployment deployment (one Linux process)"]
    FSW["flightCtrl<br/>flight software"] -- "HeliStep port<br/>50 × per tick" --> SIM["heliSim<br/>simulator"]
    FSW -- "telemetry, events" --> CDH["CdhCore<br/>tlmSend · events · cmdDisp"]
    SIM -- "telemetry, events" --> CDH
    CDH -- "commands" --> FSW
    CDH -- "commands" --> SIM
    SEQ["cmdSeq<br/>command sequencer"] -- "commands" --> CDH
    SIM -- "flight recorder<br/>20 frames/s" --> REC[("recordings/*.jsonl")]
  end
  CDH <-- "TCP :50000<br/>F´ framed packets" --> GDS["F´ GDS<br/>web :5000 · REST · test API"]
  GDS <-- "REST (HTTP)<br/>poll every 0.3 s" --> DASH["Dashboard server<br/>heli_dashboard.py :8800"]
  REC --> DASH
  DASH <-- "HTTP JSON<br/>poll 0.35–5 s" --> PAGE["Dashboard page<br/>index.html (browser)"]
  PAGE <-- "BroadcastChannel" --> WIN["3D window<br/>?view=3d"]
  GDS <-- "test API" --> TESTS["pytest flight tests"]
  BATCH["FlightTestKitBatch<br/>(no GDS)"] --> MC[("campaigns/*.jsonl")]
  MC --> DASH
```

## 2. Inside the deployment: flight software ↔ simulator

The only link between the flight software and the simulated world is the `MissionTestKit.HeliStep` port
(`Ports/HeliPorts.fpp`), called synchronously by `flightCtrl`:

| Direction | Content | Rate |
|---|---|---|
| `flightCtrl` → `heliSim` | Thrust [N], roll / pitch / yaw torques [N m], step `dt`, and `FswStatus` (the flight software's own estimate: mode, attitude, position, height, gyro biases) | 50 Hz (50 steps of 20 ms per 1 Hz tick) |
| `heliSim` → `flightCtrl` | `HeliState`: only what the onboard sensors measure (gyros, accelerometers, IMU temperature, air density of the air data, rangefinder slant range and validity, visual odometry pose / velocity / heading / features / solution counter, sun sensor heading on the ground, battery, leg contact switches, crash flag) | Same call (return value) |

* The **true state** of the vehicle never crosses the port: the flight software must estimate it.
* `FswStatus` has no effect on the physics: the simulator only stores it in the flight recording,
  so that the replay can compare the true and the estimated state.
* `rateGroup1` (1 Hz) calls `flightCtrl.schedIn`; at each tick `flightCtrl` first dispatches the
  commands waiting in its queue (64 messages), then runs the 50 control steps.

## 3. Telemetry and events: from the components to the GDS

```mermaid
sequenceDiagram
  participant C as flightCtrl / heliSim
  participant T as CdhCore.tlmSend (TlmPacketizer)
  participant E as CdhCore events
  participant G as F´ GDS
  C->>T: tlmWrite_<Channel>(value) — at every tick
  T->>G: packets of RefPackets.fppi (MissionTestKit*, id 50–54) — 1 Hz, TCP :50000
  C->>E: log_<SEVERITY>_<Event>(args) — when it happens
  E->>G: event packet — at once
  G->>G: decode with RefTopologyDictionary.json (ids → names, types, units)
```

* **Channels** are written by the components once per tick (`writeTelemetry()`); the packetizer
  groups them into the packets declared in `MissionTestKitProject/MtkDeployment/Top/MtkPackets.fppi` and sends them at
  1 Hz. Every channel must be in a packet (or the build fails).
* The terrain channels (`TerrainSeed`, `TerrainSand`, `TerrainRocks`, `TerrainRockSize`,
  `PlacedRocks`) are written at every tick, so that a ground system that connects later still
  knows which terrain is simulated.
* **Events** are sent at once (they carry their own time), with a severity: `ACTIVITY_LO`,
  `ACTIVITY_HI`, `WARNING_LO`, `WARNING_HI`, `FATAL`, `COMMAND`.
* The GDS decodes everything with the topology dictionary and keeps a **history** per session:
  this is what its web pages, its REST interface and the test API read.
* Times: telemetry and events carry the F´ time of the deployment (seconds since the epoch).

## 4. How the dashboard reads telemetry and events

The dashboard does **not** decode F´ packets itself: it reads the GDS's REST interface, which already
did the decoding.

```mermaid
sequenceDiagram
  participant G as F´ GDS (:5000)
  participant S as heli_dashboard.py (GdsLink)
  participant P as Browser page
  loop every 0.3 s
    S->>G: GET /session (once), GET /channels?session=…, GET /events?session=…
    G-->>S: new channel values and events since the last request
    S->>S: latest value per channel {val, t}; last 200 events; placed rocks
  end
  loop every 0.4 s
    P->>S: GET /api/state
    S-->>P: {connected, values, events (last 60), placedRocks}
  end
  P->>P: gv("heliSim.Agl") → gauges, 3D view (live), route status, warnings
```

Step by step:

1. **`GdsLink`** (in `heli_dashboard.py`) loads the topology dictionary to map channel and event ids
   to names and severities.
2. A background thread asks the GDS, every 0.3 s, for the channel and event **history since the
   last request** of its session.
3. It keeps only the `MtkDeployment.flightCtrl.*` and `MtkDeployment.heliSim.*` channels, as a dictionary
   `"heliSim.Agl" → {val, t}` (latest value and its F´ time), and the events of the two components
   (plus the command errors `OpCodeError` of the dispatcher), in a list of the last 200.
4. The flight software events are also appended to `recordings/fsw_events.jsonl`, so that a replay
   can show them next to the simulator events of the recording.
5. From the `RockPlaced` / `RocksCleared` events it keeps the list of the **placed rocks** (the
   simulator has no channel for an array); a `PlacedRocks` value of 0 newer than the last
   `RockPlaced` clears it (simulator restarted).
6. The page asks `/api/state` every 0.4 s. Its helper `gv("heliSim.Agl")` returns the latest value;
   the gauges, the 3D view (when live), the route status and the warnings use it.
7. **Link status:** `connected` is false when the GDS does not answer; when the newest channel time
   does not advance for 5 s the page shows "Ref not responding" (the application stopped).

The live 3D view is smoother than 1 Hz because, while a flight is recorded, the page follows the
**flight recording** (20 frames/s) about 1 s behind, instead of the telemetry (§6).

## 5. Commands: from the dashboard to the components

```mermaid
sequenceDiagram
  participant P as Browser page
  participant S as heli_dashboard.py
  participant G as F´ GDS
  participant D as CdhCore.cmdDisp
  participant C as flightCtrl / heliSim
  P->>S: POST /api/command {command, args} (JSON, same origin)
  S->>S: only MtkDeployment.flightCtrl.* / MtkDeployment.heliSim.*; refused while the flight tests run
  S->>G: PUT /commands/<name> {arguments}
  G-->>S: sent (or format error)
  S-->>P: {ok, message} → button outline, toast
  G->>D: command packet (TCP :50000)
  D->>C: dispatch (queued: flightCtrl, at the next tick)
  C-->>D: command response OK / VALIDATION_ERROR / EXECUTION_ERROR
  D-->>G: OpCodeCompleted / OpCodeError event
```

* **"Sent" is not "accepted"**: the answer of `/api/command` says that the GDS sent the command; the
  component may still refuse it (an `OpCodeError` event, and usually an explanation event such as
  `CommandRefused`). Where it matters the page waits for the telemetry: *Fly the route* starts its
  weather changes only once `RouteIndex` shows the route flown.
* Parameters are commands too: `<component>.<NAME>_PRM_SET <value>` (pilot profiles, worlds,
  terrain, weather changes).
* A route is several commands in a row (`ROUTE_CLEAR`, `ROUTE_ADD` × n, `ROUTE_START`): they reach
  `flightCtrl` within milliseconds and wait in its queue until the next tick.

## 6. The flight recorder: the high-rate data

The 1 Hz telemetry is enough for the gauges, not for replaying a flight. The simulator therefore
writes its own **flight recording**, directly to disk (not through the GDS):

| Line | Content | Rate |
|---|---|---|
| Header `{"meta": …, "fields": […]}` | Session settings (seed, sand, rocks, world, wind, mass, camera…) and the names of the frame values | Once, when the file opens |
| Frame `[t, …]` | True state, measured state, flight software estimate (`FswStatus`), commands, environment, rotor quantities | 20 per second |
| Event `{"event": …, "t": …, "text": …}` | Simulator events (touchdown, crash, faults, gusts, placed rocks…) | When they happen |
| Picture `{"navcam": …}` | Navigation camera picture (base64) with the tracked features | 1 per second |

* One file per flight in `recordings/` (`YYYYMMDD-HHMMSS-seedN-NNN.jsonl`); a vehicle at rest does
  not write, so a new file starts with the next activity.
* **Reading:** `Recordings` (dashboard server) lists the files (summary cached by file size) and
  parses them incrementally: `/api/recording?name=…&since=N` returns only the frames after `N`.
  A file modified in the last 3 s is "growing": the page asks for the new frames every 0.35 s and
  follows them (LIVE).
* The page merges the frames with the flight software events of `fsw_events.jsonl` (same F´ time)
  to draw the timeline, and computes derived values (tilt, margin, estimation errors…).
* The camera picture of an instant comes from `/api/navcam?name=…&t=…`.

## 7. Flight tests

```mermaid
flowchart LR
  B["Dashboard: ▶ Run the tests"] --> R["TestRunner<br/>subprocess: pytest"]
  R -- "F´ Integration Test API" --> G["F´ GDS"] --> REF["Ref"]
  R -- "stdout (pass / fail per test)" --> B
  REF -- "recordings" --> B
```

* `pytest` with the F´ plugin connects to the same GDS (its test API sends commands and waits for
  events and channels: `send_and_assert_command`, `assert_event`, `assert_telemetry`…).
* The dashboard launches it as a subprocess, reads its output line by line for the status of each
  test, and links each test to the recordings written while it ran (*▶ flight*).
* The tests use `tools/terrain.py` (the Python twin of the terrain) as a mission map: they compute
  where the hills, rocks and sand are without asking the simulator.

## 8. Saved routes: command sequences

```mermaid
flowchart LR
  P["Page: 💾 Save as sequence<br/>{name, points, weather, takeoff}"] --> S["heli_dashboard.py<br/>builds the .seq lines"]
  S --> SEQ[("bin/seq/name.seq")] --> GEN["fprime-seqgen<br/>+ dictionary"] --> BIN[("bin/seq/name.bin")]
  RUN["▶ Run · or GDS: CS_RUN seq/name.bin NO_BLOCK"] --> CS["MtkDeployment.cmdSeq"]
  BIN --> CS -- "commands at their times" --> D["cmdDisp → flightCtrl / heliSim"]
```

* The server builds the commands from typed values (route points, takeoff, weather changes): the
  page never sends command names for a sequence.
* The sequencer reads the `.bin` from the working directory of `Ref` (`build-artifacts/…/bin`),
  runs each command after its relative delay, waits for each command's response, and reports
  `CS_SequenceLoaded`, `CS_CommandComplete`, `CS_SequenceComplete` (or `CS_CommandError`).

## 9. Monte Carlo campaigns

`FlightTestKitBatch` links `flightCtrl` and `heliSim` **in one process without the GDS**: a small
"ground" object answers the command, event, parameter and time ports. Each run writes a flight
recording (same format as §6) and a line in `summary-*.jsonl` (scenario and metrics). The dashboard
starts the processes, reads the summaries for the tables, and opens any run in the player.

## 10. Configuration and terrain data

| Data | From | To | How |
|---|---|---|---|
| Worlds, pilots, terrains | `config/*.json` | Page | `/api/worlds`, `/api/pilots`, `/api/terrains`; *Apply / Load* send them as `PRM_SET` commands |
| Saved terrains | Page (*Save current*) | `recordings/terrains.json` | `/api/terrains/save` |
| Terrain of the 3D view | Telemetry (`TerrainSeed`, `TerrainSand`, `TerrainRocks`, `TerrainRockSize`) or the recording header | Page | `/api/terrain?seed=&sand=&rocks=&rockSize=`: heights, rocks and texture computed by the Python twin; placed rocks added by the page |
| Campaign scenarios | `config/campaign.json` | `FlightTestKitBatch` | Read at start |
| Paths and ports | `config/env.sh` | Scripts | Environment variables |

## 11. Inside the browser

| Data | Kept in | Shared with |
|---|---|---|
| Route points, weather changes | `localStorage` (`ftk-route`, `ftk-weather`) | The 3D window, through `BroadcastChannel("ftk-route")` |
| Player (recording, cursor, live, speed) | Page memory | The 3D window, through `BroadcastChannel("ftk-player")` (5 × per second) |
| Pilot in use, theme, minimized panels | `localStorage` (`ftk-pilot`, `ftk-theme`, `ftk-collapsed`) | — |

## 12. Rates at a glance

| Flow | Rate |
|---|---|
| Control loop and `HeliStep` | 50 Hz |
| Simulator physics | 200 Hz (5 ms sub-steps) |
| Visual odometry | 10 Hz (`NAV_PERIOD`) |
| Telemetry to the GDS | 1 Hz |
| Events | When they happen |
| Flight recording | 20 frames/s, 1 camera picture/s |
| Dashboard server ← GDS | every 0.3 s |
| Page ← dashboard server | state 0.4 s, live recording 0.35 s, recordings list 2 s, tests and campaigns every few seconds |
