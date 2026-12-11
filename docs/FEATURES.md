# MissionTestKit – Roadmap

*Author: Maurizio Pagano, Italy — mpagano81@gmail.com*

> **Note:** this is a plan, not a description of the current state. Only the items marked *done* (and,
> in part, *beta* or *first version*) exist; everything marked *planned* is not implemented.

Where MissionTestKit is going. It started as a test bench for **one kind of vehicle**, a Mars helicopter in
three versions (Ingenuity as it flew, Ingenuity+ with two more sensors, a concept Mars drone). Today it also
has **a rover** and **a CubeSat in orbit**, each with its own F´ software and simulator; **the helicopter
working with its rover** runs and is tested, and comes next in the Vehicle list. Then: **a rocket, and a
rover with an artificial intelligence on board**, on a ground made of real materials, through the Martian
day and night.

What exists is described in the [USER_GUIDE](USER_GUIDE.md) and in the [ARCHITECTURE](ARCHITECTURE.md);
what was introduced, and when, is in the [CHANGELOG](CHANGELOG.md).

## At a glance

| # | Feature | Status | Size | Needs |
|---|---|---|---|---|
| 1 | [Actions on the route points and the color camera](#1-actions-on-the-route-points-and-the-color-camera) | done | M | – |
| 2 | [The Martian day: solar panel, accelerated time, night](#2-the-martian-day-solar-panel-accelerated-time-night) | done | M | – |
| 3 | [Vehicle profiles in the dashboard](#3-vehicle-profiles-in-the-dashboard) | done | M | – |
| 4 | [A rover](#4-a-rover) | done (first version) | XL | 3 |
| 5 | [Rover + Ingenuity](#5-rover--ingenuity) | in progress (shown in the Vehicle list, 🔒) | L | 4 |
| 6 | [Materials of the ground](#6-materials-of-the-ground) | planned | L | – |
| 7 | [Sensors and science instruments](#7-sensors-and-science-instruments) | planned | XL | 4, 6 |
| 8 | [AI Revolution: a rover with an AI on board](#8-ai-revolution-a-rover-with-an-ai-on-board) | planned (shown in the Vehicle list, 🔒) | XL | 4, 6, 7 |
| 9 | [A CubeSat in orbit around Mars](#9-a-cubesat-in-orbit-around-mars) | beta (usable; complete with the rocket, §10) | XL | 3 |
| 10 | [A rocket from Mars: the Mars Ascent Vehicle](#10-a-rocket-from-mars-the-mars-ascent-vehicle) | planned | XL | 9 |
| 11 | [New worlds](#11-new-worlds) | planned | L | a vehicle suited to each |
| 12 | [Pilot editor](#12-pilot-editor) | done | M | – |
| 13 | [Behavior editor of the flight software](#13-behavior-editor-of-the-flight-software) | done (two rules) | L | – |
| 14 | [Flight software workshop: the code, from the dashboard](#14-flight-software-workshop-the-code-from-the-dashboard) | planned | XL | 13 |

Sizes: S a day, M a few days, L one or two weeks, XL more.

**The order.** What completes the helicopter (1, 2) is done; next the dashboard learns to show any
vehicle (3), which opens the way to the rover (4) and to the pair rover + helicopter (5). The materials
(6) and the instruments (7) give the rover its science; with them the AI Revolution rover (8) can be
built. The CubeSat (9) and the rocket (10) come from another branch, the orbit. New worlds (11) when a
vehicle suits them.

## Principles

* **F´ is not changed.** Every vehicle is made of our own F´ components; the framework stays as NASA
  publishes it. Only its configuration (e.g. the size of the command table) is set by the project, in
  the way F´ provides.
* **One vehicle type, its own components.** A new type of vehicle gets its own simulator (the physics of
  that vehicle) and its own flight software, each with its parameters, telemetry, events, unit tests
  and Software Design Document, as `HeliSim` and `FlightCtrl` today. The helicopter components are not
  stretched to do everything: the vehicles share only what is really common (terrain, atmosphere, light,
  flight recorder format, dashboard), in shared libraries.
* **Realistic first.** A vehicle that existed flies with its real sensors and its real limits (Ingenuity
  as it was); what goes beyond reality is a separate vehicle, and says so (Ingenuity+, the Mars drone,
  the AI Revolution rover).
* **Every feature comes with its tests**: unit tests of the components, end-to-end tests on the running
  deployment, Monte Carlo campaigns where the outcome is statistical.

---

## 1. Actions on the route points and the color camera

*Done (2026-10-09): see the [USER_GUIDE](USER_GUIDE.md#6b-actions-at-the-route-points-and-the-color-camera).*

**Why.** Today a route is a list of points flown one after the other: the vehicle never stops, never
looks around, never takes a picture. Real flights of Ingenuity were planned as a sequence of actions,
and the pictures were the point of many of them (scouting for Perseverance).

**What it adds.**
* For every point of the route an action: **⏸ hold N seconds**, **🔄 look around** (a turn in place,
  the camera sweeps the ground), **📸 take a picture**, **🛬 land here**.
* The **color camera** of Ingenuity (13 Mpixel, looking forward and down): the simulator renders the
  terrain seen from the vehicle, in color; the picture is kept in the recording and shown in the
  dashboard, with where and when it was taken.
* The actions also in the routes saved as F´ command sequences, run on board by the sequencer, as the
  real flights.

**Tests.** Unit tests of the actions in the flight software; an end-to-end flight that holds, turns,
takes a picture at point 2 and lands at point 3; the picture matches the terrain under the vehicle.

## 2. The Martian day: solar panel, accelerated time, night

*Done (2026-10-09): see the [USER_GUIDE](USER_GUIDE.md#11b-the-martian-day-solar-panel-night-waiting).*

**Why.** The local time already changes the light, the temperature and the air density. But Ingenuity
lived by the Sun: it charged its battery during the day with its solar panel and spent a large part of
it at night to keep its electronics warm. A test bench for missions of several days needs this.

**What it adds.**
* **Solar panel**: the battery charges on the ground by day, with the height of the Sun and less through
  the dust.
* **Accelerated time**: "wait until tomorrow morning" in a few seconds, with the world going on (Sun,
  temperature, charging) at a higher speed.
* **Night**: the cold, the heaters that keep the electronics alive, the energy they cost; a battery too
  low at dusk does not survive the night (as Ingenuity feared every winter).

**Tests.** Energy balance of a whole day (charge by day, heaters by night); a vehicle that lands at
dusk with little battery does not wake up the next morning.

## 3. Vehicle profiles in the dashboard

*Done (2026-10-09): `config/profiles.json`, the page reads and commands by meaning.* `config/vehicles.json` and the **🚁 Vehicle** button already choose among the vehicles of
the same simulator and flight software (Ingenuity, Ingenuity+, the Mars drone), with a 3D model each.

**Why.** The dashboard reads the channels of `MtkDeployment.flightCtrl` and `MtkDeployment.heliSim` by name. A rover or a
satellite has other components, other channels, other commands.

**What it adds.**
* **A profile per vehicle type**: which channels give the position, the attitude, the speeds, the
  energy, the mode and the sensors; which commands are the main actions (move to a point, stop, return,
  land or park).
* The gauges, the charts, the telemetry table, the Flight (or Drive) bar and the recordings use the
  profile; the panels that do not apply are hidden (no rotors for a rover).
* The black box records the channels named by the profile: player, charts and events work the same for
  every vehicle.

**Tests.** The helicopter profile gives exactly the dashboard of today; a test profile with other
channel names drives the same panels.

## 4. A rover

*Done, first version (2026-10-09): the **Curiosity-like rover** in the Vehicle list (`RoverSim`, `DriveCtrl`; see the [USER_GUIDE](USER_GUIDE.md#4c-the-rover)). Still to do: a terrain with a gentler relief for long drives (beyond 4 m from the pad the relief of the helicopter terrain is too steep for a rover), the rocker-bogie (each wheel on its own height), the arm.*

**Why.** The rovers are the workhorses of Mars, and the next step of the test bench: a vehicle that
drives instead of flying, with other risks (sand traps, slopes, rocks under the wheels).

**What it adds.**
* **A rover simulator** (its own F´ component): six wheels on a rocker-bogie suspension, slopes and
  tilt, slip and sinking on sand, rocks under the wheels, power of the RTG.
* **A drive software** (its own F´ component): path planning on the Navcam pictures, hazard avoidance
  on the Hazcams, position from wheel odometry and visual odometry (as the rovers do), drive modes
  (blind drive, AutoNav), stops on high slip or tilt.
* The sensors it needs to drive (§7): wheel odometry, Hazcams, Navcams, IMU, sun sensor.
* Commands "drive to this point", "turn in place", "stop"; a Drive bar in the dashboard; a 3D model that
  follows the terrain.

**Tests.** Unit tests of the simulator (slip, suspension, tilt) and of the drive software (planning,
hazard stops); end-to-end drives around rocks and across sand; Monte Carlo campaigns of drives.

## 5. Rover + Ingenuity

*In progress (2026-10-09): the two vehicles already run together on the same terrain, each with its own software, the rover 3 m south of the pad, and the end-to-end tests pass (`test_rover_and_helicopter.py`). In the Vehicle list it is shown locked (🔒) until it is ready (see the [USER_GUIDE](USER_GUIDE.md#4d-rover--ingenuity)). Still to do: a terrain with a gentler relief for the rover (§4), the helicopter carried by the rover and dropped off, the rover seen by the rangefinder and the camera of the helicopter (they do not collide yet).*

**Why.** It is how it went on Mars: Perseverance and Ingenuity worked as a pair. The helicopter flew
ahead and took pictures, the rover chose its way on them.

**What it adds.**
* Both vehicles in the same simulated world, each with its own components.
* **The radio link**: the helicopter talks to the Earth only through the rover. Too far, or behind a
  hill, and the link is lost: the flight software must cope with it (as on the flights of Ingenuity
  lost behind a ridge).
* Scouting: the pictures of the helicopter become a map for the path planning of the rover.
* The dashboard shows both, each with its bar; a route to each.

**Tests.** A scouting flight followed by the drive on its map; the link lost behind a hill and found
again; campaigns of the pair.

## 6. Materials of the ground

*Planned.*

**Why.** Today a rock is only a shape and the ground only heights and sand. On Mars the ground is
basalt, sandstone, clay, sulfates, dust: what the missions go there to study.

**What it adds.**
* **A map of materials**, generated from the seed like the heights, with its twin in
  `tools/terrain.py` for the tests.
* What they **change**: color and texture in the cameras (and so the features of the navigation
  camera), hardness and grip under the wheels, the dust raised by the rotors.
* What they **hold**: a composition (minerals, water, organic molecules) that the instruments measure,
  with their errors (§7).
* A layer of the 3D view with the materials, as the orbiter maps give them to the mission teams.

**Tests.** The same seed gives the same materials in C++ and Python; the navigation camera finds fewer
features on dust than on basalt; a rover slips more on dust.

## 7. Sensors and science instruments

*Planned.* What is not there yet, and when it is worth adding.

* **Ingenuity, later:** a **second IMU** (it had a spare), to test the fault of one and the switch to the
  other; the **rotor speed sensors** of the motors, with their errors.
* **With the rover (§4), because it cannot drive without them:** wheel odometry (with the slip),
  Hazcams, Navcams, its IMU, a sun sensor, the power of the RTG.
* **Rover, for the science:**
  * cameras: **Mastcam** (color, zoom), **MAHLI** (the microscope on the arm);
  * **ChemCam**: a laser that vaporizes a rock from a few meters and reads its composition;
  * **APXS**: the composition by touching the rock;
  * the **laboratory inside the rover**, **SAM** and **CheMin**: it analyzes the samples drilled and
    scooped by the arm (minerals, water, organic molecules, from the materials of §6);
  * the **arm and the drill**, with their sensors;
  * environment: the **REMS** weather station, **RAD** (radiation), **DAN** (water under the surface).

**Tests.** Every instrument gives the truth of the simulator with its known errors; a sample of clay is
found to be clay.

## 8. AI Revolution: a rover with an AI on board

*Planned.* Already shown in the **🚁 Vehicle** list, with its sensors and its 3D model, locked (🔒) until
§4, §6 and §7 are done.

**Why.** A rover of the future that decides by itself what to do with its day, not only how to drive.
The point of the test bench: **prove that such an AI is safe and useful before it flies**, in thousands
of simulated days.

**Where we are on Mars today.** The rovers drive by themselves between rocks (AutoNav) and choose by
themselves where to shoot the ChemCam laser (AEGIS), but every day of work is planned on the Earth. The
computer of Perseverance (RAD750, about 200 MHz) could not run a large AI.

**The vehicle.** The rover of §4 with a more powerful on-board computer (simulated, with its speed, its
energy and its heat), the cameras and the instruments of §7, on the materials of §6.

**The AI on board** (a new F´ component, `AiPlanner`):
* it receives goals from the ground in plain words — *"study the clay rocks of that valley"*, *"find a
  place to take a sample"* — and turns them into a plan of the day: drives, pictures, analyses;
* it looks at the pictures and at the results of the instruments, and changes the plan when it finds
  something interesting (a vein of a different material) or a risk (sand, a slope);
* it **explains every decision**: an event with the reason, so that the team can follow it;
* it can be a language model, a vision model or a mix; it runs within the time and the energy that the
  simulated computer has.

**The supervisor.** The drive software keeps hard safety rules (slopes, battery, temperatures,
forbidden areas, the radio link) and refuses any action of the AI that breaks them, with an event. **The
AI proposes, the supervisor decides**: a wrong or invented answer of the AI must never become a dangerous
command.

**The ground.** The team sends goals and receives the plan, the explanations and the results; it can
approve, change or stop the plan. A chat panel in the dashboard to talk to the rover.

**Tests.**
* scenarios: sand traps, a slope hidden in the pictures, low battery, a lost link, a sensor fault, a goal
  impossible or dangerous on purpose;
* Monte Carlo campaigns of many simulated days: science done (materials found, samples), distance,
  energy, risks taken, actions refused by the supervisor;
* the same days with a classic rover planned from the ground, to compare.

**Measures of success.** More science per day than the classic rover; no loss of the vehicle; no action
against the safety rules; explanations that the team can check.

## 9. A CubeSat in orbit around Mars

*Beta (2026-10-09): the **Mars CubeSat (3U)**, marked BETA in the Vehicle list (`OrbitSim`, `AdcsCtrl`), with the orbit view in place of the terrain (see the [USER_GUIDE](USER_GUIDE.md#4e-the-cubesat)). It is complete together with the rocket (§10): the rocket puts it in orbit (the launch decides the orbit), so the deployment, the choice of the orbit and the first contact come from there. Still to do: the radio relay with the rover and the helicopter, the recordings of the orbit (the view is live), a thruster for orbit changes.*

**Why.** The kind of spacecraft F´ was born for. For Mars: a **CubeSat as a radio relay**, like the MarCO
CubeSats of NASA, linking the vehicles on the ground with the Earth.

**What it adds.**
* **Its own components**: an orbit and attitude simulator (orbit around Mars with the flattening of the
  planet, which turns the orbit slowly; attitude dynamics; reaction wheels and magnetorquers or
  thrusters; solar panels and eclipses) and its flight software (ADCS: attitude from star tracker, sun
  sensors and gyros; pointing of the antenna and of the panels; power and communication windows).
* **It starts in orbit**, released at a chosen height and inclination, as CubeSats are (they have no
  rocket of their own).
* **A 3D view of its own**: Mars, the orbit, the satellite and its attitude, the vehicles below, the
  windows of communication.
* With the vehicles on the ground: their data reaches the Earth only while the CubeSat is overhead.

**Tests.** The orbit against the analytic one; eclipses and passes at the right times; pointing within
its tolerance; the data of a rover delivered at the next pass.

## 10. A rocket from Mars: the Mars Ascent Vehicle

*Planned.* With it the CubeSat (§9) leaves the beta: the rocket launches it and decides its orbit.

**Why.** The rocket NASA designs to lift from Mars the samples collected by Perseverance: the first
launch from another planet.

**What it adds.**
* **Its own components**: a simulator of the ascent through the thin atmosphere (two stages and their
  separation, thrust and mass changing as the fuel burns, aerodynamics, wind at the start, the release
  of the sample container in orbit) and its flight software (guidance to the target orbit, control of the
  engine, staging, aborts).
* **3D view**: the launch from the surface, then the orbit (the view of §9).
* **With the other vehicles**: the rover brings the samples to the rocket, the rocket brings them into
  orbit, an orbiter (or the CubeSat of §9) receives them.

**Tests.** The orbit reached within its tolerance; a stage that does not separate ends in an abort; the
same launch with wind and engine faults, in campaigns.

## 11. New worlds

*Planned.*

**Why.** Mars is the first world, not the only one.

**What is ready.** The flight software of the helicopter can adapt to the gravity and the air it
measures (Ingenuity+ and the drone); the simulator takes the world from parameters (gravity, pressure,
temperature, gas constant) in `config/worlds.json`.

**What is missing.** Earth, Titan and the Moon were removed because the helicopter does not suit them:
in dense air the coaxial helicopter becomes unstable (blade flapping), on the Moon there is no air. A
new world therefore needs a vehicle suited to it (a rotorcraft for Titan like Dragonfly, a lander or a
rover for the Moon), its terrain, its light and its sky in the 3D view, and its tests and campaigns.

## 12. Pilot editor

*Done (2026-10-09): **✎ Modify** next to the pilot.*

**What it adds.** A form instead of the JSON: the profiles on the left (**➕ New**, **⧉ Duplicate** to
start from an existing one), on the right a slider for every setting (cruise speed, tilt, climb, battery
reserve, camera search, flight back out of the sand…) with its allowed range and one line on what it does,
taken from the documentation of the flight software; a summary in words ("cruise at 3 m/s, up to 31° of
tilt, flies back if the camera loses the ground"); **💾 Save** with the checks of today. The JSON stays
available.

**Tests.** A profile made in the editor flies like the same profile written by hand; values out of range
cannot be saved.

## 13. Behavior editor of the flight software

*Done, first rules (2026-10-09): **Behaviors** in the pilot editor (✎ Modify), from `_rules` of `config/pilots.json`: camera lost (search / fly back / land at once), battery below the reserve (land here / fly home). Still to do: the gust and rangefinder rules (they need a barometer, see §7).*

**Why.** The flight software already has behaviors to choose from (camera lost: search, or fly back).
Shown as **rules** — *when this happens, do that* — they become something an operator can read and set.

**What it adds.**
* Rules made of blocks already written and tested in `FlightCtrl`: camera lost → search / fly back /
  land; battery below the reserve → land here / return home; strong gust → climb / descend / hold;
  rangefinder lost → blind landing / hold and wait.
* Each rule is a parameter of the flight software, so a set of rules is a profile, like a pilot.
* The flight software cannot be broken from the editor: a new block is new code, with its tests.

**Tests.** Every block in unit tests and in an end-to-end flight; the same scenario with two rule sets
gives the two behaviors.

## 14. Flight software workshop: the code, from the dashboard

*Planned.* For those who develop the flight software.

**Why.** It is how flight software is maintained, even on Mars: Ingenuity received new versions of its
flight software during the mission (for example to fly over harder terrain). The test bench can be the
place where a change is written, checked and flown before it goes anywhere.

**What it adds.**
1. An editor of the code of `FlightCtrl` (C++) in the dashboard, working on a **copy**.
2. The server **builds** it (one to three minutes) and shows the errors.
3. It runs the **unit tests**: a change that does not pass them goes no further.
4. If they pass, the new version is **loaded in the demo**, to fly it; the flight tests can be run on it.
5. **↺ Back to the last good version** at any moment; every version kept, with what changed.

**Tests.** A change that breaks the build or a unit test never reaches the demo; going back gives the
same behavior as before, bit for bit.
