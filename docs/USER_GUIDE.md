# MissionTestKit – User guide

*Author: Maurizio Pagano, Italy — contacts and information: mpagano81@gmail.com*

This guide is for the people who drive and test the simulated vehicles (the helicopters, the rover, the
CubeSat: §4b–4e): how to plan and fly a route, change the values of Mars and the weather, inject faults, replay a flight and read what
happened, run the flight tests and the Monte Carlo campaigns, and do the same from the
standard F´ ground system.

Other documents: [README](README.md) (overview), [BUILD_AND_RUN](BUILD_AND_RUN.md) (install,
build, start), [CONFIGURATION](CONFIGURATION.md) (configuration files and every parameter),
[TESTING](TESTING.md) (all the tests), [ARCHITECTURE](ARCHITECTURE.md) (how it works inside).

## Contents

1. [Start](#1-start)
2. [The dashboard at a glance](#2-the-dashboard-at-a-glance)
3. [The 3D view](#3-the-3d-view)
4. [Flying: the Flight bar](#4-flying-the-flight-bar)
4b. [Vehicles](#4b-vehicles)
4c. [The rover](#4c-the-rover)
4d. [Rover + Ingenuity](#4d-rover--ingenuity)
4e. [The CubeSat](#4e-the-cubesat)
5. [Pilot profiles](#5-pilot-profiles)
6. [Routes](#6-routes)
6b. [Actions at the route points and the color camera](#6b-actions-at-the-route-points-and-the-color-camera)
7. [Weather along the route](#7-weather-along-the-route)
8. [Saved routes: F´ command sequences](#8-saved-routes-f-command-sequences)
9. [Terrain: seed, sand and rocks](#9-terrain-seed-sand-and-rocks)
10. [Environment and faults](#10-environment-and-faults)
11. [Mars and its values](#11-mars-and-its-values)
11b. [The Martian day: solar panel, night, waiting](#11b-the-martian-day-solar-panel-night-waiting)
12. [When the camera loses the ground](#12-when-the-camera-loses-the-ground)
13. [Replaying a flight](#13-replaying-a-flight)
14. [Flight tests](#14-flight-tests)
15. [Monte Carlo campaigns](#15-monte-carlo-campaigns)
16. [Using the F´ GDS](#16-using-the-f-gds)
17. [Reference: every item of the dashboard](#17-reference-every-item-of-the-dashboard)
18. [Troubleshooting](#18-troubleshooting)

## 1. Start

Once installed and built (see [INSTALL](../INSTALL.md); on Windows inside WSL):

```bash
bash <parent>/MissionTestKit/viz/start_demo.sh
```

| Page | Address | What it is |
|---|---|---|
| MissionTestKit dashboard | http://localhost:8800 | 3D view, flight commands, routes, replays, tests, campaigns |
| F´ GDS | http://localhost:5000 | The standard F´ ground system: every command, event, channel and parameter |

Both talk to the same `Ref` deployment: a command sent from one is seen by the other.
The ports can be changed (e.g. if 8800 is busy), and the dashboard can connect to a GDS on
another address: see [CONFIGURATION](CONFIGURATION.md#changing-the-addresses-and-the-ports).

> After restarting the demo, reload the dashboard page (F5): the page you had open still runs
> the old code, and the vehicle is back on the pad with the default parameters (Mars).

## 2. The dashboard at a glance

![The dashboard: 3D view, player, route and charts on the left; status, commands, world, camera, telemetry and events on the right](img/dashboard.jpg)

| Area | Panels |
|---|---|
| Left column | 3D view (navigation camera in the top left corner, color camera in the top right corner, view buttons at the top center), player and timeline, charts, events |
| Right column | status gauges, **Flight and mission** (the Flight bar, the one place to fly from; then pilot, route, weather, saved routes), telemetry at the selected instant |
| Header | **📖 Guide** (this guide, the architecture, the roadmap and the change log), **🗺️ Roadmap** (the planned features), **🎞️ Recordings** (flight recordings: ▶ Replay closes the popup), **🧪 Test automation** (flight tests and Monte Carlo campaigns), **🚁 Vehicle** (the vehicle flown, §4b), **🗺️ Terrain** (simulation and terrain, §9), **🌦️** (environment and faults), **🔴 Mars** (its values), link with the GDS, theme. Each opens a popup under it; ✕ or the same button closes it |

The whole page, all panels open: [img/dashboard-full.jpg](img/dashboard-full.jpg).

**Minimize.** Every panel has a **–** button in its top right corner: it reduces the panel to
its title (**▢** restores it). The browser remembers the minimized panels. Below, only the
panels in use stay open:

![Panels minimized to their titles](img/panels-collapsed.jpg)

**3D view in its own window.** **⧉ Own window** opens the 3D view alone in a new window, for
example on a second monitor. The 3D panel of the main page minimizes itself, so the panels
get the room. The two windows stay in step: live, pause, seek, speed, route points and weather
changes.

![The 3D view in its own window](img/view3d-window.jpg)

**Light or dark theme.** The **🌞/🌚** button (top right, as in the F´ GDS) switches the page between
a dark and a light theme; the browser remembers the choice. The 3D view keeps its colors.

![The light theme](img/dashboard-light.jpg)

**Link with the GDS** (top right):

| Shown | Meaning |
|---|---|
| ● GDS connected (green) | The dashboard receives telemetry and events |
| ✖ Ref not responding (red) | The GDS runs but no telemetry came for 5 s: the `Ref` application stopped (for example after an assert). Restart the demo |
| GDS not connected (red) | The GDS is not running |

**Button feedback.** A button sinks when pressed, is dimmed while its command is being sent,
then shows a green outline (sent) or a red one (refused) for a moment. The line at the bottom
of the **Flight** bar shows the last command and its result; a refusal of the flight software
is explained in plain words in a red note under the button pressed.

## 3. The 3D view

![Follow camera during a route: trail with its height curtain, rangefinder beam, rocks with their height](img/view3d-follow.jpg)

| Control | Effect |
|---|---|
| **Follow** | Behind the vehicle, following it |
| **Chase** | Behind the vehicle, aligned with its heading |
| **Top** | From above (the labels of the route stay readable) |
| rocks / trail | Show rock labels, flight trail (the wind particles are always shown) |
| Color camera (top right corner) | What the color camera sees, live (🔴 Live; in a replay, at the moment shown); a new picture is shown there for a moment; click it (or ▦) for all the pictures, 📸 takes one now (§6b) |
| ⓘ | How to move the view: drag to rotate, wheel to zoom, right button to pan |
| Click on the ground | Adds a route point (see §6), or places a rock in *Place rock* mode (§9). Dragging the ring of a route point moves it |

| Chase camera | Top camera with the trail |
|---|---|
| ![Chase camera](img/view3d-chase.jpg) | ![Top camera: the whole path flown, colored by flight mode](img/view3d-top-trail.jpg) |

What you see:

* **the vehicle** in scale, really tilting, with spinning rotors and the rangefinder beam
  (green when it measures, red when it does not); the small sphere under the body is the
  camera light (green: visual odometry valid, red: lost);
* **the blue "ghost"** (replays only): where the flight software *believes* the vehicle is.
  Its distance from the vehicle is the navigation error;
* **the trail**, colored by flight mode, with vertical lines down to the ground;
* **the terrain**: hills, rocks (R1, R2 …: generated; P1, P2 …: placed by hand), lighter and
  smoother **sand** where the camera finds nothing, the landing pad at the origin;
* **dust and wind particles**, including the brown-out cloud the rotors raise near the ground;
* **sky, fog and light** that follow the world, the local time and the dust.

Instruments in the corners: artificial horizon with the main values and the two sensors
(bottom left), compass with heading and wind (bottom right), and in the top left corner the
**navigation camera**: its last picture of the ground, with the tracked features (green: odometry
valid, red: lost) and how many; click it to enlarge it, ⓘ for what it shows. Under it the flight
mode, and the line world · time · local time · terrain.

## 4. Flying: the Flight bar

At the top of the **Flight and mission** panel (right column, under the status) the **Flight** bar is the one place to fly from. It says the state in words
and shows **one main button**, which changes with the situation, plus the other actions when they
make sense:

| Situation | Main button | Other buttons |
|---|---|---|
| On the ground, battery below the reserve of the pilot (25% Standard) | **🔋 Recharge** (the flight software would refuse to take off) | ↺ Reset, ⏩ Wait |
| On the ground, no route | **▲ Take off** (to the height next to it) | ↺ Reset, 🔋 Recharge, ⏩ Wait |
| On the ground, route ready | **▶ Fly the route** (takes off to the height of point 1, then flies the route) | ↺ Reset, 🔋 Recharge, ⏩ Wait |
| Hovering or flying to a point, route ready | **▶ Fly the route** | ⏸ Stop and hover, 🏠 Return home, ⬇ Land here |
| Flying the route ("point 2 of 4") | – | ⏸ Stop and hover, 🏠 Return home, ⬇ Land here |
| Landing / emergency landing | – (wait) | – |
| Crashed | **↺ Reset** (back to the pad) | – |

| Button | F´ command | Notes |
|---|---|---|
| ▲ Take off | `MtkDeployment.flightCtrl.TAKEOFF` | Refused with low battery, without valid sensors, or above `MAX_ALTITUDE`. After a reset the rotors wait about 4.5 s for the IMU calibration |
| ▶ Fly the route | (`TAKEOFF`), `ROUTE_CLEAR`, `ROUTE_ADD` × points, `ROUTE_START` | See §6 |
| ⏸ Stop and hover | `ROUTE_CLEAR` (route) or `GOTO_POSITION` to where the vehicle is | The weather of the route stops too |
| 🏠 Return home | `MtkDeployment.flightCtrl.RETURN_HOME` | Flies back to the takeoff point and lands |
| ⬇ Land here | `MtkDeployment.flightCtrl.LAND` | While moving, the vehicle first stops (ahead of it, where it can stop: it does not fly back), then comes down |
| ↺ Reset | `MtkDeployment.heliSim.SIM_RESET` | Always there: the vehicle back on the pad, full battery, a new power-on |
| 🔋 Recharge | `MtkDeployment.heliSim.SIM_SET_BATTERY 100` | On the ground: full battery, the vehicle stays where it is |
| ⏩ Wait | `MtkDeployment.heliSim.SIM_WAIT` | On the ground: 1 h, 6 h, until sunrise, until 9:00 tomorrow, in a few seconds (§11b) |

The buttons send the same F´ commands that are in the command list of the GDS: each is one
command (an intention), and the flight software decides how to fly it, step by step. The bar is
also in the 3D window (⧉ Own window), at the bottom of the view, with the points of the route folded
under it (**📍 Route ▾**: three in sight, the others by scrolling; ➜ flies there, ✕ deletes). The long explanations of the panel (pilot, route, weather) open with the **ⓘ** buttons.

A first flight, replica of Ingenuity's flight 1: **▲ Take off** to 3 m, wait for *Hovering*,
**⬇ Land here**.

**➜ on a route point** (route list, *Flight and mission*) flies straight to that point, at the
current height (`MtkDeployment.flightCtrl.GOTO_POSITION`; refused outside the geofence, ±90 m, or below 3 m).
It is grey with the vehicle on the ground (the tooltip says why). Any other single command (e.g.
`GOTO_ALTITUDE`) can be sent from the F´ GDS (§16).

The **Status** panel shows the flight mode and the main values:

![Status: mode and gauges](img/panel-status.jpg)

## 4b. Vehicles

**🚁 Vehicle** in the header chooses the vehicle flown. Each card shows its 3D model (turning slowly),
what it is, its sensors and its flight software; **Use this vehicle** (the window then closes by
itself; if the change fails it stays open with the reason) sends its parameters and puts it
on the pad.

| Vehicle | What it is |
|---|---|
| **Ingenuity** (default) | As it flew on Mars: IMU, laser rangefinder, navigation camera. The gravity and the air density are loaded from the ground, as its team did for each season: if Mars is changed (§11) the flight software keeps the loaded values, and warns at the takeoff when its accelerometers measure another gravity. The heading is given from the ground before each takeoff (the dashboard does it, from the true heading with an error of about 1°) |
| **Ingenuity+** | With air data sensors and a sun sensor, which Ingenuity did not have: the flight software measures the gravity and the air and adapts its limits by itself; the sun sensor gives the heading on the ground |
| **Mars drone** | A concept: four rotors of 1.1 m on arms of 0.8 m, 3 kg. No swashplate: the attitude comes from the differences of thrust of the four rotors |
| **Curiosity-like rover** | Six wheels, skid steering, RTG power: it drives instead of flying (§4c) |
| **Rover + Ingenuity** | Planned (🔒): the two together on the same terrain, the helicopter scouts, the rover drives (§4d) |
| **Mars CubeSat (3U)** (BETA) | A small satellite in a polar orbit around Mars: the 3D view shows Mars and the orbit (§4e). Beta: it is complete with the rocket that launches it (roadmap §10) |
| **AI Revolution rover** | Planned (🔒): shown with its sensors and instruments, not selectable yet (see the roadmap) |

The dashboard remembers the vehicle and sends its parameters again whenever the flight software starts
again and after the flight tests. The flight tests fly Ingenuity (some of them the other vehicles).

## 4c. The rover

With the **Curiosity-like rover** the *Flight* card becomes **Drive**, and the 3D view shows the rover
on the same terrain (the drive software is `MtkDeployment.driveCtrl`, the simulated rover `MtkDeployment.roverSim`).

* **Plan a route** as for the helicopter: click on the terrain (the heights of the points are not used);
  **▶ Drive the route** sends it (`ROUTE_ADD`, `ROUTE_START`); **➜** on a point drives straight there
  (`DRIVE_TO`). The rover turns in place when the point is far to the side, then drives at 0.15 m/s
  (faster than the real one, 0.04 m/s, to keep the drives short).
* **⏹ Stop** parks it at once; **↩ Back up 1 m** drives straight backwards (the hazard cameras look
  forward only: this is how it gets away from a rock); **🏠 Back to the start** drives to the origin.
* **It stops by itself** and waits for you (⚠ in the bar, with the reason and what to do) when: a rock
  higher than 25 cm is less than 1 m ahead; the wheels slip too much (sand, a steep slope: measured
  against the visual odometry); it leans more than 25°; the battery is at the 20% reserve; the visual
  odometry is lost for 10 s (smooth sand).
* The battery drains while driving and the RTG recharges it, day and night; **🔋 Recharge** and
  **↺ Reset** work as for the helicopter. A rover that rolls over is lost until a reset.
* Keep the drives within about 4 m of the origin, or place rocks to make slopes: beyond, the relief of the
  terrain was made for a helicopter and is too steep for a rover (see the roadmap).

## 4d. Rover + Ingenuity

*Not selectable yet (🔒 in the Vehicle list): it works and is tested, it waits for a terrain where the rover can drive far (see the roadmap). What follows describes it as it will be.*

**Rover + Ingenuity** puts both vehicles on the same terrain at the same time, each with its own software:
the helicopter on its pad at the origin (flown from the Flight bar as usual), the rover 3 m south of it
(the 3D view shows it from its live telemetry). A row **🛻 Rover** under the Flight bar shows its state
and drives it: **➜ To the selected point** (a point of the route, selected with a click), **▶ Drive the
route** (the route planned for the helicopter: the helicopter scouts it first, its pictures show the
way), **⏹ Stop the rover**, **↩ Back up**. The terrain, the rocks, pause and reset apply to both
simulators. They do not collide with each other yet.

## 4e. The CubeSat

With the **Mars CubeSat (3U)** the 3D view becomes the **orbit view**: Mars turning, the orbit drawn
second after second, the CubeSat (enlarged, to be seen: untick *enlarged* for its true size) with the
line of sight of its camera. **🛰️ CubeSat** follows it with Mars behind, **🪐 Mars** shows the whole
planet. The top left gives the mode, the height, the point under the CubeSat, sunlight or shadow, the
battery, the pointing error, the wheels and the propellant. The top right box, **📷 Camera of the CubeSat**, shows
live what its camera sees (Mars when it points the nadir or a target, the stars when it does not), with 🟢 when it is on
its target.

The *Flight* card becomes **Attitude**, the bar of the attitude software (`MtkDeployment.adcsCtrl`):

* Out of the deployer the CubeSat tumbles (4°/s): the software **detumbles** it with the reaction wheels,
  then turns the **solar panels to the Sun** by itself (safe mode).
* **🎯 Nadir** points the camera to the center of Mars, **📍 Point** to a place (latitude, east longitude:
  Jezero crater by default); both need the star tracker and a battery above the 30% reserve. A slew is
  slow (0.8°/s): a few minutes. The camera turns first, the shortest way, to its target; then the CubeSat turns about
  the camera axis to put its panels to the Sun.
* **📸 Picture**, only with the camera on its target (within 1°); the event gives the point of Mars in the
  picture.
* **💨 Dump momentum** unloads the wheels with the cold gas thrusters (they do it by themselves above
  80%); **💥 Tumble** gives it a sudden rotation, to see it recover; **↺ Reset** puts it back at the start
  (start of the orbit, spinning out of the deployer, battery and propellant full); **🔋 Recharge** fills the battery.
* **The orbit:** the blue ring is the whole orbit, the orange line the way already gone; the top left gives its
  inclination and how long a turn takes. **orbit at … km, inclination …° → 🚀 New orbit** starts again on another
  orbit (0° over the equator, 90° over the poles): a CubeSat has no engine, its orbit is chosen by the launch, so a new
  orbit is a new deployment.
* The **ⓘ** next to *Attitude* recalls how to use it. A command refused (e.g. Nadir while it still detumbles) is
  explained next to its button.
* **orbit ×** sets how much faster than real time the orbit runs (5× by default: one orbit in 24
  minutes; above 10× the camera cannot follow the nadir: faster is only for watching the orbit go round); the attitude is always real time. In the shadow of Mars the panels give nothing and the
  battery drains.
* The software goes back to the Sun by itself when the battery is low or the star tracker is lost for 5
  minutes while pointing the camera, and detumbles again above 3°/s.

## 5. Pilot profiles

The **Pilot** menu (top of *Mission planning*) chooses a tuning of the flight software. Under
the menu: what that pilot does. **Apply** sends its parameters (`MtkDeployment.flightCtrl.<NAME>_PRM_SET`);
the browser remembers the choice, and the route time (§7) is computed with it.

| Pilot | What it does | Use it for |
|---|---|---|
| Standard | Tuned like Ingenuity: 2 m/s, at most 29° of tilt; camera search 1.5 m lower, 8 s | Everyday flights; the tests fly with it |
| Fast | 4 m/s, faster climbs and descents, up to 34° of tilt | Long routes; the camera loses the ground more easily, the battery drains faster |
| Cautious | 1 m/s, at most 17° of tilt, soft landings, 35% battery reserve, longer search | Difficult terrain, first flights |
| Windy | Stronger wind compensation and attitude integrators, up to 31° of tilt, 30% reserve | Strong wind |
| Sand-safe | Standard, but when the camera loses the ground it flies back to where it saw it and hovers there (§12) | Routes near sand fields |

The profiles are in `config/pilots.json` (see [CONFIGURATION](CONFIGURATION.md)). **✎ Modify**, next to
Apply, opens the **pilot editor**: the profiles on the left (**➕ New** from Standard, **⧉ Duplicate**,
**🗑**), on the right the name, the description, the **Behaviors** and a slider for every setting,
grouped (flight, safety, camera lost), each with its allowed range and the description of the parameter
from the F´ dictionary; above them a summary in words of how the pilot flies.

The **Behaviors** are rules, *when this happens, do that*, each chosen in a menu (they come from
`_rules` in `config/pilots.json`; each choice is a part of the flight software written and tested):

| When… | …then |
|---|---|
| The navigation camera loses the ground in flight | search (lower, a figure-eight, then land) · fly back to the last ground it saw well · land at once |
| The battery falls below the reserve in flight | land here · fly home and land there (below the critical level, `BATTERY_CRITICAL`, it lands where it is) |
 **JSON** shows the same profiles
as text, for those who prefer it. **💾 Save** checks names, parameter names, numbers and ranges.
The dashboard keeps them in `recordings/pilots.json` and uses them from then on; **↺ Reference
profiles** goes back to `config/pilots.json`, which the flight tests always use. After saving, press
**Apply** to send the pilot to the flight software. The Flight bar uses the `BATTERY_RESERVE` of the
pilot in use: below it, on the ground, the main button is **🔋 Recharge**.

## 6. Routes

A route is a list of up to 16 points, each with its own height above the ground, flown in
order by the flight software (`ROUTE_ADD`, `ROUTE_START`).

Points and rocks are added live with the vehicle at rest (on the ground, or the rover parked): not
during the replay of a recording (the view shows the past: press **● LIVE**) and not while the vehicle
flies or drives (the route in progress is the one already sent). The bubble says why.

![Route panel: points with their check, weather along the route, saved routes](img/panel-route.jpg)

1. **Click on the terrain**: each click adds a numbered point. A click on an existing point
   selects it; **dragging its ring moves it** (the cursor becomes a hand over a ring, the view
   does not turn meanwhile, the checks are redone on release). It works in the 3D window too.
   A route already being flown is not changed: the move counts for the next *Fly the route*.
2. In the list (panel **Mission planning**): **height** of each point (at least 3 m), **✕** to
   delete it (or *Del* on the selected point), **Clear the route** to start again.
3. **▶ Fly the route** in the **Flight** bar (§4): the page sends `ROUTE_CLEAR`, one `ROUTE_ADD`
   per point and `ROUTE_START`. On the ground it first takes off to the height of the first point
   and starts the route once the vehicle holds its height. The bar and the list show the point
   being flown to ("Flying the route · point 3 of 7").

The route is kept by the browser (it survives a reload) and is shared with the 3D window.

**The color of each point checks the leg that ends there** against what the navigation
camera can see. The limits come from measurements on the flight recordings (camera valid,
by ground texture and height):

| Color | Meaning |
|---|---|
| 🟢 green | Textured ground: the camera sees the ground |
| 🟡 yellow | Poor texture on a long stretch, a short featureless stretch, or a poorly textured point where the vehicle stops: the camera may lose the ground |
| 🔴 red | Featureless ground (smooth sand) longer than the flight software can bridge (3 s at the pilot's cruise speed), or a featureless point: the camera will be lost |

Higher legs need more texture: from higher up the small details of the ground fade out.

**Rocks on the way.** The vehicle has no sensor looking ahead: the rangefinder looks down, so
the flight software climbs over a rock only once the rock is under it (terrain following, at
most at the pilot's `CLIMB_RATE`). A low or wide rock is no problem; a rock taller than the
flight height and steep can be hit by the landing gear or the rotors before the vehicle
climbs. The dashboard knows the map, so it simulates this along every leg with the pilot's
speed and climb rate, and the limited vertical acceleration of the vehicle (about 1 m/s² on Mars: after a dip
in front of a rock the vehicle may still be low when it gets there). The model was checked on real flights
over a 5 m rock: hit at 3 m and at 4.5 m, as predicted, cleared at the 6 m it suggests:

| Icon | Meaning |
|---|---|
| 📷 | The point's color comes from the camera check (above) |
| 🪨 (red point) | The vehicle would hit a rock (or very steep ground) on this leg |
| 🪨 (yellow point) | It would pass less than 0.8 m from it |

Move the mouse on 🪨 to read which rock (R… generated, P… placed) and the lowest height that
clears it ("raise point 3 to at least 6.5 m, or go around"); the status line under the list
says the same, and in the 3D view a ring and a ⚠ label mark the spot. **These are only
advice**: the route can be flown as it is — raise the height, move the point to go around the
rock, or fly it anyway and watch what happens. The point color is the worse of the two checks.

| A route from above, with weather changes and a rock placed by hand (P1) | Legs over the sand turn red |
|---|---|
| ![A route from above](img/route-weather-3d.jpg) | ![A route crossing the sand](img/route-3d-top.jpg) |

## 6b. Actions at the route points and the color camera

Every point of the route has an **action** (menu in its row), done when the vehicle reaches it, before
it flies on, as the flights of Ingenuity were planned:

| Action | What the vehicle does there | F´ |
|---|---|---|
| — | Nothing: on to the next point | – |
| ⏸ hold | Hovers there for the seconds written next to it (1 to 120) | `ROUTE_POINT_ACTION HOLD s` |
| 🔄 look around | A full turn in place (30°/s): the cameras sweep the ground | `ROUTE_POINT_ACTION LOOK_AROUND 0` |
| 📸 photo | Hovers steady 1.5 s, then takes a picture with the color camera | `ROUTE_POINT_ACTION PHOTO 0` |
| 🛬 land | Lands there: the route ends (only for the last point) | `ROUTE_POINT_ACTION LAND 0` |

The route time (§7) counts the actions; the saved routes (§8) keep them.

**The color camera.** Ingenuity had a 13 Mpixel color camera looking forward and down, used for the
pictures of the terrain. A picture is taken by the 📸 photo action or by **📸 Take a picture now**
(`MtkDeployment.flightCtrl.TAKE_PHOTO`, also on the ground). The simulator records the true position and
attitude of that moment; the **color camera** corner of the 3D view (top right) shows what the camera sees, live, and each new picture for a moment,
and a click on it shows all the pictures of the flight in the player,
rendered from there (forward, 22° down, the terrain, the light and the dust of that moment). Click a
picture to jump to that moment of the flight.

## 7. Weather along the route

Under the points, the **weather timeline** shows the estimated duration of the route ("≈ 0:55
with the Standard pilot") and, with dashed marks, the arrival at each point. The estimate uses
the pilot profile: cruise speed, climb and descent rates, and a few seconds to settle on each
point.

* **Click on the bar** to add a change at that moment.
* **Drag** a change to move it; click it to edit it below the bar (time, type, values, ✕).
* A change **stays until the next one**. Only the gust lasts 3 s.
* The changes are **not tied to the route points**: put them anywhere on the timeline. In the
  3D view each change appears where the vehicle should be at that time.

| Type | Values | F´ command |
|---|---|---|
| 🌬️ Wind | speed [m/s], direction it blows towards [°] | `MtkDeployment.heliSim.WIND_SPEED_PRM_SET`, `WIND_DIRECTION_PRM_SET` |
| 🌫️ Dust | optical depth τ (0.5 clear, 4 storm) | `MtkDeployment.heliSim.DUST_OPACITY_PRM_SET` |
| ⬇️ / ⬆️ Gust | vertical acceleration [m/s²], 3 s | `MtkDeployment.heliSim.SIM_WIND_GUST` |
| 〰️ Turbulence | standard deviation [m/s] | `MtkDeployment.heliSim.TURBULENCE_PRM_SET` |

A wind change is reached gradually (about 3 s, `WIND_CHANGE_TIME`), like a real wind.

**Weather check.** The conditions now and every change of the timeline are checked against what
the vehicle can stand; a change at risk gets a yellow or red outline on the bar (its tooltip
says why) and a ⚠️ / ⛔ note under the route:

| Condition | Yellow | Red |
|---|---|---|
| Wind (+ 2 × turbulence + cruise speed) | above half of `MaxAirspeed` | above 80% of it: the vehicle would be carried away |
| Dust opacity τ | from 1: the camera may lose poorly textured ground | from 2: it loses the ground almost anywhere |
| Downdraft | beyond the thrust margin (some height lost in its 3 s) | more height lost than the lowest point of the route allows |
| Local time | low sun (below 15°) | no sun (below 5°): camera blind, takeoff refused |

The dust limits were measured with the camera model at 3–12 m over several textures and times of
day; `MaxAirspeed` and the thrust margin come from the flight software (§11). Only advice: the
route can be flown anyway.

With **▶ Fly the route** the page sends each change at its time (keep the page open), and a
cursor runs along the bar. In a saved route (§8) the changes are commands of the sequence,
timed by the flight computer.

## 8. Saved routes: F´ command sequences

A route (with its weather changes) can be saved as an **F´ command sequence**: a text file
(`.seq`) compiled by `fprime-seqgen` into a binary (`.bin`) that the command sequencer of the
deployment (`MtkDeployment.cmdSeq`) runs on board, with no dashboard needed.

In the *Saved routes* part of *Mission planning*:

| Control | Effect |
|---|---|
| Name | File name (letters, digits, `-`, `_`; at most 24) |
| take off to *h* m | The sequence starts with `TAKEOFF` and waits for the liftoff before `ROUTE_START`. Untick it to run the sequence with the vehicle already in the air |
| **💾 Save as sequence** | Writes `seq/<name>.seq` and `seq/<name>.bin` |
| list + **▶ Run** | Runs the selected sequence (`MtkDeployment.cmdSeq.CS_RUN seq/<name>.bin NO_BLOCK`) |
| **Load** | Shows the points and the weather of the sequence in *Mission planning* |

Example of a saved sequence (`R` = wait after the previous command):

```
; MissionTestKit route 'example-loop', 4 points, 5 weather changes
R00:00:00.000 MtkDeployment.flightCtrl.ROUTE_CLEAR
R00:00:00.000 MtkDeployment.flightCtrl.ROUTE_ADD 14.0 18.0 5.0
...
R00:00:00.000 MtkDeployment.flightCtrl.TAKEOFF 5.0
R00:00:14.000 MtkDeployment.flightCtrl.ROUTE_START
R00:00:20.000 MtkDeployment.heliSim.WIND_SPEED_PRM_SET 8
R00:00:15.000 MtkDeployment.heliSim.SIM_WIND_GUST -1.5 3
```

From the GDS, see §16.

## 9. Terrain: seed, sand and rocks

### Ready-made and saved terrains

In **🗺️ Terrain** (header; in the 3D window, on the view), the **Terrain** menu offers ready-made
terrains and the ones you saved (💾). Under the menu: what that terrain is, and its values.

| Control | Effect |
|---|---|
| Terrain → **Load** | Applies seed, sand, number and size of the rocks, and places its rocks; the vehicle goes back to the pad. The fields below show the loaded values |
| **✕** | Deletes the selected saved terrain (ready-made ones cannot be deleted) |
| Save as *name* → **💾 Save current** | Saves the terrain simulated now (seed, sand, rocks, rocks placed by hand) under that name |

| Ready-made terrain | What it is for |
|---|---|
| Jezero airfield (default) | The default terrain and the terrain of the flight tests |
| Calibration plain | No sand, no rocks: tuning and first flights, the camera always sees the ground |
| Rock garden | Many large rocks, little sand: overflights, landings in the wrong place |
| Dune field | Mostly smooth sand: camera search and route check (yellow and red points) |
| Obstacle slalom | Five tall rocks placed in a line to the east: fly between them or over them |

![The Obstacle slalom terrain from above: five rocks placed to the east of the pad](img/terrain-slalom.jpg)

The ready-made terrains are in `config/terrains.json` (add your own there to share them with
the sources); the saved ones in `recordings/terrains.json` (see [CONFIGURATION](CONFIGURATION.md)).

### Seed, sand and rocks one by one

In **🗺️ Terrain** (header; in the 3D window, on the view):

| Control | Parameter | Effect |
|---|---|---|
| Terrain seed | `TERRAIN_SEED` | Another terrain; the same seed always gives the same terrain |
| Sand (0–100%) | `TERRAIN_SAND` | Share of the ground covered by smooth sand (3% default, a few patches; 100% all). The patches are about 40 m wide, so on a given seed the share can differ by some percent. The pad area (about 20 m) is always textured, like the airfield chosen for Ingenuity |
| Rocks (auto, 0–40) | `TERRAIN_ROCKS` | Number of rocks; *auto* = as the seed says (10 to 16). The first rocks stay in place when the number changes |
| Rock size (0.2–3×) | `TERRAIN_ROCK_SIZE` | Size of the generated rocks; they never reach the pad |
| **Generate** | + `SIM_RESET` | Applies seed, sand and rocks; the vehicle goes back to the pad |

| Sand 3% (default) | Sand 35% | Sand 100% |
|---|---|---|
| ![Sand 3%](img/terrain-sand-3.jpg) | ![Sand 35%](img/terrain-sand-35.jpg) | ![Sand 100%](img/terrain-sand-100.jpg) |

**Rocks placed by hand.** **🪨 Place rock** turns the clicks on the terrain into rocks of the
given radius and height (`MtkDeployment.heliSim.SIM_PLACE_ROCK`). They are real for the simulator:
collisions, landing on them, rangefinder and camera. They stay when the terrain or the world
changes, until **Remove placed** (`SIM_CLEAR_ROCKS`). The button shows how many are placed
(at most 16). The page tells why a rock cannot be placed (too many, under the vehicle,
size out of range).

![A rock placed by hand next to the pad (P1)](img/rocks-placed.jpg)

## 10. Environment and faults

Opened with the **🌦️** button of the header.

![Environment and faults](img/panel-environment.jpg)

| Control | Effect |
|---|---|
| Wind *v* m/s towards *d*° → **Set** | Steady wind (direction it blows *towards*, clockwise from north) |
| Turbulence | Standard deviation of the gusty part of the wind |
| Local time | Solar hour at the start (light, temperature, air density). At night the camera sees nothing |
| **Dust storm** / **Clear sky** | Dust opacity 4 / 0.5 |
| **Gust down** / **Gust up** | Vertical gust of ±1.5 m/s² for 3 s |
| Rangefinder / Camera **failed**, **noisy**, **ok** | `SIM_SENSOR_FAULT <sensor> DROPOUT / NOISY / NOMINAL` |
| Battery **22%** / **failure** | Below the 25% reserve: emergency landing. 0%: the rotors stop and the vehicle falls |

**Simulation** buttons: **Freeze world** (`SIM_PAUSE`: the world stops, and the flight
software notices it and stops deciding), **Resume**. **Reset** (`SIM_RESET`: vehicle back on the
pad, full battery, clock restarted: a new power-on) is always in the Flight bar (after a crash it is the main button). On the ground
**🔋 Recharge** (`SIM_SET_BATTERY 100`) fills the battery and leaves the vehicle where it is.

## 11. Mars and its values

![Simulated world](img/panel-world.jpg)

MissionTestKit flies on **Mars** (Jezero crater: about 2400 rpm in hover, small thrust margin,
dust). The vehicle and its flight software are designed for it, like Ingenuity.

The **🔴 Mars** button of the header opens its values: you can change gravity, pressure, temperature with its day/night
swing and gas constant (e.g. a thinner or a hotter air); **Apply and return to pad** sends
them to the simulator and puts the vehicle back on the pad. **💾 Save** keeps them (the dashboard
shows them next time, and ⚙ appears on the button; the flight tests and the Monte Carlo runner
keep the reference Mars of `config/worlds.json`); **↺ Jezero values** goes back to the reference. Nothing has to be told to the
flight software: it **measures the gravity** with its accelerometers on the pad and the **air
density** with its air data sensors, and derives from them:

| Telemetry (`flightCtrl.`) | What it is |
|---|---|
| `MeasuredGravity`, `AirDensity` | What it measured |
| `HoverRpm` | Rotor speed needed to hover |
| `ThrustMargin` | Largest thrust over the weight (Mars at noon: about 1.3) |
| `MaxAirspeed` | Largest air speed at which the attitude can be held (blade flapping against the control torque; about 30 m/s on Mars) |
| `MaxTiltAccel` | Largest horizontal acceleration it commands (tilt limit of the pilot and thrust margin) |
| `BlindThrustRatio` | Thrust of a landing without the rangefinder (about 95% of the hover thrust on Mars) |

The route check uses them too (vertical acceleration over rocks, wind limit). In a too thin
air the rotors cannot reach the hover speed (`HoverRpm` above 2800): the vehicle does not take
off. Earth, Titan and the Moon were removed (2026-10-08): in a dense air the slow rotors of
an Ingenuity-like vehicle are pushed by every move of the air more than its controls can
correct, and in the simulator it crashed in turbulence whatever the tuning.

The values are in `config/worlds.json` (shared with the flight tests and the Monte Carlo
runner).

## 11b. The Martian day: solar panel, night, waiting

The local time changes the light, the temperature and the air density, and now the energy too:

* **Solar panel**: on the ground and in flight the panel charges the battery, with the height of the
  Sun and less through the dust (about 6 W at noon in the default dust). The **Power** gauge shows it
  as ☀.
* **Night**: the electronics and the battery live in a warm box. Below −15 °C the heaters switch on
  (🔥 in the **Power** gauge, 4 W) and draw the battery. With the battery empty they stop: below
  −40 °C the electronics are damaged and the vehicle is lost (as Ingenuity feared every winter).
* **⏩ Wait** (Flight bar, on the ground): 1 hour, 6 hours, until sunrise, until 9:00 tomorrow; the
  hours are of local time (a Martian day lasts 24 h 40 min). The world goes on fast (Sun, temperature,
  charging, heaters) and an event tells the local time, the battery and the coldest electronics.

The **Energy** chart shows the rotors, the solar panel and the heaters, and the temperatures of the
electronics and of the air.

## 12. When the camera loses the ground

The navigation camera estimates the motion from ground features. Over smooth sand, on poorly
textured ground seen from high up, in thick dust or at night it finds too few, and the visual
odometry is lost — exactly what ended Ingenuity's mission (flight 72).

What the flight software does:

1. Short gaps (up to `NAV_TIMEOUT`, 3 s) are bridged by the IMU (dead reckoning).
1b. With the **Sand-safe** pilot (`NAV_LOST_ACTION` 1) it first **flies back**: after 1.5 s without the
   camera, at 2 m/s, to 3 m beyond the last point where the camera saw the ground well, and hovers
   there as soon as the camera tracks steadily (`NavReturnStarted`, `NavReturnSucceeded`); the route is
   abandoned and the vehicle waits for a command. The blind phase is kept short on purpose: without the
   camera the position drifts more every second. If the camera sees nothing there either
   (`NavReturnFailed`), the search below follows.
2. Then it **searches**: it goes a little lower (`NAV_SEARCH_CLIMB`, −1.5 m with the Standard
   pilot, never below 3 m) — closer to the ground the camera resolves the small details — and
   flies a slow figure-eight about 6 m wide (`NAV_SEARCH_RADIUS` 3 m, 20 s per loop: gentle, so that the
   dead reckoning stays accurate) for up to `NAV_SEARCH_TIME`
   (8 s). If the camera tracks the ground again for 2 s without a break, the previous height and
   the route are resumed. A camera that comes and goes does not end the search, and a new search
   soon after the last one (within 15 s) only gets the time that was left.
3. Otherwise it lands where it is (emergency landing), gently (`BLIND_LANDING_SPEED`, 0.4 m/s), so
   that it touches down level even if it cannot see where.

Why the search is short: without the camera the velocity estimate drifts by about 0.07 m/s every
second (accelerometer errors, which on Mars cannot be observed in any other way). After about 23 s
without the camera the vehicle touched down sliding sideways at more than 1 m/s and was lost (a flight
test showed it); with 8 s of search the whole blind phase lasts about 17 s and the touchdown is
gentle.

A flight that ended badly: camera lost over the sand, search, emergency landing on a slope
with a rock, tip-over.

| Camera lost (emergency landing) | Tip-over on the slope |
|---|---|
| ![Camera lost over the sand](img/sand-camera-lost-3d.jpg) | ![Tip-over](img/sand-tip-over-3d.jpg) |

| What the camera saw | Sensors chart: features and validity |
|---|---|
| ![Navigation camera: few features](img/sand-camera-lost-navcam.jpg) | ![Sensors chart](img/sand-camera-lost-sensors.jpg) |

The route check (§6) is there to avoid this.

## 13. Replaying a flight

Everything the simulator does is recorded (20 samples per second, one camera picture per
second). The **player** under the 3D view works on the selected recording.

![Player and timeline](img/panel-player.jpg)

* **● LIVE**: follow the current flight (about 1 s behind).
* **⏮ / ⏭** start / end · **⏪ 5s / 5s ⏩** · **◀︎| / |▶︎** one frame (← / → keys) ·
  **⏸ / ▶** (space bar) · speed 0.1× to 8×.
* **Timeline**: colored bands = flight modes, ticks = events, orange line = height. Click to
  jump there.
* **Events**: click one to jump to that moment.
* **🎞️ Recordings** in the header (▶ Replay): any past flight, test flights included. The popup closes
  by itself, to see the flight in the 3D view.

When you seek, everything shows that instant: 3D scene, gauges, charts, telemetry table,
camera picture.

### Charts

| Height | Attitude (true, estimated, commanded) |
|---|---|
| ![Height chart](img/charts-height.jpg) | ![Attitude chart](img/charts-attitude.jpg) |

| Estimate errors | Rotors |
|---|---|
| ![Estimate chart](img/charts-estimate.jpg) | ![Rotors chart](img/charts-rotors.jpg) |

| Sensors | Flight recordings |
|---|---|
| ![Sensors chart: rangefinder and odometry errors, features, validity bands](img/charts-sensors.jpg) | ![Flight recordings list](img/panel-recordings.jpg) |

| Tab | Content |
|---|---|
| Height | True height above ground, rangefinder, target, absolute altitude, terrain below |
| Speed | Horizontal, vertical, east, north |
| Attitude | Roll, pitch, heading: true, estimated and commanded; angular rates |
| Estimate | Estimation errors of the flight software (angles, position, height, gyro biases) |
| Rotors | Thrust, commanded thrust, maximum thrust, weight, rotor speed, ground effect, flapping torques |
| Energy | Battery, power |
| Environment | Wind, gusts, temperature, dust |
| Sensors | Rangefinder error, odometry error, tracked features, validity bands |
| Commands | Torques commanded by the flight software |

Wheel: zoom on time · drag: pan · double-click: whole flight · click: jump there.

### Navigation camera, telemetry

| Navigation camera | Telemetry at the selected instant |
|---|---|
| ![Navigation camera](img/panel-navcam.jpg) | ![Telemetry table](img/panel-telemetry.jpg) |

The camera picture is what the vehicle's camera really saw, with the tracked features in
green. On the ground the camera is a few centimeters above the gravel: the picture shows big
blurred grains and no features, which is normal (the camera is not used on the ground).

![Events](img/panel-events.jpg)

## 14. Flight tests

Opened with **🧪 Test automation** in the header (with the Monte Carlo campaigns).

![Flight tests](img/panel-tests.jpg)

The 49 end-to-end tests (pytest + F´ Integration Test API) drive the real software of each vehicle
against its simulator through the GDS: 33 of the helicopter, 9 of the rover, 3 of the rover with the
helicopter, 4 of the CubeSat.

* **▶ Run the tests** starts them all (about 1 h 40 min). Manual commands are disabled
  meanwhile (commands sent from the GDS are not blocked, but they would disturb the tests). The
  dashboard also notices the tests started from a terminal (pytest) and disables the commands the
  same way.
* While the tests run, the route you planned is hidden (the tests fly their own points): the
  waypoint marker shows where the vehicle of the test is going. The 3D view shows the vehicle chosen in
  **🚁 Vehicle**: during the rover or CubeSat tests the helicopter stays on its pad; do not change the
  vehicle meanwhile (its parameters and a reset would disturb the test).
* **■ Stop** stops them and puts the vehicle back on the pad.
* Each line: ○ waiting, ◐ running, ✓ passed, ✗ failed; **▶ flight** opens the recording of
  that test.

The list of tests and what they check: [TESTING](TESTING.md).

## 15. Monte Carlo campaigns

![Monte Carlo campaign: outcomes, outcomes by fault, filters, table of the runs](img/campaign.jpg)

The flight software and the simulator, linked directly without the GDS, fly many complete
missions much faster than real time.

1. Choose number of flights, campaign seed, world, random faults on/off, processes.
2. **▶ Launch** (about 40 flights per 100 s per process).
3. Select the campaign: outcome bar, outcomes by fault, filters, sortable table.
4. **Click a run** to open its recording in the player.

| Outcome | Meaning |
|---|---|
| SUCCESS | Out to the waypoint, back, landed within 2 m of home |
| EMERGENCY_LANDING | The flight software landed on its own (fault, dust, battery) without damage |
| LANDED_OFF_TARGET | Landed safely more than 2 m from home (navigation drift) |
| NO_TAKEOFF | Takeoff refused (e.g. camera blind in thick dust) |
| CRASH | Vehicle lost (hard landing, obstacle, tip-over) |
| TIMEOUT | Mission not finished in time |

The same campaign seed always gives the same flights: a failure can be reproduced.

## 16. Using the F´ GDS

Everything can be done from the standard F´ ground system at http://localhost:5000.

### Commanding

Choose the command in **Mnemonic** (type to search), fill the arguments, **Send Command**.
The commands of MissionTestKit start with `MtkDeployment.flightCtrl.` (flight software) and
`MtkDeployment.heliSim.` (simulator); `<NAME>_PRM_SET` commands change a parameter.

To run a saved route: `MtkDeployment.cmdSeq.CS_RUN`, fileName `seq/<name>.bin`, block `NO_BLOCK`.

![GDS: running a saved route with CS_RUN](img/gds-commanding.jpg)

### Events and channels

**Events** lists what the components report (mode changes, route legs, sensor lost, crash…);
**Channels** shows the latest value of every telemetry channel (1 per second).

| Events | Channels |
|---|---|
| ![GDS events](img/gds-events.jpg) | ![GDS channels](img/gds-channels.jpg) |

### Sequences

The **Sequences** tab is the GDS editor of command sequences: **Open** a `.seq` file (the
dashboard saves them under `MissionTestKitProject/build-artifacts/Linux/MtkDeployment/bin/seq/`; with WSL,
reachable from Windows through `\\wsl$\Ubuntu\...`),
edit it, **Build** it, **Uplink** and **Run** it.

![GDS: a saved route in the sequence editor](img/gds-sequences.jpg)

## 17. Reference: every item of the dashboard

**True** = real state of the simulated vehicle (the flight software cannot see it),
**measured** = what a sensor reports, **estimated** = what the flight software computes.
Positions in meters from the landing pad: x east, y north. Angles in degrees.

### 17.1 Status

| Item | Meaning | What it is for |
|---|---|---|
| Mode | LANDED, CLIMBING, HOVERING, DESCENDING, TO THE WAYPOINT, LANDING, EMERGENCY LANDING, VEHICLE LOST | What the vehicle is trying to do |
| Height above ground | True height of the landing gear above the terrain; after "/" the target | Height hold, over hills too |
| Ground speed | True horizontal speed [m/s] | Cruise speed, drift in hover |
| Vertical speed | True vertical speed [m/s], up positive | At touchdown it is the impact speed (crash above 2 m/s) |
| Tilt | Inclination from the vertical [°] | Effort against the wind; dangerous near the ground |
| Battery | State of charge [%] (orange < 40%, red < 25%) | Below the 25% reserve the vehicle lands on its own |
| Rotors | Rotor speed [rpm] | ~2400 rpm in a Martian hover |
| Power | Electrical power [W] | Energy cost of the flight |
| Thrust margin | Maximum thrust / weight | Below 1 the vehicle cannot stay up; ~1.3 on Mars |
| Wind | Speed [m/s] and direction it blows towards [°] | Explains tilt and drift |
| Air | Temperature [°C] and density [g/m³] | Thinner air, less thrust |
| Dust · time | Dust opacity τ and local solar time | Dust and darkness blind the camera |
| Sensors | ALT = rangefinder, CAM = camera; green valid, red lost | Sensor loss at a glance |

### 17.2 3D view

| Item | Meaning |
|---|---|
| Top-left text | Mode, world, time, local time, seed, sand |
| Middle banner | ⏸ WORLD PAUSED, ⏯ REPLAY (with speed), ✖ VEHICLE LOST |
| Gust line | During a commanded gust: ↓ downdraft / ↑ updraft [m/s²] |
| Artificial horizon | True roll and pitch, main values, the two sensors (● valid / ✖ lost) |
| Compass | Rotates with the view. Orange: heading; blue: wind |
| Beam / camera light | Green when the rangefinder / the odometry is valid, red when not |
| Blue sphere and line | Estimated position (replays) linked to the true one |
| Trail | Path flown, colored by mode, with lines down to the ground |
| Cyan pole and ring | Current waypoint |
| Colored rings, poles and dashed legs | Route points and legs (green, yellow, red: §6) with their number and height |
| Weather labels on the route | Weather changes, where the vehicle should be at that time |
| R1, R2 … / P1, P2 … | Rocks generated / placed by hand, with their height |
| Lighter, smooth ground | Sand: no features for the camera |

### 17.3 Player and timeline

| Item | Meaning |
|---|---|
| ⏮ ⏪5s ◀︎\| ⏸/▶ \|▶︎ 5s⏩ ⏭ | Start, back 5 s, previous frame, play/pause, next frame, forward 5 s, end |
| Speed | 0.1× to 8× |
| t = … / … · frame … | Time at the cursor / duration, frame number (20 per second) |
| ● LIVE | Red when following the flight in progress |
| Bands / orange line / ticks | Flight modes / height / events (red serious, yellow warning, white activity) |

### 17.4 Route and weather

| Item | Meaning |
|---|---|
| Point list | Number, check color, position, height (editable), ✕ |
| Status line | Points, point being flown to, legs at risk |
| Weather bar | Duration estimated with the pilot, arrivals at the points (dashed marks), weather changes (icons with their time), progress during *Fly the route* |
| Change editor | Time, type, values, ✕ of the selected change |
| Saved routes | Name, takeoff, save, list, run, load; the `CS_RUN` line to use from the GDS |

### 17.5 Charts, telemetry, camera, events

* **Charts**: dashed lines are targets, commands or estimates; the legend shows the values at
  the cursor (or under the mouse).
* **Telemetry table** (more than 50 values at the cursor): flight software (mode, target),
  position, speed, attitude and rates, rotors and commands, energy, environment, sensors
  (rangefinder slant range, validity, errors, features, IMU temperature, true gyro biases),
  estimate (angles, errors, estimated biases), aerodynamics (ground effect, flapping torques),
  contact (on the ground, destroyed).
* **Navigation camera** (top left corner of the 3D view; click it to enlarge it, ⓘ for the
  explanation): 96×96 picture of the ground (up = direction of travel), tracked features (green:
  odometry valid, red: lost). Under it the flight mode and the line world · time · local time ·
  terrain. The help on moving the view is behind the ⓘ among the view buttons.
* **Events**: time, component (`flightCtrl` flight software, `heliSim` simulator,
  `cmdDisp` command dispatcher), text. Red serious, yellow warning, grey minor. Click to jump.

### 17.6 Tests, recordings, campaigns

| Item | Meaning |
|---|---|
| Test line | ○ ◐ ✓ ✗, description, pytest name, ▶ flight |
| Recording line | 🔴 growing / 💥 crash / 🛬 normal end; world, date, seed; duration, maximum height, distance, simulator events; ▶ Replay |
| Campaign line | Date, flights, seed, world, faults, progress, outcomes |
| Campaign table | #, outcome, fault, wind, dust, height, distance, time, max tilt, position error, camera lost time, landing distance from home (click a header to sort) |

## 18. Troubleshooting

| Symptom | Cause / what to do |
|---|---|
| "✖ Ref not responding" | The flight software stopped (see the GDS log). Restart the demo |
| Nothing changes after a world *Apply* or a new terrain | Reload the page (F5) if the demo was restarted; check that the toast says "Sent" and the header pill shows the new world |
| A rock does not appear | The page tells why (16 placed, under the vehicle, size). The counter on *Place rock* shows how many are placed |
| *Fly the route* does nothing | The camera must see the ground; a red note under the button says why; on the ground the battery must be above the reserve (25%) |
| A button is grey | It needs the vehicle in the air: the tooltip says what to do (e.g. *Take off* first) |
| The vehicle stops and lands during a route | The camera lost the ground: see §12 and the colors of §6 |
| The 3D view is flat and says "loading the terrain…" | It appears within a few seconds |
| Takeoff refused with `TakeoffRefusedSensor NAVCAM` | The camera sees nothing: night, thick dust, or sand under the pad |
| No takeoff after changing the values of Mars | The air is too thin: the rotors cannot reach the hover speed (`flightCtrl.HoverRpm` above 2800) |
| Port 8800 or 5000 already in use | Start with other ports: `FTK_DASHBOARD_PORT=8900 FTK_GDS_PORT=5100 bash viz/start_demo.sh` ([CONFIGURATION](CONFIGURATION.md#changing-the-addresses-and-the-ports)) |
