<div align="center">

# MissionTestKit

**A deterministic software-in-the-loop (SIL) test bench for flight software built on F´ (F Prime), with simplified models of Mars vehicles**

[![Built on F Prime](https://img.shields.io/badge/built%20on-F%20Prime-1B365D?style=for-the-badge)](https://github.com/nasa/fprime)
[![C++](https://img.shields.io/badge/C++-00599C?style=for-the-badge&logo=c%2B%2B&logoColor=white)]()
[![Python](https://img.shields.io/badge/Python-3776AB?style=for-the-badge&logo=python&logoColor=white)]()
[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg?style=for-the-badge)](LICENSE)

</div>

![MissionTestKit Dashboard 3D](docs/img/dashboard-full.jpg)

<table>
  <tr>
    <td><img src="docs/img/view3d-chase.jpg" alt="Ingenuity flying to a waypoint, chase view"></td>
    <td><img src="docs/img/route-weather-3d.jpg" alt="A planned route with the weather along it"></td>
  </tr>
  <tr>
    <td align="center"><sub>Ingenuity-class helicopter flying to a waypoint: attitude, height, rotors, battery and wind live</sub></td>
    <td align="center"><sub>A route planned on the terrain, with the weather along the way</sub></td>
  </tr>
  <tr>
    <td><img src="docs/img/sand-camera-lost-navcam.jpg" alt="The navigation camera loses the ground over sand"></td>
    <td><img src="docs/img/view3d-follow.jpg" alt="Follow view of the helicopter"></td>
  </tr>
  <tr>
    <td align="center"><sub>Over smooth sand the simulated navigation camera loses the ground: the flight software searches, then lands</sub></td>
    <td align="center"><sub>Follow view: the F´ flight software holding a hover</sub></td>
  </tr>
</table>

---

> **Status: a prototype, not a validated tool.**
> * The vehicle models are **simplified and have not been validated or calibrated against real flight data**. The numbers are plausible for the vehicle class, nothing more. See [Known limitations](#known-limitations).
> * The flight software included here is a **baseline written for this test bench**. It is not flight-qualified.
> * It was **developed largely with generative AI** (Claude, through Claude Code), directed and checked by the author, with every change built and run against the tests. See the [AI disclosure](docs/README.md#use-of-generative-ai).
> * **Not affiliated with, endorsed by or sponsored by NASA, JPL or the F´ project.** "F´", "Ingenuity" and "Curiosity" are used only to name the framework and to describe the class of vehicle being modelled.

---

**MissionTestKit** (formerly FlightTestKit) is a simulation and test framework built on **F´ (F Prime)**, the open-source flight software framework from NASA JPL. It runs flight software components in a closed loop against a simulated vehicle and environment, inside F´ itself, with the F´ ports as the boundary between the two.

## Vehicles

The toolkit includes simplified simulation models and baseline flight software for three kinds of vehicle:

### Mars helicopter (Ingenuity-class)
- **Physics**: 6-DOF rigid body, coaxial rotor aerodynamics, ground effect, blade flapping.
- **Environment**: Martian atmospheric density, procedural wind and turbulence, diurnal temperature cycle.
- **Flight software**: 50 Hz cascaded PID controllers, a fixed-gain, Kalman-style navigation filter fed by IMU, rangefinder and visual odometry (not a full EKF with covariances), and autonomous fault recovery such as a search pattern when navigation is lost.

### Mars rover (Curiosity-class)
- **Physics**: 6-wheel skid steering, slip on sand and slopes, rocks that block the wheels, roll-over, RTG power.
- **Flight software**: route driving, visual hazard detection, automatic safety stops.

### Mars orbiter (3U CubeSat, beta)
- **Physics**: J2 orbit propagation around Mars, eclipses in the shadow of Mars, gravity-gradient and solar-pressure torques.
- **Flight software**: 3-axis attitude determination and control (ADCS), reaction wheels, star tracker, cold-gas thrusters.

---

## Key features

* **Software-in-the-loop**: the flight software components are separate from the simulation components. The flight software only sees simulated sensor data (IMU, rangefinder, visual odometry) with noise, delay and injected faults.
* **Deterministic**: the simulation runs synchronously inside an F´ rate group, so the same seed gives the same flight. This suits automated tests and Monte Carlo campaigns.
* **Configuration without recompiling**: vehicles, environments, pilot profiles and procedural terrains are JSON files.
* **Web dashboard** (Three.js): telemetry, route planning, fault injection, and replay of recorded flights.
* **Batch mode**: a headless runner for Monte Carlo campaigns, without the F´ GDS.
* **Tested**: 123 unit tests and 49 end-to-end tests (see [docs/TESTING.md](docs/TESTING.md)).

---

## Architecture

MissionTestKit uses standard F´ ports as the boundary between the flight software (`FlightCtrl`) and the simulated vehicle (`HeliSim`).

```mermaid
graph TD
    RG["F´ RateGroup<br/>(1 Hz)"] --> FC["Flight Software Component<br/>(e.g., FlightCtrl @ 50Hz)"]
    FC -->|"Actuator Commands (Thrust, Torque)"| SIM["Simulation Component<br/>(e.g., HeliSim @ 200Hz)"]
    SIM -->|"Corrupted Sensor State (IMU, Camera)"| FC
    FC -->|"Telemetry"| GDS["F´ Ground Data System"]
    SIM -->|"Truth State"| REC["Flight Recorder"]
```

---

## Project structure

MissionTestKit is a standalone **F´ library** and can be integrated into any F´ project.

```text
MissionTestKit/
├── library.cmake          # F´ build system entry point
├── MissionTestKit/        # Namespaced F´ modules
│   ├── FlightCtrl/        # Helicopter flight software
│   ├── HeliSim/           # Helicopter physics
│   ├── Ports/             # SIL interface contracts
│   └── ...
├── MissionTestKitProject/ # F´ project deploying the library (MtkDeployment)
├── config/                # JSON vehicle & environment profiles
├── docs/                  # Software design documents, architecture, guides
└── viz/                   # 3D dashboard and Python tools
```

---

## Quick start

### Requirements

| What | Version |
|---|---|
| Operating system | Linux, macOS, or Windows with **WSL 2** (Ubuntu) |
| **F´ (F Prime)** | `nasa/fprime`, branch `devel` (tested at commit `55f597d`, 2026-10-02) |
| Python | **3.10 or newer**, with the F´ tools (`fprime-util`, `fprime-gds`) installed from the F´ `requirements.txt` |
| Build tools | git, CMake, a C++ compiler (GCC or Clang) |
| Browser | any recent one, for the dashboard (three.js, WebGL) |

### Steps

**1. Get F´ and MissionTestKit, side by side** (the project inside the repository expects F´ at
`../../fprime`):
```bash
cd ~
git clone https://github.com/nasa/fprime.git
git clone https://github.com/mauriziop81/MissionTestKit.git
cd fprime && git checkout 55f597d && cd ..     # the F´ version the tests pass on
```

**2. Install the F´ tools** (once):
```bash
cd ~/fprime
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
```

**3. Configure** (only if your directories differ from the layout above): `MissionTestKit/config/env.sh`,
whose defaults are `$HOME/MissionTestKit` for the repository and `$HOME/fprime/.venv` for the F´ tools.

**4. Build** the deployment `MtkDeployment`:
```bash
source ~/fprime/.venv/bin/activate
cd ~/MissionTestKit/MissionTestKitProject/MtkDeployment
fprime-util generate && fprime-util build -j8
```

**5. Run** the demo:
```bash
bash ~/MissionTestKit/viz/start_demo.sh
```
Open `http://localhost:8800` for the 3D dashboard and `http://localhost:5000` for the F´ GDS.

**6. Test** (optional): `fprime-util generate --ut && fprime-util check` in each component directory
(123 unit tests); with the demo running, `python -m pytest test/int` (49 end-to-end tests, about 1 h 40 min:
see [INSTALL.md](INSTALL.md) for the full command).

Every detail, the variables of `env.sh` and the troubleshooting: **[INSTALL.md](INSTALL.md)**.

### Use it in your own F´ project

The components are an F´ library: add it to your project's `settings.ini`
(`library_locations = /path/to/MissionTestKit`) and instantiate them in your topology, e.g.
```fpp
instance flightCtrl: MissionTestKit.FlightCtrl base id 0x10016000 queue size 64
instance heliSim: MissionTestKit.HeliSim base id 0x10026000
```
connected by `flightCtrl.stepOut -> heliSim.step`, with `flightCtrl.schedIn` on a 1 Hz rate group. The
deployment in [MissionTestKitProject/](MissionTestKitProject/) is the complete example.

---

## Known limitations

These are stated up front on purpose.

* **No validation against real data.** Rotor speed, power, thrust margin, IMU biases and the rest are plausible for an Ingenuity-class vehicle, but they are not calibrated. Treat results as a way to exercise flight software, not as predictions of real flight behaviour.
* **Simplified sensors and estimator.** The navigation camera is a 96×96 synthetic render that always looks straight down (it does not rotate with roll and pitch) and has no lens distortion or motion blur. The navigation filter has fixed gains, not an EKF with covariances.
* **Models are tuned for Mars.** Earth, Titan and the Moon were removed: in dense air the rotor model (thrust controlled by rotor speed only, no collective pitch) did not hold up under turbulence.
* **The baseline flight software is immature.** It does not choose landing sites, so emergency landings on slopes or rocks can end in a crash (see the Monte Carlo results in [docs/REPORT_IT.md](docs/REPORT_IT.md), in Italian).
* **Coarse time structure.** Simulated time advances in 1 s ticks of the F´ rate group; GDS telemetry arrives at 1 Hz and the flight recorder at 20 Hz.
* **Single-author, single-environment.** Tested on Linux/WSL 2 with one F´ commit. No continuous integration.

---

## Documentation

- [Architecture & data flows](docs/ARCHITECTURE.md)
- [Configuration guide](docs/CONFIGURATION.md)
- [Building & testing](docs/BUILD_AND_RUN.md)
- [Roadmap](docs/FEATURES.md): planned work, much of it **not implemented yet**

---

## License

[Apache-2.0](LICENSE), like F´.

*Developed with the help of generative AI, disclosed following the spirit of the NASA F´ AI policy (see [docs/README.md](docs/README.md#use-of-generative-ai)).*
