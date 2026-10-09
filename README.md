<div align="center">
  
# 🚀 MissionTestKit 

**A High-Fidelity Software-in-the-Loop (SIL) Test Bench for NASA F´ (F Prime)**

[![F Prime](https://img.shields.io/badge/NASA-F%20Prime-1B365D?style=for-the-badge&logo=nasa)](https://github.com/nasa/fprime)
[![C++](https://img.shields.io/badge/C++-00599C?style=for-the-badge&logo=c%2B%2B&logoColor=white)]()
[![Python](https://img.shields.io/badge/Python-3776AB?style=for-the-badge&logo=python&logoColor=white)]()
[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg?style=for-the-badge)](LICENSE)

*Test your extraterrestrial flight software on Earth.*
</div>

![MissionTestKit Dashboard 3D](docs/img/dashboard-full.jpg)

<table>
  <tr>
    <td><img src="docs/img/view3d-chase.jpg" alt="Ingenuity flying to a waypoint, chase view"></td>
    <td><img src="docs/img/route-weather-3d.jpg" alt="A planned route with the weather along it"></td>
  </tr>
  <tr>
    <td align="center"><sub>Ingenuity flying to a waypoint: attitude, height, rotors, battery and wind live</sub></td>
    <td align="center"><sub>A route planned on the terrain, with the weather along the way</sub></td>
  </tr>
  <tr>
    <td><img src="docs/img/sand-camera-lost-navcam.jpg" alt="The navigation camera loses the ground over sand"></td>
    <td><img src="docs/img/view3d-follow.jpg" alt="Follow view of the helicopter"></td>
  </tr>
  <tr>
    <td align="center"><sub>Over smooth sand the navigation camera loses the ground: the flight software searches, then lands</sub></td>
    <td align="center"><sub>Follow view: the real F´ flight software holding a hover</sub></td>
  </tr>
</table>

---

**MissionTestKit** (formerly FlightTestKit) is a comprehensive simulation and verification framework built directly on top of the **NASA F´ (F Prime)** flight software framework. It allows you to run your real flight software in a closed-loop deterministic simulation with a physical environment, without ever leaving the F´ ecosystem.

## 🛸 Supported Vehicles

The toolkit provides fully simulated physical environments and baseline autonomous flight software for three planetary regimes:

### 🚁 Mars Helicopter (Ingenuity-class)
- **Physics**: 6-DOF rigid body, coaxial rotor aerodynamics, ground effect, and blade flapping.
- **Environment**: Martian atmospheric density, procedural wind/turbulence, and diurnal temperature cycles.
- **Flight Software**: 50Hz cascaded PID controllers, visual odometry navigation filter (EKF-like), and autonomous fault recovery (e.g., lost navigation search patterns).

### 🤖 Mars Rover (Curiosity-class)
- **Physics**: 6-wheel skid steering, slip on sand and slopes, rocks that block the wheels, roll-over, RTG power.
- **Flight Software**: Autonomous route planning, visual hazard detection, and automatic safety stops.

### 🛰️ Orbital CubeSat (3U)
- **Physics**: J2 orbital propagation around Mars, eclipses in the shadow of Mars, gravity gradient and solar pressure torques. *(Beta)*
- **Flight Software**: 3-axis Attitude Determination and Control (ADCS), reaction wheels, star tracker, and cold-gas thrusters.

---

## ✨ Key Features

* **Strict Software-in-the-Loop (SIL)**: The Flight Software components are strictly separated from the Simulation components. The FSW only receives corrupted, delayed, and noisy sensor data (IMU, Rangefinder, Visual Odometry).
* **Deterministic Execution**: Runs synchronously inside an F´ rate group. No threading jitter. Ideal for automated testing and Monte Carlo campaigns.
* **Zero-Recompilation Configuration**: Instantly switch between vehicles, environments, pilot tuning profiles, and procedural terrains using JSON configuration files.
* **3D Mission Dashboard**: Includes a real-time web dashboard built with Three.js for telemetry visualization, route planning, and live fault injection.
* **Batch Mode & CI Ready**: Includes a headless batch runner for Monte Carlo simulations without the F´ GDS overhead.

---

## 🏗️ Architecture Overview

MissionTestKit uses standard F´ Ports to create a clean boundary between the flight software (`FlightCtrl`) and the physical truth (`HeliSim`).

```mermaid
graph TD
    RG["F´ RateGroup<br/>(1 Hz)"] --> FC["Flight Software Component<br/>(e.g., FlightCtrl @ 50Hz)"]
    FC -->|"Actuator Commands (Thrust, Torque)"| SIM["Simulation Component<br/>(e.g., HeliSim @ 200Hz)"]
    SIM -->|"Corrupted Sensor State (IMU, Camera)"| FC
    FC -->|"Telemetry"| GDS["F´ Ground Data System"]
    SIM -->|"Truth State"| REC["Flight Recorder"]
```

---

## 📦 Project Structure

MissionTestKit is designed as a standalone **F´ Library** and can be integrated into any F´ project.

```text
MissionTestKit/
├── library.cmake          # F´ Build system entry point
├── MissionTestKit/        # Namespaced F´ modules
│   ├── FlightCtrl/        # Helicopter FSW
│   ├── HeliSim/           # Helicopter Physics
│   ├── Ports/             # SIL Interface Contracts
│   └── ...
├── MissionTestKitProject/ # F´ project deploying the library (MtkDeployment)
├── config/                # JSON vehicle & environment profiles
├── docs/                  # Detailed SDDs and Architecture
└── viz/                   # 3D Dashboard and Python tools
```

---

## 🚀 Quick Start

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

## 📚 Documentation

For a deep dive into the physics models, navigation filters, and F´ integration, read our comprehensive documentation:
- [Architecture & Data Flows](docs/ARCHITECTURE.md)
- [Configuration Guide](docs/CONFIGURATION.md)
- [Building & Testing](docs/BUILD_AND_RUN.md)
- [Features Roadmap](docs/FEATURES.md)

---

## 📄 License

[Apache-2.0](LICENSE), like F´.

*Developed with the help of generative AI, disclosed following the NASA F´ AI policy (see [docs/README.md](docs/README.md#use-of-generative-ai)).*
