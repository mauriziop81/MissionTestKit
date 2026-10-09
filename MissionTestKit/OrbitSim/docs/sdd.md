# MissionTestKit::OrbitSim Component

## 1. Introduction

`MissionTestKit::OrbitSim` is the simulated 3U CubeSat of MissionTestKit, in orbit around Mars: its orbit (two
bodies plus the oblateness of Mars, J2), Mars turning under it, the shadow of Mars, its attitude as a
rigid body with three reaction wheels and cold gas thrusters, the environmental torques, the solar
panels and the battery, and the sensors of its attitude software (gyros, star tracker, coarse sun
sensors, orbit from the ground) with noise, bias and faults.

At each step it receives the torques of the wheels and of the thrusters from the attitude software
through the `MissionTestKit.SatStep` port and returns the measurements. The orbit can run faster than real time
(`TIME_WARP`); the attitude is always simulated in real time.

## 2. Requirements

| Requirement | Description | Verification Method |
|---|---|---|
| FTK-OS-001 | The component shall propagate a circular orbit from its elements (`ORBIT_ALTITUDE`, `INCLINATION`, `ASCENDING_NODE`, `START_ANOMALY`) with the gravity of Mars and its J2 (RK4) | Unit test `Orbit.Circular` |
| FTK-OS-002 | The component shall put the CubeSat in the cylindrical shadow of Mars (the Sun along +X), with events at the entry and the exit | Unit test `Orbit.Eclipse`; system test `test_eclipse` |
| FTK-OS-003 | The component shall integrate the attitude with the Euler equations including the momentum of the wheels (RK4 on the rate), the gravity gradient and the solar pressure torque | Unit tests `Attitude.MomentumExchange`, `Attitude.WheelsAndThrusters` |
| FTK-OS-004 | The component shall limit the wheel torque to `WHEEL_MAX_TORQUE` and the wheel momentum to `WHEEL_MAX_MOMENTUM` (saturation event); the thrusters shall use propellant until it is empty | Unit test `Attitude.WheelsAndThrusters` |
| FTK-OS-005 | The component shall measure: the body rate (gyros with bias and noise); the attitude from the star tracker (looking along −Y; not with the Sun within `STAR_SUN_EXCLUSION`, nor Mars in its field, nor above `STAR_MAX_RATE`); the Sun direction in sunlight; the orbit from the ground with `EPHEMERIS_NOISE`; the wheel momentum | Unit test `Sensors.All`; system tests `test_nadir_and_picture`, `test_eclipse` |
| FTK-OS-006 | The component shall take a picture on each request of the attitude software: the point of Mars at the center, or a missed picture when the camera (+Z) does not look at Mars | Unit test `Camera.Images`; system test `test_nadir_and_picture` |
| FTK-OS-007 | The component shall charge the battery with the solar panels (facing +X) in sunlight and draw it with the avionics and the wheels; an empty battery stops the wheels and the sensors | Unit test `Energy.Power`; system test `test_detumble_then_sun` |
| FTK-OS-008 | The component shall pause, resume, reset, spin the CubeSat (`SIM_TUMBLE`), inject the faults of the star tracker and of the sun sensors, and refuse invalid arguments | Unit tests `Simulation.Control`, `Sensors.All`; system test `test_safety_battery_and_tumble` |

## 3. Design

### 3.1 Ports

| Port Data Type | Name | Direction | Kind | Usage |
|---|---|---|---|---|
| `MissionTestKit.SatStep` | `step` | Input | Guarded | Advance by `dt` with the given torques, return the measurements |
| Standard | commands, events, telemetry, time, parameters | | | |

### 3.2 Frames

Inertial frame centered on Mars: X towards the Sun, Z along the spin axis. Body: camera +Z, solar
panels facing +X, star tracker along −Y. Quaternions `[w, x, y, z]` rotate the body into the inertial
frame. The shared mathematics is in `Space/SpaceMath.hpp`.

### 3.3 Functional Description

A `step` integrates the attitude in sub-steps of 20 ms, and the orbit over the same sub-steps times
`TIME_WARP` (RK4 with steps of 10 s at most). Then the measurements; a picture on the rising edge of the
request in the status of the attitude software.

## 5. Unit Testing

`test/ut/`: 8 tests cover FTK-OS-001 to FTK-OS-008. The attitude software `MissionTestKit::AdcsCtrl` is tested in
closed loop with this component (its unit tests and `test/int/test_cubesat.py`).

## 6. Change Log

| Date | Description |
|---|---|
| 2026-10-09 | Initial version |
