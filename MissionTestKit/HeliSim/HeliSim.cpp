// ======================================================================
// \title  HeliSim.cpp
// \brief  cpp file for the simulated helicopter world
//
// Frames: world East-North-Up (x east, y north, z up), body Forward-Left-Up.
// Attitude: yaw-pitch-roll Euler angles, R = Rz(yaw) * Ry(pitch) * Rx(roll).
// ======================================================================

#include "MissionTestKit/HeliSim/HeliSim.hpp"
#include "MissionTestKit/Recorder/RecordLine.hpp"

#include <Fw/Types/Assert.hpp>
#include <Fw/Types/format.hpp>

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdlib>
#include <cstring>
#include <ctime>

namespace MissionTestKit {

// Out-of-class definitions (C++14) for constants that may be bound to references
constexpr F32 HeliSim::MARS_GRAVITY;
constexpr F32 HeliSim::GAS_CONSTANT_CO2;
constexpr F32 HeliSim::SUN_SENSOR_MIN_ELEVATION;
constexpr F32 HeliSim::INTEGRATION_STEP;
constexpr F32 HeliSim::WAIT_STEP;
constexpr F32 HeliSim::MAX_STEP;
constexpr U32 HeliSim::MAX_WAIT_STEPS;
constexpr U32 HeliSim::MAX_PHOTOS_PER_STEP;
constexpr F32 HeliSim::MAP_LIMIT;
constexpr U32 HeliSim::HISTORY_SIZE;
constexpr F64 HeliSim::RECORD_PERIOD;
constexpr F64 HeliSim::IMAGE_RECORD_PERIOD;

namespace {
constexpr F32 PI = 3.14159265358979f;
constexpr F32 RAD_TO_DEG = 180.0f / PI;
constexpr F32 RPM_TO_RAD_S = 2.0f * PI / 60.0f;

F32 clamp(F32 value, F32 low, F32 high) {
    return std::min(std::max(value, low), high);
}

//! Angle wrapped to (-pi, pi]
F32 wrapAngle(F32 angle) {
    // Whole turns removed at once, no loop: bounded for any input (an infinite angle gives NaN)
    angle = std::remainder(angle, 2.0f * PI);
    return (angle <= -PI) ? angle + 2.0f * PI : angle;
}

//! v_world = R v_body
void toWorld(const F32 r[9], const F32 v[3], F32 out[3]) {
    for (U32 i = 0; i < 3; i++) {
        out[i] = r[3 * i] * v[0] + r[3 * i + 1] * v[1] + r[3 * i + 2] * v[2];
    }
}

//! v_body = R^T v_world
void toBody(const F32 r[9], const F32 v[3], F32 out[3]) {
    for (U32 i = 0; i < 3; i++) {
        out[i] = r[i] * v[0] + r[3 + i] * v[1] + r[6 + i] * v[2];
    }
}

//! Names of the values of a recorded frame, in the order they are written
const char* const RECORD_FIELDS[] = {
    // True state
    "t",
    "fsw",
    "x",
    "y",
    "z",
    "agl",
    "ground",
    "vx",
    "vy",
    "vz",
    "roll",
    "pitch",
    "yaw",
    "p",
    "q",
    "r",
    // Rotors and commands
    "rpm",
    "thrust",
    "maxThrust",
    "thrustCmd",
    "tqRoll",
    "tqPitch",
    "tqYaw",
    "ge",
    "flapRoll",
    "flapPitch",
    "power",
    "battery",
    // Environment
    "solar",
    "temp",
    "density",
    "windX",
    "windY",
    "windZ",
    "gust",
    "dust",
    // Sensors
    "range",
    "rangeOk",
    "navX",
    "navY",
    "navYaw",
    "navOk",
    "features",
    "imuTemp",
    "biasX",
    "biasY",
    "biasZ",
    // Contact
    "onGround",
    "crashed",
    // Flight software
    "mode",
    "eRoll",
    "ePitch",
    "eYaw",
    "eX",
    "eY",
    "eAgl",
    "eVz",
    "eBiasX",
    "eBiasY",
    "eBiasZ",
    // Energy and heat (version 4)
    "solarPower",
    "heater",
    "elecTemp",
};

//! Line of the frames and of the events
using FrameLine = RecordLine<2048>;
//! Line of a navigation camera picture: base64 picture plus the tracked features
using ImageLine = RecordLine<4 * (NavCamera::SIZE * NavCamera::SIZE + 2) / 3 + 64 * NavCamera::MAX_FEATURES + 128>;
}  // namespace

// ----------------------------------------------------------------------
// Construction, initialization, and destruction
// ----------------------------------------------------------------------

HeliSim ::HeliSim(const char* const compName)
    : HeliSimComponentBase(compName), m_terrain(1), m_rng(7), m_seedChanged(false) {
    for (U32 i = 0; i < 4; i++) {
        this->m_command[i] = 0.0f;
    }
    for (U32 i = 0; i < 3; i++) {
        this->m_gyroBias[i] = 0.0f;
        this->m_accelBias[i] = 0.0f;
    }
    this->m_fsw = MissionTestKit::FswStatus();
    this->m_recordImages = true;
    this->m_recordFailed = false;
    this->m_nextRecord = 0.0;
    this->m_nextImage = 0.0;
    this->m_recordCount = 0;
    this->m_recordPath[0] = '\0';
    this->resetState();
}

HeliSim ::~HeliSim() {
    this->m_recordFile.close();
}

const Terrain& HeliSim ::getTerrain() const {
    return this->m_terrain;
}

const NavCamera& HeliSim ::getNavCamera() const {
    return this->m_navcam;
}

HeliSim::Truth HeliSim ::getTruth() const {
    Truth truth;
    truth.time = this->m_time;
    truth.x = this->m_x;
    truth.y = this->m_y;
    truth.z = this->m_z;
    truth.agl = this->m_z - this->groundBelow();
    truth.vx = this->m_vx;
    truth.vy = this->m_vy;
    truth.vz = this->m_vz;
    truth.roll = this->m_roll;
    truth.pitch = this->m_pitch;
    truth.yaw = this->m_yaw;
    truth.battery = this->m_battery;
    truth.onGround = this->m_onGround;
    truth.crashed = this->m_crashed;
    return truth;
}

const char* HeliSim ::getRecordingPath() const {
    return this->m_recordPath;
}

void HeliSim ::resetState() {
    this->m_time = 0.0;
    this->m_x = 0.0f;
    this->m_y = 0.0f;
    this->m_z = this->groundBelow();
    this->m_vx = 0.0f;
    this->m_vy = 0.0f;
    this->m_vz = 0.0f;
    this->m_roll = 0.0f;
    this->m_pitch = 0.0f;
    this->m_yaw = 0.0f;
    this->m_p = 0.0f;
    this->m_q = 0.0f;
    this->m_r = 0.0f;
    this->m_omega = 0.0f;
    for (U32 i = 0; i < 4; i++) {
        this->m_motorOmega[i] = 0.0f;
    }
    // A new power-on: the warm box of the electronics as the heaters keep it by day
    this->m_elecTemp = 10.0f;
    this->m_solarPower = 0.0f;
    this->m_heaterPower = 0.0f;
    this->m_thrust = 0.0f;
    this->m_groundEffect = 1.0f;
    this->m_power = 0.0f;
    for (U32 i = 0; i < 3; i++) {
        this->m_torque[i] = 0.0f;
        this->m_turbulence[i] = 0.0f;
        this->m_force[i] = 0.0f;
    }
    this->m_flapTorque[0] = 0.0f;
    this->m_flapTorque[1] = 0.0f;
    this->m_wind[0] = 0.0f;
    this->m_wind[1] = 0.0f;
    this->m_windKnown = false;  // a reset starts with the wind as set
    this->m_battery = 100.0f;
    this->m_gustAccel = 0.0f;
    this->m_gustRemaining = 0.0f;
    this->m_onGround = true;
    this->m_contact = false;
    this->m_crashed = false;
    this->m_depletedSent = false;
    this->m_paused = false;
    this->m_rangeFault = SensorFault::NOMINAL;
    this->m_navFault = SensorFault::NOMINAL;
    this->m_navVisible = true;
    this->m_nextNav = 0.0;
    this->m_navSeq = 0;
    this->m_historyHead = 0;
    this->m_historyCount = 0;
    this->m_nextRecord = 0.0;
    this->m_nextImage = 0.0;
    this->recordSample();
    // Until the next measurement: on the pad, sensors invalid
    this->m_measured = MissionTestKit::HeliState();
    this->m_measured.set_battery(this->m_battery);
    this->m_measured.set_onGround(true);
}

void HeliSim ::restartSensors() {
    Fw::ParamValid valid;
    const U32 seed = this->paramGet_NOISE_SEED(valid);
    this->m_rng = (seed == 0) ? 1 : seed;
    // Every power on has its own biases (same NOISE_SEED, same biases)
    const F32 gyro = this->paramGet_GYRO_BIAS(valid);
    const F32 accel = this->paramGet_ACCEL_BIAS(valid);
    for (U32 i = 0; i < 3; i++) {
        this->m_gyroBias[i] = gyro * this->gaussian();
        this->m_accelBias[i] = accel * this->gaussian();
    }
    // The visual odometry starts from the pose known on the pad
    this->m_navcam.reset(this->m_x, this->m_y, this->m_yaw, seed * 2654435761u + 1u);
    this->m_nextNav = this->m_time;
    // At rest the accelerometers read the gravity, also in the latency buffer
    if (this->m_onGround) {
        this->m_force[0] = 0.0f;
        this->m_force[1] = 0.0f;
        this->m_force[2] = this->gravity();
        this->m_historyCount = 0;
        this->recordSample();
    }
}

void HeliSim ::regenerateTerrain() {
    Fw::ParamValid valid;
    const U32 seed = this->paramGet_TERRAIN_SEED(valid);
    const F32 sand = this->paramGet_TERRAIN_SAND(valid);
    const I32 rocks = this->paramGet_TERRAIN_ROCKS(valid);
    const F32 rockSize = this->paramGet_TERRAIN_ROCK_SIZE(valid);
    this->m_seedChanged = false;
    this->m_terrain.setRocks(rocks, static_cast<F64>(rockSize));
    this->m_terrain.generate(seed);
    this->m_terrain.setSand(static_cast<F64>(sand));
    if (this->m_onGround) {
        // The vehicle rests on the new terrain
        this->m_z = this->groundBelow();
    }
    this->writeTerrainTelemetry();
    this->log_ACTIVITY_HI_TerrainGenerated(seed, this->m_terrain.getRockCount());
}

F32 HeliSim ::groundBelow() const {
    return static_cast<F32>(this->m_terrain.height(this->m_x, this->m_y));
}

void HeliSim ::rotation(F32 m[9]) const {
    const F32 cr = std::cos(this->m_roll), sr = std::sin(this->m_roll);
    const F32 cp = std::cos(this->m_pitch), sp = std::sin(this->m_pitch);
    const F32 cy = std::cos(this->m_yaw), sy = std::sin(this->m_yaw);
    m[0] = cy * cp;
    m[1] = cy * sp * sr - sy * cr;
    m[2] = cy * sp * cr + sy * sr;
    m[3] = sy * cp;
    m[4] = sy * sp * sr + cy * cr;
    m[5] = sy * sp * cr - cy * sr;
    m[6] = -sp;
    m[7] = cp * sr;
    m[8] = cp * cr;
}

// ----------------------------------------------------------------------
// Environment and rotor models
// ----------------------------------------------------------------------

F32 HeliSim ::gravity() {
    Fw::ParamValid valid;
    return std::max(this->paramGet_GRAVITY(valid), 0.01f);
}

HeliSim::Air HeliSim ::air() {
    Fw::ParamValid valid;
    Air air;
    const F64 day = static_cast<F64>(std::max(this->paramGet_DAY_LENGTH(valid), 60.0f));
    const F64 hours = static_cast<F64>(this->paramGet_START_SOLAR_HOUR(valid)) + this->m_time / (day / 24.0);
    air.solarHour = static_cast<F32>(std::fmod(hours, 24.0));
    // Sinusoidal day/night cycle with the maximum at 15:00
    const F32 phase = 2.0f * PI * (air.solarHour - 9.0f) / 24.0f;
    air.temperature = this->paramGet_TEMP_MEAN(valid) + this->paramGet_TEMP_AMPLITUDE(valid) * std::sin(phase);
    air.temperature = std::max(air.temperature, 20.0f);
    // Ideal gas
    air.density = std::max(this->paramGet_SURFACE_PRESSURE(valid), 0.0f) /
                  (std::max(this->paramGet_GAS_CONSTANT(valid), 1.0f) * air.temperature);
    return air;
}

void HeliSim ::sunDirection(F32 solarHour, F32 direction[3]) {
    // Sunrise at 06:00 in the east, noon about 70 deg high towards the south, sunset at 18:00 in the west
    const F32 phi = PI * (solarHour - 6.0f) / 12.0f;
    const F32 elevation = std::sin(phi);
    F32 v[3] = {std::cos(phi), -0.45f * std::max(elevation, 0.0f) - 0.15f, std::max(elevation, -0.3f) * 1.1f};
    const F32 norm = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    for (U32 i = 0; i < 3; i++) {
        direction[i] = v[i] / norm;
    }
}

bool HeliSim ::quadcopter() {
    Fw::ParamValid valid;
    return this->paramGet_ROTOR_COUNT(valid) >= 4;
}

F32 HeliSim ::rotorArea() {
    Fw::ParamValid valid;
    const F32 radius = this->paramGet_ROTOR_RADIUS(valid);
    return (this->quadcopter() ? 4.0f : 2.0f) * PI * radius * radius;
}

F32 HeliSim ::rotorThrust(F32 omega, F32 density) {
    Fw::ParamValid valid;
    const F32 radius = this->paramGet_ROTOR_RADIUS(valid);
    const F32 tipSpeed = omega * radius;
    // Coaxial rotors: the lower rotor works in the wake of the upper one and loses part of its thrust
    // (the rotors of a quadcopter are side by side)
    const F32 coaxial = this->quadcopter() ? 1.0f : 1.0f - 0.5f * clamp(this->paramGet_COAXIAL_LOSS(valid), 0.0f, 1.0f);
    return coaxial * this->paramGet_THRUST_COEFF(valid) * density * this->rotorArea() * tipSpeed * tipSpeed;
}

F32 HeliSim ::rotorPower(F32 thrust, F32 omega, F32 density) {
    if (omega < 1.0f) {
        return 0.0f;
    }
    Fw::ParamValid valid;
    const F32 radius = this->paramGet_ROTOR_RADIUS(valid);
    const F32 area = this->rotorArea();
    const F32 tipSpeed = omega * radius;
    // Momentum theory (induced, with the coaxial interference) + blade profile drag at low Reynolds number
    // + avionics. No air, no induced flow (and no profile drag either).
    const F32 induced = (density > 1.0e-6f)
                            ? this->paramGet_INDUCED_POWER_FACTOR(valid) * this->paramGet_COAXIAL_POWER_FACTOR(valid) *
                                  std::pow(std::max(thrust, 0.0f), 1.5f) / std::sqrt(2.0f * density * area)
                            : 0.0f;
    const F32 profile = this->paramGet_PROFILE_POWER_COEFF(valid) * density * area * tipSpeed * tipSpeed * tipSpeed;
    return induced + profile + this->paramGet_AVIONICS_POWER(valid);
}

F32 HeliSim ::groundEffect(F32 agl) {
    Fw::ParamValid valid;
    // Cheeseman-Bennett: T_IGE / T_OGE = 1 / (1 - (R / 4z)^2), z the rotor height above the ground
    const F32 radius = this->paramGet_ROTOR_RADIUS(valid);
    const F32 z = std::max(agl, 0.0f) + this->paramGet_ROTOR_HEIGHT(valid);
    const F32 ratio = std::min(radius / (4.0f * std::max(z, 0.01f)), 0.55f);
    const F32 factor = 1.0f / (1.0f - ratio * ratio);
    return 1.0f + clamp(this->paramGet_GROUND_EFFECT(valid), 0.0f, 1.0f) * (factor - 1.0f);
}

void HeliSim ::windSetting(F32& wx, F32& wy) {
    Fw::ParamValid valid;
    const F32 windSpeed = this->paramGet_WIND_SPEED(valid);
    const F32 windDir = this->paramGet_WIND_DIRECTION(valid) / RAD_TO_DEG;
    wx = windSpeed * std::sin(windDir);
    wy = windSpeed * std::cos(windDir);
}

void HeliSim ::windVector(F32& wx, F32& wy, F32& wz) {
    // Steady wind: it follows a change of the setting in about WIND_CHANGE_TIME (see the step)
    if (this->m_windKnown) {
        wx = this->m_wind[0];
        wy = this->m_wind[1];
    } else {
        this->windSetting(wx, wy);
    }
    wx += this->m_turbulence[0];
    wy += this->m_turbulence[1];
    wz = this->m_turbulence[2];
}

// ----------------------------------------------------------------------
// Parameter hooks
// ----------------------------------------------------------------------

void HeliSim ::parametersLoaded() {
    this->regenerateTerrain();
    this->restartSensors();
    this->m_measured = this->measure();
    this->restartRecording();
}

void HeliSim ::parameterUpdated(FwPrmIdType id) {
    // Parameter commands are not serialized with the simulation step:
    // the new terrain is generated by the next step
    if ((id == PARAMID_TERRAIN_SEED) || (id == PARAMID_TERRAIN_SAND) || (id == PARAMID_TERRAIN_ROCKS) ||
        (id == PARAMID_TERRAIN_ROCK_SIZE)) {
        this->m_seedChanged = true;
    }
}

// ----------------------------------------------------------------------
// Handler implementations for typed input ports
// ----------------------------------------------------------------------

MissionTestKit::HeliState HeliSim ::step_handler(FwIndexType portNum,
                                      F32 thrust,
                                      F32 torqueRoll,
                                      F32 torquePitch,
                                      F32 torqueYaw,
                                      F32 dt,
                                      const MissionTestKit::FswStatus& status) {
    if (this->m_seedChanged) {
        this->regenerateTerrain();
    }
    this->m_fsw = status;
    // Color camera: a picture each time the flight software asks for one (its counter grows)
    if (status.get_photos() < this->m_photos) {
        this->m_photos = status.get_photos();  // (the flight software started again)
    }
    // (a picture for each request, at most MAX_PHOTOS_PER_STEP in one step: a counter that jumps far, e.g. a
    // flight software started again with an old count, does not freeze the step)
    for (U32 i = 0; (i < MAX_PHOTOS_PER_STEP) && (this->m_photos < status.get_photos()); i++) {
        this->m_photos++;
        this->takePhoto();
    }
    this->m_photos = std::max(this->m_photos, status.get_photos());

    if (not this->m_paused) {
        // (a step of at most MAX_STEP: the loop below stays bounded whatever dt is; not a number: no step)
        F32 remaining = (dt > 0.0f) ? std::min(dt, MAX_STEP) : 0.0f;
        this->m_contact = false;
        while (remaining > 1.0e-6f) {
            const F32 h = std::min(static_cast<F32>(INTEGRATION_STEP), remaining);
            this->integrate(thrust, torqueRoll, torquePitch, torqueYaw, h);
            remaining -= h;
        }
        this->m_measured = this->measure();
    }
    this->writeTelemetry();
    return this->m_measured;
}

void HeliSim ::integrate(F32 thrustCmd, F32 torqueRoll, F32 torquePitch, F32 torqueYaw, F32 h) {
    Fw::ParamValid valid;
    this->m_command[0] = thrustCmd;
    this->m_command[1] = torqueRoll;
    this->m_command[2] = torquePitch;
    this->m_command[3] = torqueYaw;
    const Air air = this->air();
    const F32 mass = this->paramGet_MASS(valid);
    const F32 g = this->gravity();
    const F32 hoverThrust = mass * g;

    // Rotor speed: the motor controller targets the speed giving the commanded thrust
    // out of ground effect in the current air, within the rotor limit, with a first-order lag
    const F32 maxOmega = this->paramGet_MAX_ROTOR_RPM(valid) * RPM_TO_RAD_S;
    F32 omegaCmd = 0.0f;
    const bool powered = (not this->m_crashed) && (this->m_battery > 0.0f);
    if (powered && (thrustCmd > 0.0f)) {
        const F32 perOmega2 = this->rotorThrust(1.0f, air.density);
        // Without air no speed gives thrust: the controller spins the rotors to the limit
        omegaCmd = (perOmega2 > 0.0f) ? std::min(std::sqrt(thrustCmd / perOmega2), maxOmega) : maxOmega;
    }
    const F32 motorTau = std::max(this->paramGet_MOTOR_TIME_CONSTANT(valid), h);
    // Close to the ground the rotor wake is pushed back: more thrust at the same speed
    this->m_groundEffect = this->groundEffect(this->m_z - this->groundBelow());
    F32 freeAirThrust = 0.0f;
    if (this->quadcopter()) {
        // Quadcopter: no swashplate, the attitude comes from the differences of thrust of the four rotors
        // (front, left, back, right on arms of ROTOR_ARM; front and back spin the other way of left and right,
        // their reaction torques turn the vehicle). The mixer shares the commanded thrust and torques among the
        // rotors; each rotor has its speed limit and its motor lag: the thrust and the torques obtained are
        // those of the rotors, not the commanded ones (a saturated rotor costs authority on every axis)
        const F32 arm = std::max(this->paramGet_ROTOR_ARM(valid), 0.05f);
        const F32 yawCoeff = std::max(this->paramGet_ROTOR_TORQUE_COEFF(valid), 1.0e-4f);
        const F32 quarter = std::max(thrustCmd, 0.0f) / 4.0f;
        const F32 wanted[4] = {
            quarter - torquePitch / (2.0f * arm) + torqueYaw / (4.0f * yawCoeff),  // front
            quarter + torqueRoll / (2.0f * arm) - torqueYaw / (4.0f * yawCoeff),   // left
            quarter + torquePitch / (2.0f * arm) + torqueYaw / (4.0f * yawCoeff),  // back
            quarter - torqueRoll / (2.0f * arm) - torqueYaw / (4.0f * yawCoeff),   // right
        };
        const F32 perRotor = this->rotorThrust(1.0f, air.density) / 4.0f;  // thrust of one rotor per (rad/s)^2
        F32 thrustOf[4];
        F32 sumSquares = 0.0f;
        for (U32 i = 0; i < 4; i++) {
            F32 cmd = 0.0f;
            if (powered && (thrustCmd > 0.0f)) {
                cmd =
                    (perRotor > 0.0f) ? std::min(std::sqrt(std::max(wanted[i], 0.0f) / perRotor), maxOmega) : maxOmega;
            }
            this->m_motorOmega[i] += (cmd - this->m_motorOmega[i]) * h / motorTau;
            thrustOf[i] = perRotor * this->m_motorOmega[i] * this->m_motorOmega[i];
            sumSquares += this->m_motorOmega[i] * this->m_motorOmega[i];
            freeAirThrust += thrustOf[i];
        }
        // (the speed shown and used for the power and the blade flapping: root mean square of the four)
        this->m_omega = std::sqrt(sumSquares / 4.0f);
        const F32 ge = this->m_groundEffect;
        this->m_torque[0] = arm * (thrustOf[1] - thrustOf[3]) * ge;
        this->m_torque[1] = arm * (thrustOf[2] - thrustOf[0]) * ge;
        this->m_torque[2] = yawCoeff * (thrustOf[0] + thrustOf[2] - thrustOf[1] - thrustOf[3]);
        this->m_thrust = freeAirThrust * ge;
    } else {
        this->m_omega += (omegaCmd - this->m_omega) * h / motorTau;
        freeAirThrust = this->rotorThrust(this->m_omega, air.density);
        this->m_thrust = freeAirThrust * this->m_groundEffect;

        // Control torques: the cyclic tilts the thrust, so the authority is proportional to the thrust
        // (CONTROL_TORQUE_ARM newton meters per newton), up to 1.5 times the hover thrust; swashplate servo lag
        const F32 authority =
            this->paramGet_CONTROL_TORQUE_ARM(valid) * clamp(this->m_thrust, 0.0f, 1.5f * hoverThrust);
        const F32 commanded[3] = {torqueRoll, torquePitch, torqueYaw};
        const F32 servoTau = std::max(this->paramGet_ACTUATOR_TIME_CONSTANT(valid), h);
        for (U32 i = 0; i < 3; i++) {
            const F32 target = powered ? clamp(commanded[i], -authority, authority) : 0.0f;
            this->m_torque[i] += (target - this->m_torque[i]) * h / servoTau;
        }
    }

    if (this->m_onGround) {
        // The ground holds the vehicle until the rotors overcome gravity
        if ((this->m_thrust > hoverThrust) && (not this->m_crashed)) {
            this->m_onGround = false;
            this->log_ACTIVITY_HI_Liftoff();
            this->recordEvent("Liftoff", "ACTIVITY_HI", "Liftoff detected");
        } else {
            this->holdOnGround();
        }
    }
    if (not this->m_onGround) {
        this->flightDynamics(air, h);
    }

    // Battery: electrical power of the rotors (the ground effect does not cost power) and avionics;
    // then the day of the vehicle: solar charging, heaters
    this->m_power = this->rotorPower(freeAirThrust, this->m_omega, air.density);
    const F32 capacity = std::max(this->paramGet_BATTERY_CAPACITY(valid), 0.1f);
    this->m_battery -= this->m_power * h / (capacity * 3600.0f) * 100.0f;
    this->updateEnergy(air, h);
    if (this->m_battery <= 0.0f) {
        this->m_battery = 0.0f;
        if (not this->m_depletedSent) {
            this->m_depletedSent = true;
            this->log_WARNING_HI_BatteryDepleted();
            this->recordEvent("BatteryDepleted", "WARNING_HI", "Battery depleted: rotors stopped");
        }
    }

    // Steady wind: a new setting is reached gradually (first-order lag), like a real change of the wind,
    // not as a step that no vehicle could follow
    F32 setX = 0.0f;
    F32 setY = 0.0f;
    this->windSetting(setX, setY);
    if (this->m_windKnown) {
        const F32 k = std::min(h / std::max(this->paramGet_WIND_CHANGE_TIME(valid), h), 1.0f);
        this->m_wind[0] += (setX - this->m_wind[0]) * k;
        this->m_wind[1] += (setY - this->m_wind[1]) * k;
    } else {
        this->m_wind[0] = setX;
        this->m_wind[1] = setY;
        this->m_windKnown = true;
    }

    // Turbulence: first-order Gauss-Markov process on each axis
    const F32 sigma = std::max(this->paramGet_TURBULENCE(valid), 0.0f);
    const F32 tc = std::max(this->paramGet_TURBULENCE_TIME(valid), 0.1f);
    const F32 sigmas[3] = {sigma, sigma, 0.5f * sigma};
    for (U32 i = 0; i < 3; i++) {
        this->m_turbulence[i] +=
            -this->m_turbulence[i] * h / tc + sigmas[i] * std::sqrt(2.0f * h / tc) * this->gaussian();
    }

    // Gyro biases wander slowly
    const F32 walk = this->paramGet_GYRO_BIAS_WALK(valid) * std::sqrt(h);
    for (U32 i = 0; i < 3; i++) {
        this->m_gyroBias[i] += walk * this->gaussian();
    }

    if (this->m_gustRemaining > 0.0f) {
        this->m_gustRemaining = std::max(this->m_gustRemaining - h, 0.0f);
    }
    this->m_time += static_cast<F64>(h);
    this->recordSample();
    this->recordFrame();
}

void HeliSim ::flightDynamics(const Air& air, F32 h) {
    Fw::ParamValid valid;
    const F32 mass = this->paramGet_MASS(valid);
    const F32 radius = this->paramGet_ROTOR_RADIUS(valid);
    const F32 area = this->rotorArea();
    const F32 g = this->gravity();
    F32 rot[9];
    this->rotation(rot);

    // Air speed of the vehicle (wind: steady component plus turbulence)
    F32 wx = 0.0f;
    F32 wy = 0.0f;
    F32 wz = 0.0f;
    this->windVector(wx, wy, wz);
    const F32 airWorld[3] = {this->m_vx - wx, this->m_vy - wy, this->m_vz - wz};
    F32 airBody[3];
    toBody(rot, airWorld, airBody);

    // Non-gravitational forces in the body frame (per unit mass): thrust along the body up axis...
    F32 forceBody[3] = {0.0f, 0.0f, this->m_thrust / mass};
    // ...rotor H-force: the blades flap back away from the air flow in the rotor plane
    const F32 tipSpeed = this->m_omega * radius;
    F32 hForce[2] = {0.0f, 0.0f};
    if (tipSpeed > 1.0f) {
        const F32 k = this->paramGet_ROTOR_DRAG_COEFF(valid) * this->m_thrust / tipSpeed;
        hForce[0] = -k * airBody[0];
        hForce[1] = -k * airBody[1];
        forceBody[0] += hForce[0] / mass;
        forceBody[1] += hForce[1] / mass;
    }
    // The H-force acts at the rotor hubs, above the center of mass: it also tilts the vehicle
    const F32 arm = this->paramGet_FLAP_MOMENT_ARM(valid);
    this->m_flapTorque[0] = -arm * hForce[1];
    this->m_flapTorque[1] = arm * hForce[0];
    F32 force[3];
    toWorld(rot, forceBody, force);

    // Vertical damping from the rotor inflow (momentum theory)
    if ((this->m_thrust > 0.01f) && (air.density > 1.0e-6f)) {
        const F32 inducedSpeed = std::sqrt(this->m_thrust / (2.0f * air.density * area));
        force[2] -= this->m_thrust / (2.0f * inducedSpeed * mass) * airWorld[2];
    }
    // Fuselage drag
    const F32 airSpeed = std::sqrt(airWorld[0] * airWorld[0] + airWorld[1] * airWorld[1] + airWorld[2] * airWorld[2]);
    const F32 body = 0.5f * air.density * this->paramGet_BODY_DRAG_AREA(valid) * airSpeed / mass;
    for (U32 i = 0; i < 3; i++) {
        force[i] -= body * airWorld[i];
    }
    // Gust injected by command
    if (this->m_gustRemaining > 0.0f) {
        force[2] += this->m_gustAccel;
    }
    // What the accelerometers measure: all the forces except gravity, in the body frame
    toBody(rot, force, this->m_force);

    // Rotation: Euler equations with diagonal inertia; servo torques, rotor flapping and
    // the residual yaw torque of the imperfectly balanced coaxial rotors
    const F32 ixy = std::max(this->paramGet_INERTIA_XY(valid), 1.0e-4f);
    const F32 iz = std::max(this->paramGet_INERTIA_Z(valid), 1.0e-4f);
    const F32 tx = this->m_torque[0] + this->m_flapTorque[0];
    const F32 ty = this->m_torque[1] + this->m_flapTorque[1];
    const F32 tz = this->m_torque[2] + this->paramGet_YAW_IMBALANCE(valid) * this->m_thrust;
    const F32 pDot = (tx - this->m_q * this->m_r * (iz - ixy)) / ixy;
    const F32 qDot = (ty - this->m_r * this->m_p * (ixy - iz)) / ixy;
    const F32 rDot = tz / iz;
    this->m_p += pDot * h;
    this->m_q += qDot * h;
    this->m_r += rDot * h;
    // Euler angle kinematics
    const F32 cr = std::cos(this->m_roll), sr = std::sin(this->m_roll);
    const F32 cp = std::cos(this->m_pitch);
    const F32 tp = std::tan(this->m_pitch);
    const F32 rollDot = this->m_p + (this->m_q * sr + this->m_r * cr) * tp;
    const F32 pitchDot = this->m_q * cr - this->m_r * sr;
    const F32 yawDot = (this->m_q * sr + this->m_r * cr) / std::max(cp, 0.05f);
    this->m_roll = wrapAngle(this->m_roll + rollDot * h);
    this->m_pitch = clamp(this->m_pitch + pitchDot * h, -1.5f, 1.5f);
    this->m_yaw = wrapAngle(this->m_yaw + yawDot * h);

    // Translation (semi-implicit Euler)
    this->m_vx += force[0] * h;
    this->m_vy += force[1] * h;
    this->m_vz += (force[2] - g) * h;
    this->m_x += this->m_vx * h;
    this->m_y += this->m_vy * h;
    this->m_z += this->m_vz * h;

    const F64 ground = this->m_terrain.height(this->m_x, this->m_y);
    if (static_cast<F64>(this->m_z) <= ground) {
        this->touchdown(ground);
    }
}

void HeliSim ::holdOnGround() {
    this->m_vx = 0.0f;
    this->m_vy = 0.0f;
    this->m_vz = 0.0f;
    this->m_roll = 0.0f;
    this->m_pitch = 0.0f;
    this->m_p = 0.0f;
    this->m_q = 0.0f;
    this->m_r = 0.0f;
    this->m_flapTorque[0] = 0.0f;
    this->m_flapTorque[1] = 0.0f;
    // The ground pushes up: the accelerometers read the gravity
    this->m_force[0] = 0.0f;
    this->m_force[1] = 0.0f;
    this->m_force[2] = this->gravity();
}

void HeliSim ::touchdown(F64 groundHeight) {
    Fw::ParamValid valid;
    const F32 crashSpeed = this->paramGet_CRASH_SPEED(valid);
    const F32 maxSlope = this->paramGet_MAX_SLOPE(valid);
    const F32 maxContactSpeed = this->paramGet_MAX_CONTACT_SPEED(valid);
    const F32 impactSpeed = std::max(-this->m_vz, 0.0f);
    const F32 contactSpeed = std::sqrt(this->m_vx * this->m_vx + this->m_vy * this->m_vy);
    const F32 slope = static_cast<F32>(this->m_terrain.slopeDeg(this->m_x, this->m_y));
    const F32 tilt = std::acos(clamp(std::cos(this->m_roll) * std::cos(this->m_pitch), -1.0f, 1.0f)) * RAD_TO_DEG;

    this->m_z = static_cast<F32>(groundHeight);
    this->holdOnGround();
    this->m_onGround = true;
    this->m_contact = true;
    this->tlmWrite_LastTouchdownSpeed(impactSpeed);

    if (impactSpeed > crashSpeed) {
        this->crash(CrashReason::HARD_LANDING, impactSpeed, crashSpeed);
    } else if (contactSpeed > maxContactSpeed) {
        this->crash(CrashReason::OBSTACLE_COLLISION, contactSpeed, maxContactSpeed);
    } else if (slope + tilt > maxSlope) {
        this->crash(CrashReason::TIP_OVER, slope + tilt, maxSlope);
    } else {
        this->log_ACTIVITY_HI_Touchdown(impactSpeed, slope);
        char text[96];
        Fw::stringFormat(text, sizeof(text), "Touchdown at %.2f m/s on a %.1f deg slope", static_cast<F64>(impactSpeed),
                         static_cast<F64>(slope));
        this->recordEvent("Touchdown", "ACTIVITY_HI", text);
    }
}

void HeliSim ::crash(CrashReason::T reason, F32 value, F32 limit) {
    this->m_crashed = true;
    this->log_WARNING_HI_Crash(reason, value, limit);
    const char* cause = (reason == CrashReason::HARD_LANDING)         ? "HARD_LANDING"
                        : (reason == CrashReason::OBSTACLE_COLLISION) ? "OBSTACLE_COLLISION"
                        : (reason == CrashReason::FROZEN)             ? "FROZEN"
                                                                      : "TIP_OVER";
    char text[96];
    Fw::stringFormat(text, sizeof(text), "CRASH (%s): %.2f exceeds limit %.2f", cause, static_cast<F64>(value),
                     static_cast<F64>(limit));
    this->recordEvent("Crash", "WARNING_HI", text);
}

// ----------------------------------------------------------------------
// Sensors
// ----------------------------------------------------------------------

void HeliSim ::recordSample() {
    FW_ASSERT(this->m_historyHead < HISTORY_SIZE, static_cast<FwAssertArgType>(this->m_historyHead));
    Sample& sample = this->m_history[this->m_historyHead];
    sample.time = this->m_time;
    sample.x = this->m_x;
    sample.y = this->m_y;
    sample.vx = this->m_vx;
    sample.vy = this->m_vy;
    sample.vz = this->m_vz;
    sample.agl = this->m_z - this->groundBelow();
    sample.roll = this->m_roll;
    sample.pitch = this->m_pitch;
    sample.yaw = this->m_yaw;
    sample.p = this->m_p;
    sample.q = this->m_q;
    sample.r = this->m_r;
    for (U32 i = 0; i < 3; i++) {
        sample.force[i] = this->m_force[i];
    }
    this->m_historyHead = (this->m_historyHead + 1) % HISTORY_SIZE;
    this->m_historyCount = std::min(this->m_historyCount + 1, HISTORY_SIZE);
}

F32 HeliSim ::gyroBias(U32 axis, F32 imuTemperature) {
    Fw::ParamValid valid;
    // The bias also changes with the temperature (cold Mars nights)
    const F32 coefficient = this->paramGet_GYRO_TEMP_COEFF(valid);
    const F32 sign[3] = {1.0f, -0.6f, 0.8f};
    return this->m_gyroBias[axis] + sign[axis] * coefficient * (imuTemperature - 20.0f);
}

MissionTestKit::HeliState HeliSim ::measure() {
    Fw::ParamValid valid;
    // Sensor latency: pick the true state of SENSOR_DELAY seconds ago
    const F32 delay = std::max(this->paramGet_SENSOR_DELAY(valid), 0.0f);
    U32 lag = static_cast<U32>(delay / INTEGRATION_STEP + 0.5f);
    FW_ASSERT((this->m_historyCount > 0) && (this->m_historyCount <= HISTORY_SIZE),
              static_cast<FwAssertArgType>(this->m_historyCount));
    lag = std::min(lag, this->m_historyCount - 1);
    const Sample& s = this->m_history[(this->m_historyHead + HISTORY_SIZE - 1 - lag) % HISTORY_SIZE];

    const Air air = this->air();
    MissionTestKit::HeliState state = this->m_measured;
    state.set_sampleTime(s.time);

    // IMU: gyros with bias (turn-on value, random walk, temperature) and noise; accelerometers
    // measuring the specific force with bias and noise
    const F32 imuTemperature = air.temperature - 273.15f + this->paramGet_IMU_HEATING(valid);
    const F32 gyroNoise = this->paramGet_IMU_NOISE(valid);
    const F32 accelNoise = this->paramGet_ACCEL_NOISE(valid);
    state.set_imuTemperature(imuTemperature);
    // Air data: pressure and temperature sensors with the known composition of the atmosphere (1% error),
    // on the vehicles that have them (AIR_DATA_SENSOR; Ingenuity had none)
    const bool airData = (this->paramGet_AIR_DATA_SENSOR(valid) != 0);
    state.set_airDensityValid(airData);
    state.set_airDensity(airData ? std::max(air.density * (1.0f + 0.01f * this->gaussian()), 0.0f) : 0.0f);
    state.set_gyroX(s.p + this->gyroBias(0, imuTemperature) + gyroNoise * this->gaussian());
    state.set_gyroY(s.q + this->gyroBias(1, imuTemperature) + gyroNoise * this->gaussian());
    state.set_gyroZ(s.r + this->gyroBias(2, imuTemperature) + gyroNoise * this->gaussian());
    state.set_accelX(s.force[0] + this->m_accelBias[0] + accelNoise * this->gaussian());
    state.set_accelY(s.force[1] + this->m_accelBias[1] + accelNoise * this->gaussian());
    state.set_accelZ(s.force[2] + this->m_accelBias[2] + accelNoise * this->gaussian());

    // Laser rangefinder along the body axis: it measures the slant range when tilted
    const F32 dust = std::max(this->paramGet_DUST_OPACITY(valid), 0.0f);
    const F32 tiltCos = std::max(std::cos(s.roll) * std::cos(s.pitch), 0.5f);
    const F32 sensorHeight = this->paramGet_SENSOR_HEIGHT(valid);
    const F32 slant = (std::max(s.agl, 0.0f) + sensorHeight) / tiltCos - sensorHeight;
    const bool rangeValid = (this->m_rangeFault != SensorFault::DROPOUT) && (slant <= this->paramGet_MAX_RANGE(valid));
    state.set_rangeValid(rangeValid);
    if (rangeValid) {
        const F32 rangeNoise = this->paramGet_RANGE_NOISE(valid);
        const F32 sigma =
            rangeNoise * (1.0f + 0.2f * dust) * ((this->m_rangeFault == SensorFault::NOISY) ? 10.0f : 1.0f);
        state.set_range(std::max(slant + sigma * this->gaussian(), 0.0f));
    }

    // Sun sensor: on the ground (at rest, level) the direction of the sun and the ephemeris of the local time
    // give the absolute heading, which the flight software uses to align its heading before a takeoff.
    // Only in daylight (sun above 5 deg) and through a thin enough dust, on the vehicles that have one
    // (SUN_SENSOR; Ingenuity had none: its heading came from the ground team)
    F32 sun[3];
    sunDirection(air.solarHour, sun);
    const bool sunFix = (this->paramGet_SUN_SENSOR(valid) != 0) && this->m_onGround &&
                        (sun[2] > SUN_SENSOR_MIN_ELEVATION) && (dust < this->paramGet_SUN_SENSOR_MAX_DUST(valid));
    state.set_sunHeadingValid(sunFix);
    if (sunFix) {
        state.set_sunHeading(wrapAngle(s.yaw + this->paramGet_SUN_SENSOR_NOISE(valid) / RAD_TO_DEG * this->gaussian()));
    }

    // Navigation camera at its own frame rate
    if (this->m_time + 1.0e-9 >= this->m_nextNav) {
        this->m_nextNav = std::max(this->m_nextNav + static_cast<F64>(this->paramGet_NAV_PERIOD(valid)), this->m_time);
        this->runNavCamera(s, state);
    }

    state.set_battery(this->m_battery);
    // Leg contact switches: a touchdown is reported even if the vehicle bounced off within the step
    state.set_onGround(this->m_onGround || this->m_contact);
    state.set_crashed(this->m_crashed);
    return state;
}

void HeliSim ::runNavCamera(const Sample& s, MissionTestKit::HeliState& state) {
    Fw::ParamValid valid;
    this->m_navSeq++;
    state.set_navSeq(this->m_navSeq);

    const Air air = this->air();
    const F32 dust = std::max(this->paramGet_DUST_OPACITY(valid), 0.0f);
    const F32 hoverThrust = this->paramGet_MASS(valid) * this->gravity();
    NavCamera::Scene scene;
    scene.x = static_cast<F64>(s.x);
    scene.y = static_cast<F64>(s.y);
    const F32 sensorHeight = this->paramGet_SENSOR_HEIGHT(valid);
    scene.height = std::max(s.agl, 0.0f) + sensorHeight;
    scene.yaw = s.yaw;
    sunDirection(air.solarHour, scene.sunDirection);
    // Dust in the air washes out the picture; close to the ground the rotors raise a cloud of it
    const bool brownout = (s.agl < this->paramGet_BROWNOUT_HEIGHT(valid)) && (this->m_thrust > 0.3f * hoverThrust) &&
                          (air.density > 1.0e-6f);
    scene.contrast = std::exp(-0.6f * dust) * (brownout ? 0.06f : 1.0f);
    scene.noise = this->paramGet_NAVCAM_NOISE(valid) * ((this->m_navFault == SensorFault::NOISY) ? 6.0f : 1.0f);

    const F32 period = this->paramGet_NAV_PERIOD(valid);
    const F32 range = state.get_rangeValid() ? state.get_range() + sensorHeight : 0.0f;
    bool navValid = false;
    if (this->m_navFault != SensorFault::DROPOUT) {
        const NavCamera::Output out =
            this->m_navcam.update(this->m_terrain, scene, range, state.get_rangeValid(), period,
                                  this->paramGet_NAV_MIN_FEATURES(valid), this->paramGet_NAV_FEATURE_THRESHOLD(valid));
        navValid = out.valid;
        state.set_navFeatures(out.tracked);
        if (out.valid) {
            state.set_x(out.x);
            state.set_y(out.y);
            state.set_vx(out.vx);
            state.set_vy(out.vy);
            state.set_navYaw(out.yaw);
        }
        // Otherwise the last solution is repeated, flagged as invalid
    } else {
        // Camera off: after the fault the odometry restarts from a fresh picture
        this->m_navcam.invalidate();
        state.set_navFeatures(0);
    }
    state.set_navValid(navValid);
    if (navValid != this->m_navVisible) {
        this->m_navVisible = navValid;
        this->log_ACTIVITY_LO_NavcamVisibility(navValid, state.get_navFeatures(), dust);
        char text[112];
        Fw::stringFormat(
            text, sizeof(text), "Navigation camera ground visibility %s (%u features tracked, dust opacity %.2f)",
            navValid ? "true" : "false", static_cast<unsigned int>(state.get_navFeatures()), static_cast<F64>(dust));
        // Recorded only in an open recording: on its own this event does not start a recording
        if (this->m_recordFile.isOpen()) {
            this->recordEvent("NavcamVisibility", "ACTIVITY_LO", text);
        }
    }
}

F32 HeliSim ::uniform() {
    // xorshift32
    U32 x = this->m_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    this->m_rng = x;
    return (static_cast<F32>(x >> 8) + 1.0f) / 16777216.0f;
}

F32 HeliSim ::gaussian() {
    // Box-Muller
    const F32 u1 = this->uniform();
    const F32 u2 = this->uniform();
    return std::sqrt(-2.0f * std::log(u1)) * std::cos(2.0f * PI * u2);
}

// ----------------------------------------------------------------------
// Flight recorder
// ----------------------------------------------------------------------

void HeliSim ::closeRecording() {
    this->restartRecording();
}

void HeliSim ::restartRecording() {
    this->m_recordFile.close();
    this->m_recordFailed = false;
    this->m_recordPath[0] = '\0';
    this->m_nextRecord = this->m_time;
    this->m_nextImage = this->m_time;
}

template <typename Line>
void HeliSim ::recordWrite(const Line& line) {
    // A line that did not fit its buffer is dropped rather than written truncated
    if ((not this->m_recordFile.isOpen()) || line.overflowed()) {
        return;
    }
    FwSizeType size = line.size();
    const Os::File::Status status = this->m_recordFile.write(reinterpret_cast<const U8*>(line.get()), size);
    if ((status != Os::File::OP_OK) || (size != line.size())) {
        // Disk full or file removed: stop recording this session
        this->m_recordFile.close();
        this->m_recordFailed = true;
    }
}

bool HeliSim ::openRecording() {
    if (this->m_recordFile.isOpen()) {
        return true;
    }
    if (this->m_recordFailed) {
        return false;
    }
    // Ground-side settings of the simulator (no F Prime service for the process environment)
    const char* directory = std::getenv(RECORD_DIR_ENV);
    if ((directory == nullptr) || (directory[0] == '\0')) {
        // Recording disabled (unit tests, plain runs)
        this->m_recordFailed = true;
        return false;
    }
    const char* images = std::getenv(RECORD_IMAGES_ENV);
    this->m_recordImages = (images == nullptr) || (std::strcmp(images, "0") != 0);
    Fw::ParamValid valid;
    // Wall-clock date of the session, for the file name (F Prime time is the simulation time)
    const std::time_t now = std::time(nullptr);
    std::tm local;
    localtime_r(&now, &local);
    char stamp[32];
    char created[32];
    std::strftime(stamp, sizeof(stamp), "%Y%m%d-%H%M%S", &local);
    std::strftime(created, sizeof(created), "%Y-%m-%dT%H:%M:%S", &local);
    this->m_recordCount++;
    const char* forced = std::getenv(RECORD_NAME_ENV);
    Fw::FormatStatus status = Fw::FormatStatus::SUCCESS;
    if ((forced != nullptr) && (forced[0] != '\0')) {
        status = Fw::stringFormat(this->m_recordPath, sizeof(this->m_recordPath), "%s/%s", directory, forced);
    } else {
        status = Fw::stringFormat(this->m_recordPath, sizeof(this->m_recordPath), "%s/%s-seed%u-%03u.jsonl", directory,
                                  stamp, static_cast<unsigned int>(this->m_terrain.getSeed()),
                                  static_cast<unsigned int>(this->m_recordCount % 1000));
    }
    // A truncated path could point to another file: no recording rather than a wrong one
    const bool opened =
        (status == Fw::FormatStatus::SUCCESS) &&
        (this->m_recordFile.open(this->m_recordPath, Os::File::OPEN_CREATE, Os::File::OVERWRITE) == Os::File::OP_OK);
    if (not opened) {
        this->m_recordFile.close();
        this->m_recordFailed = true;
        this->m_recordPath[0] = '\0';
        return false;
    }

    // Header: session settings, then the names of the frame values
    FrameLine header;
    header.text(
        "{\"meta\":{\"version\":4,\"created\":\"%s\",\"seed\":%u,\"sand\":%.2f,\"rockSetting\":%d,\"rockSize\":%.2f,"
        "\"noiseSeed\":%u,\"rocks\":%u,\"period\":%.3f,"
        "\"startTime\":%.3f,\"startSolarHour\":%.2f,\"windSpeed\":%.2f,\"windDirection\":%.1f,\"turbulence\":%.2f,"
        "\"dust\":%.2f,\"pressure\":%.1f,\"tempMean\":%.1f,\"mass\":%.3f,\"sensorDelay\":%.3f,\"maxSlope\":%.1f,"
        "\"crashSpeed\":%.2f,\"gravity\":%.3f,\"gasConstant\":%.2f,\"tempAmplitude\":%.1f,\"dayLength\":%.0f,"
        "\"imageSize\":%u,\"cameraFov\":%.4f},\"fields\":[",
        created, static_cast<unsigned int>(this->m_terrain.getSeed()), this->m_terrain.getSand(),
        static_cast<int>(this->paramGet_TERRAIN_ROCKS(valid)),
        static_cast<F64>(std::min(std::max(this->paramGet_TERRAIN_ROCK_SIZE(valid), 0.2f), 3.0f)),
        static_cast<unsigned int>(this->paramGet_NOISE_SEED(valid)),
        static_cast<unsigned int>(this->m_terrain.getRockCount()), RECORD_PERIOD, this->m_time,
        static_cast<F64>(this->paramGet_START_SOLAR_HOUR(valid)), static_cast<F64>(this->paramGet_WIND_SPEED(valid)),
        static_cast<F64>(this->paramGet_WIND_DIRECTION(valid)), static_cast<F64>(this->paramGet_TURBULENCE(valid)),
        static_cast<F64>(this->paramGet_DUST_OPACITY(valid)), static_cast<F64>(this->paramGet_SURFACE_PRESSURE(valid)),
        static_cast<F64>(this->paramGet_TEMP_MEAN(valid)), static_cast<F64>(this->paramGet_MASS(valid)),
        static_cast<F64>(this->paramGet_SENSOR_DELAY(valid)), static_cast<F64>(this->paramGet_MAX_SLOPE(valid)),
        static_cast<F64>(this->paramGet_CRASH_SPEED(valid)), static_cast<F64>(this->gravity()),
        static_cast<F64>(this->paramGet_GAS_CONSTANT(valid)), static_cast<F64>(this->paramGet_TEMP_AMPLITUDE(valid)),
        static_cast<F64>(this->paramGet_DAY_LENGTH(valid)), static_cast<unsigned int>(NavCamera::SIZE),
        static_cast<F64>(NavCamera::FOV));
    const U32 fields = static_cast<U32>(sizeof(RECORD_FIELDS) / sizeof(RECORD_FIELDS[0]));
    for (U32 i = 0; i < fields; i++) {
        header.text("%s\"%s\"", (i == 0) ? "" : ",", RECORD_FIELDS[i]);
    }
    header.text("]}\n");
    this->recordWrite(header);
    // The rocks placed before this session (the last ones of the terrain), so that the replay shows them
    const U32 total = this->m_terrain.getRockCount();
    for (U32 i = total - this->m_terrain.getPlacedRockCount(); i < total; i++) {
        const Terrain::Rock& rock = this->m_terrain.getRock(i);
        this->recordRock(static_cast<F32>(rock.x), static_cast<F32>(rock.y), static_cast<F32>(rock.radius),
                         static_cast<F32>(rock.height));
    }
    return this->m_recordFile.isOpen();
}

void HeliSim ::recordFrame() {
    // Fixed 20 Hz grid (the F32 integration step does not add up exactly)
    if (this->m_time + 1.0e-6 < this->m_nextRecord) {
        return;
    }
    this->m_nextRecord = std::max(this->m_nextRecord + RECORD_PERIOD, this->m_time);
    // Only activity is recorded: a vehicle resting on the pad with the rotors stopped is not
    if ((not this->recordingActive()) || (not this->openRecording())) {
        return;
    }
    Fw::ParamValid valid;
    const Air air = this->air();
    F32 wx = 0.0f;
    F32 wy = 0.0f;
    F32 wz = 0.0f;
    this->windVector(wx, wy, wz);
    const Fw::Time now = this->getTime();
    const F32 ground = this->groundBelow();
    const F32 maxThrust = this->rotorThrust(this->paramGet_MAX_ROTOR_RPM(valid) * RPM_TO_RAD_S, air.density);
    const F32 imuTemperature = air.temperature - 273.15f + this->paramGet_IMU_HEATING(valid);
    const MissionTestKit::HeliState& m = this->m_measured;
    const MissionTestKit::FswStatus& f = this->m_fsw;

    FrameLine line;
    line.text("[");
    // True state
    line.number(this->m_time, 3);
    line.number(static_cast<F64>(now.getSeconds()) + static_cast<F64>(now.getUSeconds()) * 1.0e-6, 6);
    line.number(static_cast<F64>(this->m_x), 3);
    line.number(static_cast<F64>(this->m_y), 3);
    line.number(static_cast<F64>(this->m_z), 3);
    line.number(static_cast<F64>(this->m_z - ground), 3);
    line.number(static_cast<F64>(ground), 3);
    line.number(static_cast<F64>(this->m_vx), 3);
    line.number(static_cast<F64>(this->m_vy), 3);
    line.number(static_cast<F64>(this->m_vz), 3);
    line.number(static_cast<F64>(this->m_roll * RAD_TO_DEG), 2);
    line.number(static_cast<F64>(this->m_pitch * RAD_TO_DEG), 2);
    line.number(static_cast<F64>(this->m_yaw * RAD_TO_DEG), 2);
    line.number(static_cast<F64>(this->m_p * RAD_TO_DEG), 2);
    line.number(static_cast<F64>(this->m_q * RAD_TO_DEG), 2);
    line.number(static_cast<F64>(this->m_r * RAD_TO_DEG), 2);
    // Rotors and commands
    line.number(static_cast<F64>(this->m_omega / RPM_TO_RAD_S), 0);
    line.number(static_cast<F64>(this->m_thrust), 3);
    line.number(static_cast<F64>(maxThrust), 3);
    line.number(static_cast<F64>(this->m_command[0]), 3);
    line.number(static_cast<F64>(this->m_command[1]), 4);
    line.number(static_cast<F64>(this->m_command[2]), 4);
    line.number(static_cast<F64>(this->m_command[3]), 4);
    line.number(static_cast<F64>(this->m_groundEffect), 4);
    line.number(static_cast<F64>(this->m_flapTorque[0]), 4);
    line.number(static_cast<F64>(this->m_flapTorque[1]), 4);
    line.number(static_cast<F64>(this->m_power), 1);
    line.number(static_cast<F64>(this->m_battery), 2);
    // Environment
    line.number(static_cast<F64>(air.solarHour), 3);
    line.number(static_cast<F64>(air.temperature - 273.15f), 1);
    line.number(static_cast<F64>(air.density), 5);
    line.number(static_cast<F64>(wx), 2);
    line.number(static_cast<F64>(wy), 2);
    line.number(static_cast<F64>(wz), 2);
    line.number(static_cast<F64>((this->m_gustRemaining > 0.0f) ? this->m_gustAccel : 0.0f), 2);
    line.number(static_cast<F64>(this->paramGet_DUST_OPACITY(valid)), 2);
    // Sensors
    line.number(static_cast<F64>(m.get_range()), 3);
    line.flag(m.get_rangeValid());
    line.number(static_cast<F64>(m.get_x()), 3);
    line.number(static_cast<F64>(m.get_y()), 3);
    line.number(static_cast<F64>(m.get_navYaw() * RAD_TO_DEG), 2);
    line.flag(m.get_navValid());
    line.number(static_cast<F64>(m.get_navFeatures()), 0);
    line.number(static_cast<F64>(imuTemperature), 1);
    line.number(static_cast<F64>(this->gyroBias(0, imuTemperature) * RAD_TO_DEG), 4);
    line.number(static_cast<F64>(this->gyroBias(1, imuTemperature) * RAD_TO_DEG), 4);
    line.number(static_cast<F64>(this->gyroBias(2, imuTemperature) * RAD_TO_DEG), 4);
    // Contact
    line.flag(this->m_onGround);
    line.flag(this->m_crashed);
    // Flight software
    line.number(static_cast<F64>(f.get_mode()), 0);
    line.number(static_cast<F64>(f.get_roll() * RAD_TO_DEG), 2);
    line.number(static_cast<F64>(f.get_pitch() * RAD_TO_DEG), 2);
    line.number(static_cast<F64>(f.get_yaw() * RAD_TO_DEG), 2);
    line.number(static_cast<F64>(f.get_x()), 3);
    line.number(static_cast<F64>(f.get_y()), 3);
    line.number(static_cast<F64>(f.get_agl()), 3);
    line.number(static_cast<F64>(f.get_vz()), 3);
    line.number(static_cast<F64>(f.get_gyroBiasX() * RAD_TO_DEG), 4);
    line.number(static_cast<F64>(f.get_gyroBiasY() * RAD_TO_DEG), 4);
    line.number(static_cast<F64>(f.get_gyroBiasZ() * RAD_TO_DEG), 4);
    // Energy and heat
    line.number(static_cast<F64>(this->m_solarPower), 2);
    line.number(static_cast<F64>(this->m_heaterPower), 1);
    line.number(static_cast<F64>(this->m_elecTemp), 1);
    line.text("]\n");
    this->recordWrite(line);

    if (this->m_recordImages && (this->m_time + 1.0e-6 >= this->m_nextImage)) {
        this->m_nextImage = std::max(this->m_nextImage + IMAGE_RECORD_PERIOD, this->m_time);
        this->recordImage();
    }
}

void HeliSim ::recordImage() {
    U32 count = 0;
    const F32* points = this->m_navcam.getTracked(count);
    FW_ASSERT(count <= NavCamera::MAX_FEATURES, static_cast<FwAssertArgType>(count));
    ImageLine line;
    line.text("{\"navcam\":\"");
    line.base64(this->m_navcam.getImage(), NavCamera::SIZE * NavCamera::SIZE);
    line.text("\",\"t\":%.3f,\"valid\":%d,\"features\":[", this->m_time, this->m_measured.get_navValid() ? 1 : 0);
    for (U32 i = 0; i < count; i++) {
        line.text("%s[%.1f,%.1f]", (i == 0) ? "" : ",", static_cast<F64>(points[2 * i]),
                  static_cast<F64>(points[2 * i + 1]));
    }
    line.text("]}\n");
    this->recordWrite(line);
}

F32 HeliSim ::sunlightOnGround(const Air& air) {
    Fw::ParamValid valid;
    F32 sun[3];
    sunDirection(air.solarHour, sun);
    const F32 elevation = sun[2];
    if (elevation <= 0.0f) {
        return 0.0f;
    }
    // The dust takes exp(-tau / sin(elevation)) of the direct light; it scatters about 40% of what it takes
    // forward, to the ground (Mars: a diffuse sky)
    const F32 tau = std::max(this->paramGet_DUST_OPACITY(valid), 0.0f);
    const F32 direct = std::exp(-tau / std::max(elevation, 0.05f));
    return std::max(this->paramGet_SOLAR_FLUX(valid), 0.0f) * elevation * (direct + 0.4f * (1.0f - direct));
}

void HeliSim ::updateEnergy(const Air& air, F32 h) {
    Fw::ParamValid valid;
    const F32 capacity = std::max(this->paramGet_BATTERY_CAPACITY(valid), 0.1f);
    // Solar panel (horizontal, on top of the vehicle)
    this->m_solarPower = this->m_crashed ? 0.0f
                                         : std::max(this->paramGet_SOLAR_PANEL_AREA(valid), 0.0f) *
                                               clamp(this->paramGet_SOLAR_PANEL_EFFICIENCY(valid), 0.0f, 1.0f) *
                                               this->sunlightOnGround(air);
    // Heaters: a thermostat, while the battery has energy
    const bool energy = this->m_battery > 0.0f;
    this->m_heaterPower =
        (energy && (not this->m_crashed) && (this->m_elecTemp < this->paramGet_HEATER_SETPOINT(valid)))
            ? std::max(this->paramGet_HEATER_POWER(valid), 0.0f)
            : 0.0f;
    // Warm box of the electronics: heaters, half of the avionics power while the rotors spin, losses to the air
    const F32 avionics = (this->m_omega > 1.0f) ? 0.5f * this->paramGet_AVIONICS_POWER(valid) : 0.0f;
    const F32 airC = air.temperature - 273.15f;
    const F32 loss = std::max(this->paramGet_THERMAL_CONDUCTANCE(valid), 0.0f) * (this->m_elecTemp - airC);
    this->m_elecTemp +=
        (this->m_heaterPower + avionics - loss) * h / std::max(this->paramGet_THERMAL_CAPACITY(valid), 1.0f);
    // Battery: charged by the panel, drawn by the heaters
    this->m_battery += (this->m_solarPower - this->m_heaterPower) * h / (capacity * 3600.0f) * 100.0f;
    this->m_battery = std::min(this->m_battery, 100.0f);
    // Too cold: the electronics and the battery are damaged
    const F32 minTemp = this->paramGet_ELECTRONICS_MIN_TEMP(valid);
    if ((not this->m_crashed) && (this->m_elecTemp < minTemp)) {
        this->log_WARNING_HI_ElectronicsFrozen(this->m_elecTemp);
        this->crash(CrashReason::FROZEN, this->m_elecTemp, minTemp);
    }
}

void HeliSim ::takePhoto() {
    // The picture itself is rendered on the ground from the true pose kept in the recording
    // (the terrain, the light and the dust of that moment are all in the recording)
    const F32 agl = this->m_z - this->groundBelow();
    const F32 heading = this->m_yaw * RAD_TO_DEG;
    this->log_ACTIVITY_HI_PhotoTaken(this->m_photos, this->m_x, this->m_y, agl, heading);
    char text[160];
    Fw::stringFormat(text, sizeof(text),
                     "Color camera: picture %u at (%.1f, %.1f), %.1f m above the ground, heading %.0f deg",
                     static_cast<unsigned int>(this->m_photos), static_cast<F64>(this->m_x),
                     static_cast<F64>(this->m_y), static_cast<F64>(agl), static_cast<F64>(heading));
    this->recordEvent("PhotoTaken", "ACTIVITY_HI", text);
}

void HeliSim ::recordEvent(const char* name, const char* severity, const char* text) {
    if (not this->openRecording()) {
        return;
    }
    const Fw::Time now = this->getTime();
    FrameLine line;
    line.text("{\"event\":\"%s\",\"severity\":\"%s\",\"t\":%.3f,\"fsw\":%.6f,\"text\":\"%s\"}\n", name, severity,
              this->m_time, static_cast<F64>(now.getSeconds()) + static_cast<F64>(now.getUSeconds()) * 1.0e-6, text);
    this->recordWrite(line);
}

// ----------------------------------------------------------------------
// Telemetry
// ----------------------------------------------------------------------

void HeliSim ::writeTelemetry() {
    Fw::ParamValid valid;
    const Air air = this->air();
    const F32 ground = this->groundBelow();
    F32 wx = 0.0f;
    F32 wy = 0.0f;
    F32 wz = 0.0f;
    this->windVector(wx, wy, wz);
    F32 heading = std::atan2(wx, wy) * RAD_TO_DEG;
    if (heading < 0.0f) {
        heading += 360.0f;
    }
    const F32 imuTemperature = air.temperature - 273.15f + this->paramGet_IMU_HEATING(valid);

    this->tlmWrite_SimTime(this->m_time);
    this->tlmWrite_Paused(this->m_paused);
    this->tlmWrite_PosX(this->m_x);
    this->tlmWrite_PosY(this->m_y);
    this->tlmWrite_Altitude(this->m_z);
    this->tlmWrite_Agl(this->m_z - ground);
    this->tlmWrite_TerrainHeight(ground);
    this->tlmWrite_VerticalSpeed(this->m_vz);
    this->tlmWrite_GroundSpeed(std::sqrt(this->m_vx * this->m_vx + this->m_vy * this->m_vy));
    this->tlmWrite_Roll(this->m_roll * RAD_TO_DEG);
    this->tlmWrite_Pitch(this->m_pitch * RAD_TO_DEG);
    this->tlmWrite_Yaw(this->m_yaw * RAD_TO_DEG);
    this->tlmWrite_Battery(this->m_battery);
    this->tlmWrite_SolarPower(this->m_solarPower);
    this->tlmWrite_HeaterPower(this->m_heaterPower);
    this->tlmWrite_ElectronicsTemp(this->m_elecTemp);
    this->tlmWrite_Power(this->m_power);
    this->tlmWrite_RotorSpeed(this->m_omega / RPM_TO_RAD_S);
    this->tlmWrite_Thrust(this->m_thrust);
    this->tlmWrite_MaxThrust(this->rotorThrust(this->paramGet_MAX_ROTOR_RPM(valid) * RPM_TO_RAD_S, air.density));
    this->tlmWrite_Gravity(this->gravity());
    this->tlmWrite_SolarTime(air.solarHour);
    this->tlmWrite_AirTemperature(air.temperature - 273.15f);
    this->tlmWrite_AirDensity(air.density);
    this->tlmWrite_WindSpeed(std::sqrt(wx * wx + wy * wy));
    this->tlmWrite_WindDirection(heading);
    this->tlmWrite_Gust((this->m_gustRemaining > 0.0f) ? this->m_gustAccel : 0.0f);
    this->tlmWrite_DustOpacity(this->paramGet_DUST_OPACITY(valid));
    this->tlmWrite_MeasuredRange(this->m_measured.get_range());
    this->tlmWrite_RangeValid(this->m_measured.get_rangeValid());
    this->tlmWrite_NavValid(this->m_measured.get_navValid());
    this->tlmWrite_RangefinderFault(this->m_rangeFault);
    this->tlmWrite_NavcamFault(this->m_navFault);
    this->tlmWrite_NavFeatures(this->m_measured.get_navFeatures());
    this->tlmWrite_GroundEffect(this->m_groundEffect);
    this->tlmWrite_ImuTemperature(imuTemperature);
    this->tlmWrite_GyroBiasX(this->gyroBias(0, imuTemperature) * RAD_TO_DEG);
    this->tlmWrite_GyroBiasY(this->gyroBias(1, imuTemperature) * RAD_TO_DEG);
    this->tlmWrite_GyroBiasZ(this->gyroBias(2, imuTemperature) * RAD_TO_DEG);
    this->writeTerrainTelemetry();
}

void HeliSim ::writeTerrainTelemetry() {
    // Every tick: a ground system that connects later must still know which terrain is simulated
    Fw::ParamValid valid;
    const I32 rocks = this->paramGet_TERRAIN_ROCKS(valid);
    this->tlmWrite_TerrainSeed(this->m_terrain.getSeed());
    this->tlmWrite_TerrainSand(static_cast<F32>(this->m_terrain.getSand()));
    this->tlmWrite_TerrainRocks((rocks < 0) ? Terrain::ROCKS_FROM_SEED
                                            : std::min(rocks, static_cast<I32>(Terrain::MAX_GENERATED_ROCKS)));
    this->tlmWrite_TerrainRockSize(std::min(std::max(this->paramGet_TERRAIN_ROCK_SIZE(valid), 0.2f), 3.0f));
    this->tlmWrite_PlacedRocks(this->m_terrain.getPlacedRockCount());
}

// ----------------------------------------------------------------------
// Handler implementations for commands
// ----------------------------------------------------------------------

void HeliSim ::SIM_RESET_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->resetState();
    this->regenerateTerrain();
    this->restartSensors();
    this->m_measured = this->measure();
    this->restartRecording();
    this->log_ACTIVITY_HI_SimReset();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void HeliSim ::SIM_PAUSE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->m_paused = true;
    this->tlmWrite_Paused(true);
    this->log_ACTIVITY_HI_SimPaused(this->m_time);
    this->recordEvent("SimPaused", "ACTIVITY_HI", "Simulation paused");
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void HeliSim ::SIM_RESUME_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->m_paused = false;
    this->tlmWrite_Paused(false);
    this->log_ACTIVITY_HI_SimResumed(this->m_time);
    this->recordEvent("SimResumed", "ACTIVITY_HI", "Simulation resumed");
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void HeliSim ::SIM_WAIT_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 hours) {
    // On the ground with the rotors stopped: only the slow processes of the day go on (Sun, temperature,
    // solar charging, heaters, gyro bias walk), in steps of WAIT_STEP seconds
    if ((not this->m_onGround) || (this->m_omega > 1.0f) || (not(hours > 0.0f)) || (hours > 48.0f)) {
        this->log_WARNING_LO_WaitRefused(hours);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    Fw::ParamValid valid;
    // Hours of local time: 1/24 of the day of the world (Mars: 24 h 40 min)
    const F64 hour = static_cast<F64>(std::max(this->paramGet_DAY_LENGTH(valid), 60.0f)) / 24.0;
    const F64 end = this->m_time + static_cast<F64>(hours) * hour;
    F32 minTemp = this->m_elecTemp;
    // (bounded: at most 48 hours of the longest day in steps of WAIT_STEP, whatever the parameters)
    for (U32 step = 0; (step < MAX_WAIT_STEPS) && (this->m_time < end); step++) {
        const F32 h = static_cast<F32>(std::min(static_cast<F64>(WAIT_STEP), end - this->m_time));
        this->m_time += static_cast<F64>(h);
        this->updateEnergy(this->air(), h);
        minTemp = std::min(minTemp, this->m_elecTemp);
        const F32 walk = this->paramGet_GYRO_BIAS_WALK(valid) * std::sqrt(h);
        for (U32 i = 0; i < 3; i++) {
            this->m_gyroBias[i] += walk * this->gaussian();
        }
        if (this->m_crashed) {
            break;
        }
    }
    // The wind is at its setting by now, the gust is over, the sensors see the new moment
    this->windSetting(this->m_wind[0], this->m_wind[1]);
    this->m_gustRemaining = 0.0f;
    this->recordSample();
    this->m_measured = this->measure();
    const Air air = this->air();
    this->log_ACTIVITY_HI_WaitDone(hours, air.solarHour, this->m_battery, minTemp);
    char text[128];
    Fw::stringFormat(text, sizeof(text),
                     "%.1f h went by: local time %.2f h, battery %.1f%%, electronics at least %.1f degC",
                     static_cast<F64>(hours), static_cast<F64>(air.solarHour), static_cast<F64>(this->m_battery),
                     static_cast<F64>(minTemp));
    this->recordEvent("WaitDone", "ACTIVITY_HI", text);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void HeliSim ::SIM_SET_BATTERY_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 level) {
    if ((level < 0.0f) || (level > 100.0f)) {
        this->log_WARNING_LO_SimInvalidArgument(level);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    this->m_battery = level;
    this->m_depletedSent = false;
    this->log_ACTIVITY_HI_BatteryForced(level);
    char text[64];
    Fw::stringFormat(text, sizeof(text), "Battery level forced to %.1f%%", static_cast<F64>(level));
    this->recordEvent("BatteryForced", "ACTIVITY_HI", text);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void HeliSim ::SIM_WIND_GUST_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 accel, F32 duration) {
    if (duration <= 0.0f) {
        this->log_WARNING_LO_SimInvalidArgument(duration);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    this->m_gustAccel = accel;
    this->m_gustRemaining = duration;
    this->log_ACTIVITY_HI_GustStarted(accel, duration);
    char text[64];
    Fw::stringFormat(text, sizeof(text), "Wind gust %.2f m/s^2 for %.1f s", static_cast<F64>(accel),
                     static_cast<F64>(duration));
    this->recordEvent("GustStarted", "ACTIVITY_HI", text);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void HeliSim ::SIM_SENSOR_FAULT_cmdHandler(FwOpcodeType opCode,
                                           U32 cmdSeq,
                                           const MissionTestKit::SensorId& sensor,
                                           const MissionTestKit::SensorFault& fault) {
    if (sensor == SensorId::RANGEFINDER) {
        this->m_rangeFault = fault;
    } else {
        this->m_navFault = fault;
    }
    this->log_WARNING_LO_SensorFaultInjected(sensor, fault);
    const char* faultName = (fault == SensorFault::NOMINAL) ? "NOMINAL"
                            : (fault == SensorFault::NOISY) ? "NOISY"
                                                            : "DROPOUT";
    char text[64];
    Fw::stringFormat(text, sizeof(text), "Sensor %s now %s",
                     (sensor == SensorId::RANGEFINDER) ? "RANGEFINDER" : "NAVCAM", faultName);
    this->recordEvent("SensorFaultInjected", "WARNING_LO", text);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void HeliSim ::SIM_SET_POSITION_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 x, F32 y) {
    if ((std::fabs(x) > MAP_LIMIT) || (std::fabs(y) > MAP_LIMIT)) {
        this->log_WARNING_LO_SimInvalidArgument((std::fabs(x) > MAP_LIMIT) ? x : y);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    const F32 agl = this->m_z - this->groundBelow();
    this->m_x = x;
    this->m_y = y;
    this->m_vx = 0.0f;
    this->m_vy = 0.0f;
    this->m_z = this->groundBelow() + (this->m_onGround ? 0.0f : agl);
    // The sensors see the new position immediately (no fake motion through the latency buffer)
    this->m_historyCount = 0;
    this->recordSample();
    Fw::ParamValid valid;
    this->m_navcam.reset(x, y, this->m_yaw, this->paramGet_NOISE_SEED(valid) * 2654435761u + this->m_navSeq);
    this->m_nextNav = this->m_time;
    this->log_ACTIVITY_HI_PositionForced(x, y);
    char text[64];
    Fw::stringFormat(text, sizeof(text), "Vehicle moved to (%.2f, %.2f)", static_cast<F64>(x), static_cast<F64>(y));
    this->recordEvent("PositionForced", "ACTIVITY_HI", text);
    if (this->m_onGround && (not this->m_crashed)) {
        // Placed on a steep slope the vehicle tips over
        const F32 maxSlope = this->paramGet_MAX_SLOPE(valid);
        const F32 slope = static_cast<F32>(this->m_terrain.slopeDeg(x, y));
        if (slope > maxSlope) {
            this->crash(CrashReason::TIP_OVER, slope, maxSlope);
        }
    }
    this->m_measured = this->measure();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void HeliSim ::SIM_PLACE_ROCK_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 x, F32 y, F32 radius, F32 height) {
    F32 invalid = 0.0f;
    bool ok = true;
    if ((std::fabs(x) > MAP_LIMIT) || (std::fabs(y) > MAP_LIMIT)) {
        ok = false;
        invalid = (std::fabs(x) > MAP_LIMIT) ? x : y;
    } else if ((radius < MIN_ROCK_RADIUS) || (radius > MAX_ROCK_RADIUS)) {
        ok = false;
        invalid = radius;
    } else if ((height < MIN_ROCK_HEIGHT) || (height > MAX_ROCK_HEIGHT)) {
        ok = false;
        invalid = height;
    } else {
        // Not under the vehicle (it would end up inside the rock)
        const F32 dx = x - this->m_x;
        const F32 dy = y - this->m_y;
        if (std::sqrt(dx * dx + dy * dy) < radius + ROCK_VEHICLE_CLEARANCE) {
            ok = false;
            invalid = radius;
        }
    }
    if (ok and not this->m_terrain.placeRock(x, y, radius, height)) {
        ok = false;
        invalid = static_cast<F32>(Terrain::MAX_PLACED_ROCKS);
    }
    if (not ok) {
        this->log_WARNING_LO_SimInvalidArgument(invalid);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    this->tlmWrite_PlacedRocks(this->m_terrain.getPlacedRockCount());
    this->log_ACTIVITY_HI_RockPlaced(x, y, radius, height);
    if (this->recordingActive()) {
        this->recordRock(x, y, radius, height);
    } else {
        // Vehicle at rest: the recording of the last flight is closed, the next one starts with the rocks
        this->restartRecording();
    }
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void HeliSim ::SIM_CLEAR_ROCKS_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    const U32 count = this->m_terrain.getPlacedRockCount();
    this->m_terrain.clearPlacedRocks();
    this->tlmWrite_PlacedRocks(0);
    this->log_ACTIVITY_HI_RocksCleared(count);
    char text[64];
    Fw::stringFormat(text, sizeof(text), "%u placed rocks removed", static_cast<unsigned int>(count));
    if (this->recordingActive()) {
        this->recordEvent("RocksCleared", "ACTIVITY_HI", text);
    } else {
        this->restartRecording();
    }
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

bool HeliSim ::recordingActive() const {
    // Only activity is recorded: a vehicle resting on the ground with the rotors stopped is not
    return (not this->m_onGround) || (this->m_omega > 1.0f) || (this->m_command[0] > 0.0f);
}

void HeliSim ::recordRock(F32 x, F32 y, F32 radius, F32 height) {
    // Same text as the RockPlaced event: the dashboard rebuilds the placed rocks of a replay from it
    char text[96];
    Fw::stringFormat(text, sizeof(text), "Rock placed at (%.1f, %.1f): radius %.1f m, height %.1f m",
                     static_cast<F64>(x), static_cast<F64>(y), static_cast<F64>(radius), static_cast<F64>(height));
    this->recordEvent("RockPlaced", "ACTIVITY_HI", text);
}

}  // namespace MissionTestKit
