// ======================================================================
// \title  RoverSim.cpp
// \brief  cpp file for the simulated Mars rover
//
// Kinematic skid-steered rover on the procedural terrain: the wheels are commanded in speed, the
// ground decides how much of their turn becomes motion (slip on sand and slopes, digging in, rocks that
// block); the body follows the ground (pitch and roll from the terrain under the wheels) and rolls over
// beyond a tilt limit. Frames: world East-North-Up, body Forward-Left-Up.
// ======================================================================

#include "MissionTestKit/RoverSim/RoverSim.hpp"
#include "MissionTestKit/Recorder/RecordLine.hpp"

#include <Fw/Types/Assert.hpp>
#include <Fw/Types/format.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <ctime>

namespace MissionTestKit {

constexpr F32 RoverSim::INTEGRATION_STEP;
constexpr F32 RoverSim::MAX_STEP;
constexpr F64 RoverSim::RECORD_PERIOD;
constexpr F32 RoverSim::MAP_LIMIT;
constexpr F32 RoverSim::NO_HAZARD;

namespace {
constexpr F32 PI = 3.14159265358979f;
constexpr F32 RAD_TO_DEG = 180.0f / PI;

F32 clamp(F32 value, F32 low, F32 high) {
    return std::min(std::max(value, low), high);
}

F32 wrapAngle(F32 angle) {
    // Whole turns removed at once, no loop: bounded for any input (an infinite angle gives NaN)
    angle = std::remainder(angle, 2.0f * PI);
    return (angle <= -PI) ? angle + 2.0f * PI : angle;
}

//! Names of the values of a recorded frame, in the order they are written (the fields shared with the
//! helicopter keep their names: the dashboard replays both)
const char* const RECORD_FIELDS[] = {
    "t",     "fsw", "x",    "y",    "z",     "agl",    "ground",  "vx",     "vy",       "vz",      "roll",
    "pitch", "yaw", "p",    "q",    "r",     "power",  "battery", "solar",  "onGround", "crashed", "mode",
    "eX",    "eY",  "eYaw", "slip", "eSlip", "hazard", "onSand",  "wheelL", "wheelR",
};

using FrameLine = RecordLine<2048>;
}  // namespace

// ----------------------------------------------------------------------
// Construction
// ----------------------------------------------------------------------

RoverSim ::RoverSim(const char* const compName)
    : RoverSimComponentBase(compName),
      m_terrain(1),
      m_rng(11),
      m_terrainChanged(false),
      m_time(0.0),
      m_paused(false),
      m_x(0.0f),
      m_y(0.0f),
      m_z(0.0f),
      m_yaw(0.0f),
      m_roll(0.0f),
      m_pitch(0.0f),
      m_speed(0.0f),
      m_turnRate(0.0f),
      m_slip(0.0f),
      m_blocked(false),
      m_blockedSent(false),
      m_crashed(false),
      m_battery(100.0f),
      m_power(0.0f),
      m_gyroBias(0.0f),
      m_voFailed(false),
      m_hazcamFailed(false),
      m_nextVo(0.0),
      m_voSeq(0),
      m_voValid(false),
      m_measured(),
      m_status(),
      m_recordFailed(false),
      m_recordCount(0),
      m_nextRecord(0.0),
      m_lastMotion(-1.0e9) {
    this->m_wheel[0] = 0.0f;
    this->m_wheel[1] = 0.0f;
    for (U32 i = 0; i < 3; i++) {
        this->m_vo[i] = 0.0f;
        this->m_voLast[i] = 0.0f;
    }
    this->m_recordPath[0] = '\0';
}

RoverSim ::~RoverSim() {
    this->m_recordFile.close();
}

RoverSim::Truth RoverSim ::getTruth() const {
    Truth t;
    t.time = this->m_time;
    t.x = this->m_x;
    t.y = this->m_y;
    t.z = this->m_z;
    t.yaw = this->m_yaw;
    t.roll = this->m_roll;
    t.pitch = this->m_pitch;
    t.speed = this->m_speed;
    t.slip = this->m_slip;
    t.onSand = this->onSand();
    t.blocked = this->m_blocked;
    t.crashed = this->m_crashed;
    t.battery = this->m_battery;
    return t;
}

const Terrain& RoverSim ::getTerrain() const {
    return this->m_terrain;
}

const char* RoverSim ::getRecordingPath() const {
    return this->m_recordPath;
}

// ----------------------------------------------------------------------
// Parameters
// ----------------------------------------------------------------------

void RoverSim ::parametersLoaded() {
    this->regenerateTerrain();
    this->resetState();
}

void RoverSim ::parameterUpdated(FwPrmIdType id) {
    // A new terrain at the next step (parameter commands are not serialized with the step)
    if ((id == PARAMID_TERRAIN_SEED) || (id == PARAMID_TERRAIN_SAND) || (id == PARAMID_TERRAIN_ROCKS) ||
        (id == PARAMID_TERRAIN_ROCK_SIZE)) {
        this->m_terrainChanged = true;
    }
}

void RoverSim ::regenerateTerrain() {
    Fw::ParamValid valid;
    const U32 seed = this->paramGet_TERRAIN_SEED(valid);
    this->m_terrainChanged = false;
    this->m_terrain.setRocks(this->paramGet_TERRAIN_ROCKS(valid),
                             static_cast<F64>(this->paramGet_TERRAIN_ROCK_SIZE(valid)));
    this->m_terrain.generate(seed);
    this->m_terrain.setSand(static_cast<F64>(this->paramGet_TERRAIN_SAND(valid)));
    this->settleOnTerrain();
    this->writeTerrainTelemetry();
    this->log_ACTIVITY_LO_TerrainGenerated(seed, this->m_terrain.getRockCount());
}

void RoverSim ::resetState() {
    Fw::ParamValid valid;
    this->m_time = 0.0;
    // The landing site of the rover (the origin, or beside the helicopter pad when they travel together)
    this->m_x = clamp(this->paramGet_START_X(valid), -MAP_LIMIT, MAP_LIMIT);
    this->m_y = clamp(this->paramGet_START_Y(valid), -MAP_LIMIT, MAP_LIMIT);
    this->m_yaw = 0.0f;
    this->m_speed = 0.0f;
    this->m_turnRate = 0.0f;
    this->m_slip = 0.0f;
    this->m_blocked = false;
    this->m_blockedSent = false;
    this->m_crashed = false;
    this->m_battery = 100.0f;
    this->m_power = 0.0f;
    this->m_wheel[0] = 0.0f;
    this->m_wheel[1] = 0.0f;
    this->m_rng = std::max(this->paramGet_NOISE_SEED(valid), 1u);
    this->m_gyroBias = this->paramGet_GYRO_BIAS(valid) * this->gaussian();
    this->m_voSeq = 0;
    this->m_voValid = false;
    this->m_nextVo = 0.0;
    // (the visual odometry measures from the start pose)
    for (U32 i = 0; i < 3; i++) {
        this->m_vo[i] = 0.0f;
    }
    this->m_voLast[0] = this->m_x;
    this->m_voLast[1] = this->m_y;
    this->m_voLast[2] = this->m_yaw;
    this->m_status = MissionTestKit::RoverStatus();
    this->settleOnTerrain();
    this->restartRecording();
    this->m_measured = this->measure();
}

// ----------------------------------------------------------------------
// Physics
// ----------------------------------------------------------------------

void RoverSim ::settleOnTerrain() {
    Fw::ParamValid valid;
    // The wheels rest on the ground: pitch from the ground under the front and the rear wheels, roll from the
    // ground under the left and the right ones
    const F32 half = 0.5f * std::max(this->paramGet_WHEELBASE(valid), 0.5f);
    const F32 side = 0.5f * std::max(this->paramGet_TRACK_WIDTH(valid), 0.5f);
    const F32 c = std::cos(this->m_yaw), s = std::sin(this->m_yaw);
    const F64 front = this->m_terrain.height(this->m_x + c * half, this->m_y + s * half);
    const F64 rear = this->m_terrain.height(this->m_x - c * half, this->m_y - s * half);
    const F64 left = this->m_terrain.height(this->m_x - s * side, this->m_y + c * side);
    const F64 right = this->m_terrain.height(this->m_x + s * side, this->m_y - c * side);
    this->m_pitch = std::atan2(static_cast<F32>(front - rear), 2.0f * half);
    this->m_roll = std::atan2(static_cast<F32>(right - left), 2.0f * side);
    this->m_z = static_cast<F32>(0.25 * (front + rear + left + right));
}

F32 RoverSim ::blockingRock(F32 x, F32 y) const {
    Fw::ParamValid valid;
    const F32 clearance = const_cast<RoverSim*>(this)->paramGet_GROUND_CLEARANCE(valid);
    F32 highest = 0.0f;
    for (U32 i = 0; i < this->m_terrain.getRockCount(); i++) {
        const Terrain::Rock& r = this->m_terrain.getRock(i);
        const F64 d = std::hypot(static_cast<F64>(x) - r.x, static_cast<F64>(y) - r.y);
        // Its height at that distance from the center (the profile of Terrain::height)
        if (d < r.radius) {
            const F64 local = r.height * (1.0 - (d * d) / (r.radius * r.radius));
            if (local > static_cast<F64>(clearance)) {
                highest = std::max(highest, static_cast<F32>(r.height));
            }
        }
    }
    return highest;
}

bool RoverSim ::onSand() const {
    Fw::ParamValid valid;
    return this->m_terrain.roughness(this->m_x, this->m_y) <
           static_cast<F64>(const_cast<RoverSim*>(this)->paramGet_VO_MIN_TEXTURE(valid));
}

void RoverSim ::integrate(F32 wheelLeft, F32 wheelRight, F32 h) {
    Fw::ParamValid valid;
    const F32 maxSpeed = std::max(this->paramGet_MAX_WHEEL_SPEED(valid), 0.01f);
    const bool powered = (not this->m_crashed) && (this->m_battery > 0.0f);
    const F32 wl = powered ? clamp(wheelLeft, -maxSpeed, maxSpeed) : 0.0f;
    const F32 wr = powered ? clamp(wheelRight, -maxSpeed, maxSpeed) : 0.0f;
    const F32 track = std::max(this->paramGet_TRACK_WIDTH(valid), 0.5f);
    const F32 commanded = 0.5f * (wl + wr);
    const F32 turn = (wr - wl) / track;

    // Slip: the share of the turn of the wheels that does not move the rover. Firm ground or sand, more
    // uphill; on sand too steep the wheels dig in; against a high rock they spin
    const bool sand = this->onSand();
    const F32 uphill = std::max(((commanded >= 0.0f) ? 1.0f : -1.0f) * this->m_pitch * RAD_TO_DEG, 0.0f);
    F32 slip = (sand ? this->paramGet_SLIP_SAND(valid) : this->paramGet_SLIP_FIRM(valid)) +
               this->paramGet_SLIP_PER_DEG(valid) * uphill;
    if (sand && (uphill > this->paramGet_SINK_SLOPE(valid))) {
        slip = 1.0f;
    }
    // A rock higher than the ground clearance under the front (driving forward) or the rear (backward)
    const F32 half = 0.5f * std::max(this->paramGet_WHEELBASE(valid), 0.5f);
    const F32 c = std::cos(this->m_yaw), s = std::sin(this->m_yaw);
    const F32 dir = (commanded >= 0.0f) ? 1.0f : -1.0f;
    const F32 ahead = half + 0.4f;  // (the wheels reach a little beyond the axles)
    const F32 rock = (std::fabs(commanded) > 1.0e-4f)
                         ? this->blockingRock(this->m_x + dir * c * ahead, this->m_y + dir * s * ahead)
                         : 0.0f;
    this->m_blocked = rock > 0.0f;
    if (this->m_blocked) {
        slip = 1.0f;
        if (not this->m_blockedSent) {
            this->m_blockedSent = true;
            this->log_WARNING_LO_Blocked(rock);
            char text[96];
            Fw::stringFormat(text, sizeof(text), "Rover blocked by a rock %.2f m high: the wheels spin",
                             static_cast<F64>(rock));
            this->recordEvent("Blocked", "WARNING_LO", text);
        }
    } else {
        this->m_blockedSent = false;
    }
    this->m_slip = clamp(slip, 0.0f, 1.0f);
    this->m_speed = commanded * (1.0f - this->m_slip);
    // Turning in place also slips, less (the wheels scrub sideways anyway)
    this->m_turnRate = turn * (1.0f - 0.5f * this->m_slip);

    // Motion, then the body on the ground under it
    const F32 nx = this->m_x + this->m_speed * std::cos(this->m_yaw) * h;
    const F32 ny = this->m_y + this->m_speed * std::sin(this->m_yaw) * h;
    this->m_x = clamp(nx, -MAP_LIMIT, MAP_LIMIT);
    this->m_y = clamp(ny, -MAP_LIMIT, MAP_LIMIT);
    this->m_yaw = wrapAngle(this->m_yaw + this->m_turnRate * h);
    this->settleOnTerrain();
    // Wheel odometry: the turn of the wheels, slip included (it over-reports on sand)
    const F32 noise = this->paramGet_ODOMETRY_NOISE(valid);
    this->m_wheel[0] += wl * h * (1.0f + noise * this->gaussian());
    this->m_wheel[1] += wr * h * (1.0f + noise * this->gaussian());

    // Roll-over beyond the tilt limit
    const F32 tilt = std::acos(clamp(std::cos(this->m_roll) * std::cos(this->m_pitch), -1.0f, 1.0f)) * RAD_TO_DEG;
    if ((not this->m_crashed) && (tilt > this->paramGet_ROLLOVER_TILT(valid))) {
        this->m_crashed = true;
        this->m_speed = 0.0f;
        this->m_turnRate = 0.0f;
        this->log_WARNING_HI_Rollover(tilt);
        char text[64];
        Fw::stringFormat(text, sizeof(text), "ROLL-OVER at %.1f deg: rover lost", static_cast<F64>(tilt));
        this->recordEvent("Rollover", "WARNING_HI", text);
    }

    // Energy: avionics always, the motors with their speed (more uphill), the RTG day and night
    const F32 effort = (std::fabs(wl) + std::fabs(wr)) / (2.0f * maxSpeed);
    const F32 climb = 1.0f + 0.05f * uphill;
    this->m_power =
        powered ? this->paramGet_AVIONICS_POWER(valid) + this->paramGet_DRIVE_POWER(valid) * effort * climb : 0.0f;
    const F32 capacity = std::max(this->paramGet_BATTERY_CAPACITY(valid), 1.0f);
    this->m_battery += (this->paramGet_RTG_POWER(valid) - this->m_power) * h / (capacity * 3600.0f) * 100.0f;
    this->m_battery = clamp(this->m_battery, 0.0f, 100.0f);

    if ((std::fabs(this->m_speed) > 1.0e-4f) || (std::fabs(this->m_turnRate) > 1.0e-4f) || (effort > 0.0f)) {
        this->m_lastMotion = this->m_time;
    }
    this->m_time += static_cast<F64>(h);
    this->recordFrame();
}

F32 RoverSim ::hazardAhead() const {
    Fw::ParamValid valid;
    RoverSim* self = const_cast<RoverSim*>(this);
    const F32 range = self->paramGet_HAZCAM_RANGE(valid);
    const F32 halfFov = self->paramGet_HAZCAM_HALF_FOV(valid) / RAD_TO_DEG;
    const F32 minHeight = self->paramGet_HAZARD_ROCK_HEIGHT(valid);
    const F32 front = 0.5f * std::max(self->paramGet_WHEELBASE(valid), 0.5f);
    const F32 c = std::cos(this->m_yaw), s = std::sin(this->m_yaw);
    // The cameras look forward from the front of the rover
    const F32 cx = this->m_x + c * front, cy = this->m_y + s * front;
    F32 nearest = NO_HAZARD;
    for (U32 i = 0; i < this->m_terrain.getRockCount(); i++) {
        const Terrain::Rock& r = this->m_terrain.getRock(i);
        if (r.height < static_cast<F64>(minHeight)) {
            continue;
        }
        const F32 dx = static_cast<F32>(r.x) - cx, dy = static_cast<F32>(r.y) - cy;
        const F32 along = c * dx + s * dy;
        const F32 across = -s * dx + c * dy;
        // Distance to the edge of the rock, if the rock is in the field of view (its edge counts)
        const F32 edge = std::sqrt(dx * dx + dy * dy) - static_cast<F32>(r.radius);
        const F32 bearing = std::atan2(std::fabs(across) - static_cast<F32>(r.radius) * 0.7f, along);
        if ((along > -static_cast<F32>(r.radius)) && (bearing < halfFov) && (edge < range)) {
            nearest = std::min(nearest, std::max(edge, 0.0f));
        }
    }
    return nearest;
}

F32 RoverSim ::solarHour() {
    Fw::ParamValid valid;
    const F64 day = static_cast<F64>(std::max(this->paramGet_DAY_LENGTH(valid), 60.0f));
    const F64 hours = static_cast<F64>(this->paramGet_START_SOLAR_HOUR(valid)) + this->m_time / (day / 24.0);
    return static_cast<F32>(std::fmod(hours, 24.0));
}

MissionTestKit::RoverState RoverSim ::measure() {
    Fw::ParamValid valid;
    MissionTestKit::RoverState m = this->m_measured;
    m.set_sampleTime(this->m_time);
    const F32 g = this->paramGet_GRAVITY(valid);
    // IMU: yaw rate with its bias, the gravity seen in the tilted body (at the low speeds of a rover)
    m.set_gyroZ(this->m_turnRate + this->m_gyroBias + this->paramGet_GYRO_NOISE(valid) * this->gaussian());
    const F32 an = this->paramGet_ACCEL_NOISE(valid);
    m.set_accelX(g * std::sin(this->m_pitch) + an * this->gaussian());
    m.set_accelY(-g * std::sin(this->m_roll) * std::cos(this->m_pitch) + an * this->gaussian());
    m.set_accelZ(g * std::cos(this->m_roll) * std::cos(this->m_pitch) + an * this->gaussian());
    m.set_wheelLeft(this->m_wheel[0]);
    m.set_wheelRight(this->m_wheel[1]);
    // Visual odometry at its period: the motion since the last solution with an error growing with the
    // distance; no features on smooth sand or with the cameras failed
    if (this->m_time + 1.0e-9 >= this->m_nextVo) {
        this->m_nextVo = this->m_time + static_cast<F64>(std::max(this->paramGet_VO_PERIOD(valid), 0.1f));
        const bool valid2 = (not this->m_voFailed) && (not this->onSand());
        if (valid2) {
            const F32 dx = this->m_x - this->m_voLast[0], dy = this->m_y - this->m_voLast[1];
            const F32 dist = std::sqrt(dx * dx + dy * dy);
            const F32 err = this->paramGet_VO_NOISE(valid) * dist;
            this->m_vo[0] += dx + err * this->gaussian();
            this->m_vo[1] += dy + err * this->gaussian();
            this->m_vo[2] = wrapAngle(this->m_vo[2] + wrapAngle(this->m_yaw - this->m_voLast[2]) +
                                      0.002f * dist * this->gaussian());
        }
        this->m_voLast[0] = this->m_x;
        this->m_voLast[1] = this->m_y;
        this->m_voLast[2] = this->m_yaw;
        this->m_voValid = valid2;
        this->m_voSeq++;
        m.set_voSeq(this->m_voSeq);
        m.set_voValid(valid2);
        m.set_voX(this->m_vo[0]);
        m.set_voY(this->m_vo[1]);
        m.set_voYaw(this->m_vo[2]);
    }
    m.set_hazardRange(this->m_hazcamFailed ? NO_HAZARD : this->hazardAhead());
    // Sun sensor: at rest, in daylight (6 to 18 h, sun above about 5 deg), through thin dust
    const F32 hour = this->solarHour();
    const bool still = (std::fabs(this->m_speed) < 1.0e-4f) && (std::fabs(this->m_turnRate) < 1.0e-4f);
    const bool sun = still && (hour > 6.3f) && (hour < 17.7f) && (this->paramGet_DUST_OPACITY(valid) < 2.0f);
    m.set_sunHeadingValid(sun);
    if (sun) {
        m.set_sunHeading(
            wrapAngle(this->m_yaw + this->paramGet_SUN_SENSOR_NOISE(valid) / RAD_TO_DEG * this->gaussian()));
    }
    m.set_battery(this->m_battery);
    m.set_crashed(this->m_crashed);
    return m;
}

// ----------------------------------------------------------------------
// Port
// ----------------------------------------------------------------------

MissionTestKit::RoverState RoverSim ::step_handler(FwIndexType portNum,
                                        F32 wheelLeft,
                                        F32 wheelRight,
                                        F32 dt,
                                        const MissionTestKit::RoverStatus& status) {
    (void)portNum;
    if (this->m_terrainChanged) {
        this->regenerateTerrain();
    }
    this->m_status = status;
    if (not this->m_paused) {
        // (a step of at most MAX_STEP: the loop below stays bounded whatever dt is; not a number: no step)
        F32 remaining = (dt > 0.0f) ? std::min(dt, MAX_STEP) : 0.0f;
        while (remaining > 1.0e-6f) {
            const F32 h = std::min(INTEGRATION_STEP, remaining);
            this->integrate(wheelLeft, wheelRight, h);
            remaining -= h;
        }
        this->m_measured = this->measure();
    }
    this->writeTelemetry();
    return this->m_measured;
}

// ----------------------------------------------------------------------
// Commands
// ----------------------------------------------------------------------

void RoverSim ::SIM_RESET_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    if (this->m_terrainChanged) {
        this->regenerateTerrain();
    }
    this->resetState();
    this->m_paused = false;
    this->log_ACTIVITY_HI_SimReset();
    this->writeTelemetry();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void RoverSim ::SIM_PAUSE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->m_paused = true;
    this->log_ACTIVITY_HI_SimPaused();
    this->writeTelemetry();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void RoverSim ::SIM_RESUME_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->m_paused = false;
    this->log_ACTIVITY_HI_SimResumed();
    this->writeTelemetry();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void RoverSim ::SIM_SET_BATTERY_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 level) {
    if (not((level >= 0.0f) && (level <= 100.0f))) {
        this->log_WARNING_LO_InvalidArgument(level);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    this->m_battery = level;
    this->m_measured.set_battery(level);
    this->log_ACTIVITY_HI_BatteryForced(level);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void RoverSim ::SIM_SENSOR_FAULT_cmdHandler(FwOpcodeType opCode,
                                            U32 cmdSeq,
                                            const MissionTestKit::RoverSensor& sensor,
                                            bool failed) {
    if (sensor == MissionTestKit::RoverSensor::VISUAL_ODOMETRY) {
        this->m_voFailed = failed;
    } else {
        this->m_hazcamFailed = failed;
    }
    this->log_WARNING_LO_SensorFaultSet(sensor, failed);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void RoverSim ::SIM_PLACE_ROCK_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 x, F32 y, F32 radius, F32 height) {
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
    } else if (std::hypot(x - this->m_x, y - this->m_y) < radius + 2.0f) {
        // Not under the rover
        ok = false;
        invalid = radius;
    }
    if (ok && (not this->m_terrain.placeRock(x, y, radius, height))) {
        ok = false;
        invalid = static_cast<F32>(Terrain::MAX_PLACED_ROCKS);
    }
    if (not ok) {
        this->log_WARNING_LO_InvalidArgument(invalid);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    this->tlmWrite_PlacedRocks(this->m_terrain.getPlacedRockCount());
    this->log_ACTIVITY_HI_RockPlaced(x, y, radius, height);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void RoverSim ::SIM_CLEAR_ROCKS_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->m_terrain.clearPlacedRocks();
    this->tlmWrite_PlacedRocks(0);
    this->log_ACTIVITY_HI_RocksCleared();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

// ----------------------------------------------------------------------
// Telemetry
// ----------------------------------------------------------------------

void RoverSim ::writeTelemetry() {
    this->tlmWrite_SimTime(this->m_time);
    this->tlmWrite_PosX(this->m_x);
    this->tlmWrite_PosY(this->m_y);
    this->tlmWrite_Altitude(this->m_z);
    this->tlmWrite_Yaw(this->m_yaw * RAD_TO_DEG);
    this->tlmWrite_Roll(this->m_roll * RAD_TO_DEG);
    this->tlmWrite_Pitch(this->m_pitch * RAD_TO_DEG);
    this->tlmWrite_GroundSpeed(std::fabs(this->m_speed));
    this->tlmWrite_Slip(this->m_slip);
    this->tlmWrite_OnSand(this->onSand());
    this->tlmWrite_Power(this->m_power);
    this->tlmWrite_Battery(this->m_battery);
    this->tlmWrite_HazardRange(this->m_measured.get_hazardRange());
    this->tlmWrite_SolarTime(this->solarHour());
    this->tlmWrite_Paused(this->m_paused);
    this->tlmWrite_Crashed(this->m_crashed);
}

void RoverSim ::writeTerrainTelemetry() {
    Fw::ParamValid valid;
    this->tlmWrite_TerrainSeed(this->m_terrain.getSeed());
    this->tlmWrite_TerrainSand(static_cast<F32>(this->m_terrain.getSand()));
    this->tlmWrite_TerrainRocks(this->paramGet_TERRAIN_ROCKS(valid));
    this->tlmWrite_TerrainRockSize(this->paramGet_TERRAIN_ROCK_SIZE(valid));
    this->tlmWrite_PlacedRocks(this->m_terrain.getPlacedRockCount());
}

// ----------------------------------------------------------------------
// Noise (xorshift32: the same seed gives the same run)
// ----------------------------------------------------------------------

F32 RoverSim ::uniform() {
    U32 x = this->m_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    this->m_rng = x;
    return (static_cast<F32>(x >> 8) + 0.5f) / 16777216.0f;
}

F32 RoverSim ::gaussian() {
    const F32 u1 = this->uniform();
    const F32 u2 = this->uniform();
    return std::sqrt(-2.0f * std::log(u1)) * std::cos(2.0f * PI * u2);
}

// ----------------------------------------------------------------------
// Flight recorder (the format of the helicopter: header, frames, events)
// ----------------------------------------------------------------------

void RoverSim ::restartRecording() {
    this->m_recordFile.close();
    this->m_recordFailed = false;
    this->m_recordPath[0] = '\0';
    this->m_nextRecord = this->m_time;
    this->m_lastMotion = -1.0e9;
}

template <typename Line>
void RoverSim ::recordWrite(const Line& line) {
    if ((not this->m_recordFile.isOpen()) || line.overflowed()) {
        return;
    }
    FwSizeType size = line.size();
    const Os::File::Status status = this->m_recordFile.write(reinterpret_cast<const U8*>(line.get()), size);
    if ((status != Os::File::OP_OK) || (size != line.size())) {
        this->m_recordFile.close();
        this->m_recordFailed = true;
    }
}

bool RoverSim ::openRecording() {
    if (this->m_recordFile.isOpen()) {
        return true;
    }
    if (this->m_recordFailed) {
        return false;
    }
    const char* directory = std::getenv(RECORD_DIR_ENV);
    if ((directory == nullptr) || (directory[0] == '\0')) {
        this->m_recordFailed = true;
        return false;
    }
    Fw::ParamValid valid;
    const std::time_t now = std::time(nullptr);
    std::tm local;
    localtime_r(&now, &local);
    char stamp[32];
    char created[32];
    std::strftime(stamp, sizeof(stamp), "%Y%m%d-%H%M%S", &local);
    std::strftime(created, sizeof(created), "%Y-%m-%dT%H:%M:%S", &local);
    this->m_recordCount++;
    const Fw::FormatStatus status = Fw::stringFormat(
        this->m_recordPath, sizeof(this->m_recordPath), "%s/%s-seed%u-rover-%03u.jsonl", directory, stamp,
        static_cast<unsigned int>(this->m_terrain.getSeed()), static_cast<unsigned int>(this->m_recordCount % 1000));
    const bool opened =
        (status == Fw::FormatStatus::SUCCESS) &&
        (this->m_recordFile.open(this->m_recordPath, Os::File::OPEN_CREATE, Os::File::OVERWRITE) == Os::File::OP_OK);
    if (not opened) {
        this->m_recordFile.close();
        this->m_recordFailed = true;
        this->m_recordPath[0] = '\0';
        return false;
    }
    FrameLine header;
    header.text(
        "{\"meta\":{\"version\":4,\"vehicle\":\"rover\",\"created\":\"%s\",\"seed\":%u,\"sand\":%.2f,"
        "\"rockSetting\":%d,\"rockSize\":%.2f,\"noiseSeed\":%u,\"rocks\":%u,\"period\":%.3f,\"startTime\":%.3f,"
        "\"startSolarHour\":%.2f,\"gravity\":%.3f,\"dayLength\":%.0f,\"dust\":%.2f},\"fields\":[",
        created, static_cast<unsigned int>(this->m_terrain.getSeed()), this->m_terrain.getSand(),
        static_cast<int>(this->paramGet_TERRAIN_ROCKS(valid)),
        static_cast<F64>(this->paramGet_TERRAIN_ROCK_SIZE(valid)),
        static_cast<unsigned int>(this->paramGet_NOISE_SEED(valid)),
        static_cast<unsigned int>(this->m_terrain.getRockCount()), RECORD_PERIOD, this->m_time,
        static_cast<F64>(this->paramGet_START_SOLAR_HOUR(valid)), static_cast<F64>(this->paramGet_GRAVITY(valid)),
        static_cast<F64>(this->paramGet_DAY_LENGTH(valid)), static_cast<F64>(this->paramGet_DUST_OPACITY(valid)));
    const U32 fields = static_cast<U32>(sizeof(RECORD_FIELDS) / sizeof(RECORD_FIELDS[0]));
    for (U32 i = 0; i < fields; i++) {
        header.text("%s\"%s\"", (i == 0) ? "" : ",", RECORD_FIELDS[i]);
    }
    header.text("]}\n");
    this->recordWrite(header);
    // The rocks placed before this drive, so that the replay shows them
    const U32 total = this->m_terrain.getRockCount();
    for (U32 i = total - this->m_terrain.getPlacedRockCount(); i < total; i++) {
        const Terrain::Rock& r = this->m_terrain.getRock(i);
        char text[96];
        Fw::stringFormat(text, sizeof(text), "Rock placed at (%.1f, %.1f): radius %.1f m, height %.1f m", r.x, r.y,
                         r.radius, r.height);
        this->recordEvent("RockPlaced", "ACTIVITY_HI", text);
    }
    return true;
}

void RoverSim ::recordEvent(const char* name, const char* severity, const char* text) {
    if (not this->openRecording()) {
        return;
    }
    const Fw::Time now = this->getTime();
    FrameLine line;
    line.text("{\"event\":\"%s\",\"severity\":\"%s\",\"t\":%.3f,\"fsw\":%.6f,\"text\":\"%s\"}\n", name, severity,
              this->m_time, static_cast<F64>(now.getSeconds()) + static_cast<F64>(now.getUSeconds()) * 1.0e-6, text);
    this->recordWrite(line);
}

void RoverSim ::recordFrame() {
    if (this->m_time + 1.0e-6 < this->m_nextRecord) {
        return;
    }
    this->m_nextRecord = std::max(this->m_nextRecord + RECORD_PERIOD, this->m_time);
    // Only the drives are recorded: a rover parked for more than 10 s does not write
    if ((this->m_time - this->m_lastMotion > 10.0) || (not this->openRecording())) {
        if (this->m_time - this->m_lastMotion > 10.0) {
            this->m_recordFile.close();  // (the next drive opens a new file)
        }
        return;
    }
    const Fw::Time now = this->getTime();
    const MissionTestKit::RoverStatus& f = this->m_status;
    FrameLine line;
    line.text("[");
    line.number(this->m_time, 3);
    line.number(static_cast<F64>(now.getSeconds()) + static_cast<F64>(now.getUSeconds()) * 1.0e-6, 6);
    line.number(static_cast<F64>(this->m_x), 3);
    line.number(static_cast<F64>(this->m_y), 3);
    line.number(static_cast<F64>(this->m_z), 3);
    line.number(0.0, 0);  // agl: on the ground
    line.number(static_cast<F64>(this->m_z), 3);
    line.number(static_cast<F64>(this->m_speed * std::cos(this->m_yaw)), 3);
    line.number(static_cast<F64>(this->m_speed * std::sin(this->m_yaw)), 3);
    line.number(0.0, 0);
    line.number(static_cast<F64>(-this->m_roll * RAD_TO_DEG), 2);   // (the recordings: left side up positive)
    line.number(static_cast<F64>(-this->m_pitch * RAD_TO_DEG), 2);  // (the recordings: nose down positive)
    line.number(static_cast<F64>(this->m_yaw * RAD_TO_DEG), 2);
    line.number(0.0, 0);
    line.number(0.0, 0);
    line.number(static_cast<F64>(this->m_turnRate * RAD_TO_DEG), 2);
    line.number(static_cast<F64>(this->m_power), 1);
    line.number(static_cast<F64>(this->m_battery), 2);
    line.number(static_cast<F64>(this->solarHour()), 3);
    line.flag(true);
    line.flag(this->m_crashed);
    line.number(static_cast<F64>(f.get_mode()), 0);
    line.number(static_cast<F64>(f.get_x()), 3);
    line.number(static_cast<F64>(f.get_y()), 3);
    line.number(static_cast<F64>(f.get_yaw() * RAD_TO_DEG), 2);
    line.number(static_cast<F64>(this->m_slip), 3);
    line.number(static_cast<F64>(f.get_slip()), 3);
    line.number(static_cast<F64>(this->m_measured.get_hazardRange()), 2);
    line.flag(this->onSand());
    line.number(static_cast<F64>(this->m_wheel[0]), 3);
    line.number(static_cast<F64>(this->m_wheel[1]), 3);
    line.text("]\n");
    this->recordWrite(line);
}

}  // namespace MissionTestKit
