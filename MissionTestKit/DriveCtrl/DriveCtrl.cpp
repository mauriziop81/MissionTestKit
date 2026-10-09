// ======================================================================
// \title  DriveCtrl.cpp
// \brief  cpp file for the Mars rover drive software
//
// Navigation then guidance at 10 Hz:
//   wheel odometry + gyro (bias learned at rest)       -> dead reckoning
//   visual odometry, when the ground has texture        -> position and heading corrected, slip measured
//   sun sensor, at rest in daylight                     -> heading corrected
//   accelerometers                                      -> tilt
//   target -> heading error -> turn in place or steer while driving (skid steering)
// Frames: world East-North-Up, body Forward-Left-Up.
// ======================================================================

#include "MissionTestKit/DriveCtrl/DriveCtrl.hpp"

#include <Fw/Types/Assert.hpp>

#include <algorithm>
#include <cmath>

namespace MissionTestKit {

// Out-of-class definitions (C++14) for constants that may be bound to references
constexpr U32 DriveCtrl::CONTROL_STEPS_PER_TICK;
constexpr F32 DriveCtrl::CONTROL_PERIOD;
constexpr U32 DriveCtrl::MAX_ROUTE_POINTS;
constexpr F32 DriveCtrl::TILT_FILTER;
constexpr F32 DriveCtrl::SLIP_MIN_TRAVEL;

namespace {
constexpr F32 PI = 3.14159265358979f;
constexpr F32 RAD_TO_DEG = 180.0f / PI;
//! The rover cannot be sent beyond this distance from the origin [m] (extent of the terrain map)
constexpr F32 MAP_LIMIT = 100.0f;
//! Parked this long with the wheels idle, the rover is still: gyro bias and sun sensor are used [s]
constexpr F32 STILL_TIME = 1.0f;

F32 clamp(F32 value, F32 low, F32 high) {
    return std::min(std::max(value, low), high);
}

F32 wrapAngle(F32 angle) {
    // Whole turns removed at once, no loop: bounded for any input (an infinite angle gives NaN)
    angle = std::remainder(angle, 2.0f * PI);
    return (angle <= -PI) ? angle + 2.0f * PI : angle;
}

MissionTestKit::RoverState initialState() {
    MissionTestKit::RoverState state;
    state.set_battery(100.0f);
    state.set_hazardRange(99.0f);
    return state;
}
}  // namespace

// ----------------------------------------------------------------------
// Construction
// ----------------------------------------------------------------------

DriveCtrl ::DriveCtrl(const char* const compName)
    : DriveCtrlComponentBase(compName),
      m_mode(MissionTestKit::DriveMode::PARKED),
      m_state(initialState()),
      m_fresh(false),
      m_x(0.0f),
      m_y(0.0f),
      m_yaw(0.0f),
      m_roll(0.0f),
      m_pitch(0.0f),
      m_bias(0.0f),
      m_slip(0.0f),
      m_odometer(0.0f),
      m_voRef(false),
      m_voSeq(0),
      m_voWheels(0.0f),
      m_voLostTime(0.0f),
      m_stillTime(0.0f),
      m_targetX(0.0f),
      m_targetY(0.0f),
      m_targetYaw(0.0f),
      m_driveAfterTurn(false),
      m_backing(false),
      m_backDistance(0.0f),
      m_lastHazard(MissionTestKit::HazardKind::OBSTACLE),
      m_driveCount(0),
      m_routeLength(0),
      m_routeIndex(0) {
    for (U32 i = 0; i < 2; i++) {
        this->m_wheel[i] = 0.0f;
        this->m_wheelCmd[i] = 0.0f;
    }
    for (U32 i = 0; i < 3; i++) {
        this->m_vo[i] = 0.0f;
        this->m_voAnchor[i] = 0.0f;
    }
    for (U32 i = 0; i < MAX_ROUTE_POINTS; i++) {
        this->m_route[i] = RoutePoint{0.0f, 0.0f};
    }
}

DriveCtrl ::~DriveCtrl() {}

DriveCtrl::Estimate DriveCtrl ::getEstimate() const {
    return Estimate{this->m_x, this->m_y, this->m_yaw, this->m_roll, this->m_pitch, this->m_slip, this->m_bias};
}

MissionTestKit::DriveMode DriveCtrl ::getMode() const {
    return this->m_mode;
}

// ----------------------------------------------------------------------
// Control loop
// ----------------------------------------------------------------------

void DriveCtrl ::schedIn_handler(FwIndexType portNum, U32 context) {
    (void)portNum;
    (void)context;
    // Queued component: process pending commands at the start of each tick
    this->dispatchAvailableMessages();

    if (this->isConnected_stepOut_OutputPort(0)) {
        for (U32 i = 0; i < CONTROL_STEPS_PER_TICK; i++) {
            this->controlStep();
        }
    }
    this->writeTelemetry();
}

MissionTestKit::RoverStatus DriveCtrl ::status() const {
    MissionTestKit::RoverStatus status;
    status.set_mode(this->m_mode);
    status.set_x(this->m_x);
    status.set_y(this->m_y);
    status.set_yaw(this->m_yaw);
    status.set_slip(this->m_slip);
    return status;
}

void DriveCtrl ::controlStep() {
    this->wheelSpeeds(this->m_wheelCmd[0], this->m_wheelCmd[1]);
    const F64 previous = this->m_state.get_sampleTime();
    this->m_state = this->stepOut_out(0, this->m_wheelCmd[0], this->m_wheelCmd[1], CONTROL_PERIOD, this->status());
    // A repeated sample means the world is frozen: nothing to estimate nor to decide
    this->m_fresh = (this->m_state.get_sampleTime() != previous);
    // The clock of the vehicle going back means a new power-on (world reset)
    if (this->m_state.get_sampleTime() < previous) {
        this->powerOn();
        return;
    }
    if (this->m_fresh) {
        this->updateEstimates(CONTROL_PERIOD);
        this->updateMode(CONTROL_PERIOD);
    }
}

void DriveCtrl ::updateEstimates(F32 dt) {
    Fw::ParamValid valid;
    const MissionTestKit::RoverState& m = this->m_state;

    // Wheel odometry and gyro: dead reckoning along the mean heading of the step
    const F32 dl = m.get_wheelLeft() - this->m_wheel[0];
    const F32 dr = m.get_wheelRight() - this->m_wheel[1];
    this->m_wheel[0] = m.get_wheelLeft();
    this->m_wheel[1] = m.get_wheelRight();
    const F32 travel = 0.5f * (dl + dr);
    this->m_odometer += std::fabs(travel);
    this->m_voWheels += std::fabs(travel);
    if (this->m_backing) {
        this->m_backDistance -= std::fabs(travel);
    }
    const F32 turn = (m.get_gyroZ() - this->m_bias) * dt;
    const F32 mid = this->m_yaw + 0.5f * turn;
    this->m_x += travel * std::cos(mid);
    this->m_y += travel * std::sin(mid);
    this->m_yaw = wrapAngle(this->m_yaw + turn);

    // At rest: the gyro measures only its bias; the sun gives the heading
    const bool idle = (this->m_wheelCmd[0] == 0.0f) && (this->m_wheelCmd[1] == 0.0f);
    this->m_stillTime = idle ? this->m_stillTime + dt : 0.0f;
    if (this->m_stillTime > STILL_TIME) {
        this->m_bias += clamp(this->paramGet_BIAS_GAIN(valid) * dt, 0.0f, 1.0f) * (m.get_gyroZ() - this->m_bias);
        if (m.get_sunHeadingValid()) {
            const F32 gain = clamp(this->paramGet_SUN_GAIN(valid) * dt, 0.0f, 1.0f);
            this->m_yaw = wrapAngle(this->m_yaw + gain * wrapAngle(m.get_sunHeading() - this->m_yaw));
        }
    }

    // Tilt from the direction of the gravity in the body (the rover is slow: no other acceleration)
    const F32 pitch = std::atan2(m.get_accelX(), m.get_accelZ());
    const F32 roll = std::atan2(-m.get_accelY(), m.get_accelZ());
    this->m_pitch += TILT_FILTER * (pitch - this->m_pitch);
    this->m_roll += TILT_FILTER * (roll - this->m_roll);

    // Visual odometry: each new solution is compared with the previous one. Its motion corrects the
    // dead reckoning (VO_GAIN) and, against the turn of the wheels, measures the slip
    if (m.get_voSeq() != this->m_voSeq) {
        this->m_voSeq = m.get_voSeq();
        if (m.get_voValid()) {
            if (this->m_voRef) {
                const F32 dx = m.get_voX() - this->m_vo[0];
                const F32 dy = m.get_voY() - this->m_vo[1];
                const F32 dyaw = wrapAngle(m.get_voYaw() - this->m_vo[2]);
                const F32 gain = clamp(this->paramGet_VO_GAIN(valid), 0.0f, 1.0f);
                this->m_x += gain * (this->m_voAnchor[0] + dx - this->m_x);
                this->m_y += gain * (this->m_voAnchor[1] + dy - this->m_y);
                this->m_yaw = wrapAngle(this->m_yaw + gain * wrapAngle(this->m_voAnchor[2] + dyaw - this->m_yaw));
                if (this->m_voWheels > SLIP_MIN_TRAVEL) {
                    const F32 moved = std::sqrt(dx * dx + dy * dy);
                    const F32 slip = clamp(1.0f - moved / this->m_voWheels, 0.0f, 1.0f);
                    this->m_slip = 0.5f * (this->m_slip + slip);
                }
            }
            this->m_voRef = true;
            this->m_vo[0] = m.get_voX();
            this->m_vo[1] = m.get_voY();
            this->m_vo[2] = m.get_voYaw();
            this->m_voAnchor[0] = this->m_x;
            this->m_voAnchor[1] = this->m_y;
            this->m_voAnchor[2] = this->m_yaw;
            this->m_voWheels = 0.0f;
        } else {
            // A gap: the next solution does not cover the motion of the gap
            this->m_voRef = false;
        }
    }
    const bool driving = (this->m_mode == MissionTestKit::DriveMode::DRIVING);
    this->m_voLostTime = (driving && (not m.get_voValid())) ? this->m_voLostTime + dt : 0.0f;
}

void DriveCtrl ::updateMode(F32 dt) {
    (void)dt;
    Fw::ParamValid valid;
    const MissionTestKit::RoverState& m = this->m_state;
    if (m.get_crashed()) {
        if (this->m_mode != MissionTestKit::DriveMode::LOST) {
            this->m_mode = MissionTestKit::DriveMode::LOST;
            this->m_routeIndex = 0;
            this->m_backing = false;
            this->log_WARNING_HI_VehicleLost();
        }
        return;
    }
    const bool driving = (this->m_mode == MissionTestKit::DriveMode::DRIVING);
    if ((not driving) && (this->m_mode != MissionTestKit::DriveMode::TURNING)) {
        return;
    }

    // Safety checks
    const F32 reserve = this->paramGet_BATTERY_RESERVE(valid);
    const F32 tilt = std::acos(clamp(std::cos(this->m_roll) * std::cos(this->m_pitch), -1.0f, 1.0f)) * RAD_TO_DEG;
    if (m.get_battery() < reserve) {
        this->hazardStop(MissionTestKit::HazardKind::BATTERY, m.get_battery());
        return;
    }
    if (tilt > this->paramGet_TILT_LIMIT(valid)) {
        this->hazardStop(MissionTestKit::HazardKind::TILT, tilt);
        return;
    }
    if (driving && (not this->m_backing) && (m.get_hazardRange() < this->paramGet_HAZARD_DISTANCE(valid))) {
        this->hazardStop(MissionTestKit::HazardKind::OBSTACLE, m.get_hazardRange());
        return;
    }
    if (driving && (this->m_slip > this->paramGet_SLIP_LIMIT(valid))) {
        this->hazardStop(MissionTestKit::HazardKind::SLIP, this->m_slip);
        return;
    }
    if (this->m_voLostTime > this->paramGet_VO_LOST_LIMIT(valid)) {
        this->hazardStop(MissionTestKit::HazardKind::NAVIGATION, this->m_voLostTime);
        return;
    }

    if (this->m_mode == MissionTestKit::DriveMode::TURNING) {
        const F32 err = wrapAngle(this->m_targetYaw - this->m_yaw);
        if (std::fabs(err) * RAD_TO_DEG < this->paramGet_HEADING_TOLERANCE(valid)) {
            if (this->m_driveAfterTurn) {
                this->m_mode = MissionTestKit::DriveMode::DRIVING;
            } else {
                this->log_ACTIVITY_HI_TurnDone(this->m_yaw * RAD_TO_DEG);
                this->park();
            }
        }
        return;
    }

    // Driving
    if (this->m_backing) {
        if (this->m_backDistance <= 0.0f) {
            this->m_driveCount++;
            this->log_ACTIVITY_HI_Arrived(this->m_x, this->m_y);
            this->park();
        }
        return;
    }
    const F32 dx = this->m_targetX - this->m_x;
    const F32 dy = this->m_targetY - this->m_y;
    if (std::sqrt(dx * dx + dy * dy) < this->paramGet_POSITION_TOLERANCE(valid)) {
        this->targetReached();
        return;
    }
    const F32 bearing = std::atan2(dy, dx);
    if (std::fabs(wrapAngle(bearing - this->m_yaw)) * RAD_TO_DEG > this->paramGet_TURN_IN_PLACE_ANGLE(valid)) {
        this->m_targetYaw = bearing;
        this->m_driveAfterTurn = true;
        this->m_mode = MissionTestKit::DriveMode::TURNING;
    }
}

void DriveCtrl ::wheelSpeeds(F32& left, F32& right) {
    Fw::ParamValid valid;
    left = 0.0f;
    right = 0.0f;
    const F32 half = 0.5f * std::max(this->paramGet_TRACK_WIDTH(valid), 0.1f);
    const F32 maxRate = this->paramGet_TURN_RATE(valid) / RAD_TO_DEG;
    const F32 gain = this->paramGet_HEADING_GAIN(valid);
    const F32 speed = this->paramGet_DRIVE_SPEED(valid);
    if (this->m_mode == MissionTestKit::DriveMode::TURNING) {
        const F32 rate = clamp(gain * wrapAngle(this->m_targetYaw - this->m_yaw), -maxRate, maxRate);
        left = -rate * half;
        right = rate * half;
    } else if (this->m_mode == MissionTestKit::DriveMode::DRIVING) {
        if (this->m_backing) {
            left = -speed;
            right = -speed;
            return;
        }
        const F32 dx = this->m_targetX - this->m_x;
        const F32 dy = this->m_targetY - this->m_y;
        // Slower on the last meter, not to overshoot the point
        const F32 v = std::min(speed, 0.3f * std::sqrt(dx * dx + dy * dy) + 0.03f);
        const F32 rate = clamp(gain * wrapAngle(std::atan2(dy, dx) - this->m_yaw), -maxRate, maxRate);
        left = v - rate * half;
        right = v + rate * half;
    }
}

// ----------------------------------------------------------------------
// Mode changes
// ----------------------------------------------------------------------

void DriveCtrl ::startDrive(F32 x, F32 y) {
    Fw::ParamValid valid;
    this->m_targetX = x;
    this->m_targetY = y;
    this->m_backing = false;
    this->m_slip = 0.0f;
    this->m_voLostTime = 0.0f;
    const F32 dx = x - this->m_x, dy = y - this->m_y;
    this->log_ACTIVITY_HI_DriveStarted(x, y, std::sqrt(dx * dx + dy * dy));
    const F32 bearing = std::atan2(dy, dx);
    if (std::fabs(wrapAngle(bearing - this->m_yaw)) * RAD_TO_DEG > this->paramGet_TURN_IN_PLACE_ANGLE(valid)) {
        this->m_targetYaw = bearing;
        this->m_driveAfterTurn = true;
        this->m_mode = MissionTestKit::DriveMode::TURNING;
    } else {
        this->m_mode = MissionTestKit::DriveMode::DRIVING;
    }
}

bool DriveCtrl ::canMove(FwOpcodeType opCode, U32 cmdSeq) {
    Fw::ParamValid valid;
    if (this->m_mode == MissionTestKit::DriveMode::LOST) {
        this->log_WARNING_LO_RoverLost();
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return false;
    }
    if (this->m_state.get_battery() < this->paramGet_BATTERY_RESERVE(valid)) {
        this->log_WARNING_LO_DriveRefused(MissionTestKit::HazardKind::BATTERY, this->m_state.get_battery());
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return false;
    }
    return true;
}

void DriveCtrl ::park() {
    this->m_mode = MissionTestKit::DriveMode::PARKED;
    this->m_backing = false;
    this->m_driveAfterTurn = false;
}

void DriveCtrl ::hazardStop(MissionTestKit::HazardKind kind, F32 value) {
    this->m_mode = MissionTestKit::DriveMode::HAZARD_STOP;
    this->m_backing = false;
    this->m_driveAfterTurn = false;
    this->m_routeIndex = 0;
    this->m_lastHazard = kind;
    this->log_WARNING_HI_HazardStop(kind, value);
}

void DriveCtrl ::targetReached() {
    this->m_driveCount++;
    if (this->m_routeIndex > 0) {
        this->log_ACTIVITY_HI_RoutePointReached(this->m_routeIndex);
        if (this->m_routeIndex < this->m_routeLength) {
            const RoutePoint& next = this->m_route[this->m_routeIndex];
            this->m_routeIndex++;
            this->startDrive(next.x, next.y);
            return;
        }
        this->m_routeIndex = 0;
        this->log_ACTIVITY_HI_RouteDone();
    } else {
        this->log_ACTIVITY_HI_Arrived(this->m_x, this->m_y);
    }
    this->park();
}

void DriveCtrl ::powerOn() {
    this->m_mode = MissionTestKit::DriveMode::PARKED;
    Fw::ParamValid valid;
    // Where the rover starts, known by the ground
    this->m_x = this->paramGet_START_X(valid);
    this->m_y = this->paramGet_START_Y(valid);
    this->m_yaw = 0.0f;
    this->m_roll = 0.0f;
    this->m_pitch = 0.0f;
    this->m_bias = 0.0f;
    this->m_slip = 0.0f;
    this->m_odometer = 0.0f;
    this->m_driveCount = 0;
    this->m_wheel[0] = this->m_state.get_wheelLeft();
    this->m_wheel[1] = this->m_state.get_wheelRight();
    this->m_voRef = false;
    this->m_voSeq = this->m_state.get_voSeq();
    this->m_voWheels = 0.0f;
    this->m_voLostTime = 0.0f;
    this->m_stillTime = 0.0f;
    this->m_backing = false;
    this->m_driveAfterTurn = false;
    this->m_routeIndex = 0;
    this->log_ACTIVITY_HI_PowerOn();
}

// ----------------------------------------------------------------------
// Commands
// ----------------------------------------------------------------------

void DriveCtrl ::DRIVE_TO_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 x, F32 y) {
    if (not((std::fabs(x) <= MAP_LIMIT) && (std::fabs(y) <= MAP_LIMIT))) {
        this->log_WARNING_LO_InvalidArgument((std::fabs(x) <= MAP_LIMIT) ? y : x);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    if (not this->canMove(opCode, cmdSeq)) {
        return;
    }
    this->m_routeIndex = 0;
    this->startDrive(x, y);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void DriveCtrl ::TURN_TO_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 heading) {
    if (not std::isfinite(heading)) {
        this->log_WARNING_LO_InvalidArgument(heading);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    if (not this->canMove(opCode, cmdSeq)) {
        return;
    }
    this->m_routeIndex = 0;
    this->m_backing = false;
    this->m_targetYaw = wrapAngle(heading / RAD_TO_DEG);
    this->m_driveAfterTurn = false;
    this->m_mode = MissionTestKit::DriveMode::TURNING;
    this->log_ACTIVITY_HI_TurnStarted(this->m_targetYaw * RAD_TO_DEG);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void DriveCtrl ::BACK_UP_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 distance) {
    if (not((distance >= 0.1f) && (distance <= 10.0f))) {
        this->log_WARNING_LO_InvalidArgument(distance);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    if (not this->canMove(opCode, cmdSeq)) {
        return;
    }
    this->m_routeIndex = 0;
    this->m_backing = true;
    this->m_backDistance = distance;
    this->m_driveAfterTurn = false;
    this->m_voLostTime = 0.0f;
    this->m_mode = MissionTestKit::DriveMode::DRIVING;
    this->log_ACTIVITY_HI_BackUpStarted(distance);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void DriveCtrl ::STOP_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    if (this->m_mode != MissionTestKit::DriveMode::LOST) {
        this->m_routeIndex = 0;
        this->park();
    }
    this->log_ACTIVITY_HI_Stopped();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void DriveCtrl ::ROUTE_ADD_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 x, F32 y) {
    if (not((std::fabs(x) <= MAP_LIMIT) && (std::fabs(y) <= MAP_LIMIT))) {
        this->log_WARNING_LO_InvalidArgument((std::fabs(x) <= MAP_LIMIT) ? y : x);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    if (this->m_routeLength >= MAX_ROUTE_POINTS) {
        this->log_WARNING_LO_RouteFull(MAX_ROUTE_POINTS);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    this->m_route[this->m_routeLength] = RoutePoint{x, y};
    this->m_routeLength++;
    this->log_ACTIVITY_LO_RoutePointAdded(this->m_routeLength, x, y);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void DriveCtrl ::ROUTE_CLEAR_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    if (this->m_routeIndex > 0) {
        this->m_routeIndex = 0;
        this->park();
    }
    this->m_routeLength = 0;
    this->log_ACTIVITY_HI_RouteCleared();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void DriveCtrl ::ROUTE_START_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    if (this->m_routeLength == 0) {
        this->log_WARNING_LO_RouteEmpty();
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    if (not this->canMove(opCode, cmdSeq)) {
        return;
    }
    this->log_ACTIVITY_HI_RouteStarted(this->m_routeLength);
    this->m_routeIndex = 1;
    this->startDrive(this->m_route[0].x, this->m_route[0].y);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void DriveCtrl ::SET_HEADING_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 heading) {
    if (not std::isfinite(heading)) {
        this->log_WARNING_LO_InvalidArgument(heading);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    const F32 previous = this->m_yaw * RAD_TO_DEG;
    this->m_yaw = wrapAngle(heading / RAD_TO_DEG);
    // The visual odometry is measured against a new heading
    this->m_voRef = false;
    this->log_ACTIVITY_HI_HeadingSet(previous, this->m_yaw * RAD_TO_DEG);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

// ----------------------------------------------------------------------
// Telemetry
// ----------------------------------------------------------------------

void DriveCtrl ::writeTelemetry() {
    const F32 dx = this->m_targetX - this->m_x, dy = this->m_targetY - this->m_y;
    F32 toGo = 0.0f;
    // (also while turning in place towards the point of a drive)
    if ((this->m_mode == MissionTestKit::DriveMode::DRIVING) ||
        ((this->m_mode == MissionTestKit::DriveMode::TURNING) && this->m_driveAfterTurn)) {
        toGo = this->m_backing ? std::max(this->m_backDistance, 0.0f) : std::sqrt(dx * dx + dy * dy);
    }
    this->tlmWrite_Mode(this->m_mode);
    this->tlmWrite_EstX(this->m_x);
    this->tlmWrite_EstY(this->m_y);
    this->tlmWrite_EstYaw(this->m_yaw * RAD_TO_DEG);
    this->tlmWrite_EstRoll(this->m_roll * RAD_TO_DEG);
    this->tlmWrite_EstPitch(this->m_pitch * RAD_TO_DEG);
    this->tlmWrite_EstSlip(this->m_slip);
    this->tlmWrite_GyroBias(this->m_bias * RAD_TO_DEG);
    this->tlmWrite_VoValid(this->m_state.get_voValid());
    this->tlmWrite_HazardRange(this->m_state.get_hazardRange());
    this->tlmWrite_Battery(this->m_state.get_battery());
    this->tlmWrite_TargetX(this->m_targetX);
    this->tlmWrite_TargetY(this->m_targetY);
    this->tlmWrite_DistanceToGo(toGo);
    this->tlmWrite_Odometer(this->m_odometer);
    this->tlmWrite_DriveCount(this->m_driveCount);
    this->tlmWrite_RouteLength(this->m_routeLength);
    this->tlmWrite_RouteIndex(this->m_routeIndex);
    this->tlmWrite_LastHazard(this->m_lastHazard);
}

}  // namespace MissionTestKit
