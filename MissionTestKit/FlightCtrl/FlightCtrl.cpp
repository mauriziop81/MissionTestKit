// ======================================================================
// \title  FlightCtrl.cpp
// \brief  cpp file for the Mars helicopter flight software
//
// Navigation filter (StateEstimator) then cascaded control at 50 Hz:
//   height  -> vertical speed -> collective thrust (tilt compensated)
//   position -> horizontal speed (+ integral for the wind) -> acceleration
//   acceleration -> roll/pitch setpoints -> body torques (attitude PID)
// Frames: world East-North-Up, body Forward-Left-Up, yaw-pitch-roll angles.
// ======================================================================

#include "MissionTestKit/FlightCtrl/FlightCtrl.hpp"

#include <Fw/Types/Assert.hpp>

#include <algorithm>
#include <cmath>

namespace MissionTestKit {

// Out-of-class definitions (C++14) for constants that may be bound to references
constexpr F32 FlightCtrl::MARS_GRAVITY;
constexpr U32 FlightCtrl::CONTROL_STEPS_PER_TICK;
constexpr F32 FlightCtrl::CONTROL_PERIOD;
constexpr F32 FlightCtrl::MISMATCH_SHARE;
constexpr F32 FlightCtrl::STOP_BEFORE_LANDING_SPEED;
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

MissionTestKit::HeliState initialState() {
    MissionTestKit::HeliState state;
    state.set_battery(100.0f);
    state.set_onGround(true);
    state.set_navValid(true);
    state.set_rangeValid(true);
    return state;
}
}  // namespace

// ----------------------------------------------------------------------
// Construction, initialization, and destruction
// ----------------------------------------------------------------------

FlightCtrl ::FlightCtrl(const char* const compName)
    : FlightCtrlComponentBase(compName),
      m_mode(FlightMode::LANDED),
      m_state(initialState()),
      m_nav(),
      m_fresh(false),
      m_agl(0.0f),
      m_rangeAge(0.0f),
      m_navAge(0.0f),
      m_rangeLost(false),
      m_navLost(false),
      m_target(0.0f),
      m_targetX(0.0f),
      m_targetY(0.0f),
      m_homeX(0.0f),
      m_homeY(0.0f),
      m_heading(0.0f),
      m_landAtTarget(false),
      m_integX(0.0f),
      m_integY(0.0f),
      m_rollCmd(0.0f),
      m_pitchCmd(0.0f),
      m_thrust(0.0f),
      m_flightTime(0.0f),
      m_maxAltitude(0.0f),
      m_flightDistance(0.0f),
      m_flightCount(0),
      m_routeLength(0),
      m_routeIndex(0),
      m_routeActive(false),
      m_searching(false),
      m_searchTime(0.0f),
      m_searchSavedTarget(0.0f),
      m_searchResumeCruise(false),
      m_searchResumeX(0.0f),
      m_searchResumeY(0.0f),
      m_searchResumeLand(false),
      m_navStable(0.0f),
      m_lastSearchEnd(-1.0e9f),
      m_airDensity(-1.0f),
      m_perf(),
      m_goodKnown(false),
      m_goodX(0.0f),
      m_goodY(0.0f),
      m_returning(false),
      m_returnDone(false),
      m_returnTime(0.0f),
      m_returnLimit(0.0f),
      m_actionActive(false),
      m_actionTime(0.0f),
      m_actionTurned(0.0f),
      m_photoTaken(false),
      m_photos(0),
      m_lowBatteryReturn(false) {
    for (U32 i = 0; i < 3; i++) {
        this->m_attInt[i] = 0.0f;
    }
    for (U32 i = 0; i < MAX_ROUTE_POINTS; i++) {
        this->m_route[i] = RoutePoint{0.0f, 0.0f, 0.0f, MissionTestKit::RouteAction::NONE, 0.0f};
    }
}

FlightCtrl ::~FlightCtrl() {}

// ----------------------------------------------------------------------
// Handler implementations for typed input ports
// ----------------------------------------------------------------------

void FlightCtrl ::schedIn_handler(FwIndexType portNum, U32 context) {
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

// ----------------------------------------------------------------------
// Control loop
// ----------------------------------------------------------------------

MissionTestKit::FswStatus FlightCtrl ::status() const {
    const StateEstimator::Estimate& e = this->m_nav.get();
    MissionTestKit::FswStatus status;
    status.set_photos(this->m_photos);
    status.set_mode(this->m_mode);
    status.set_roll(e.roll);
    status.set_pitch(e.pitch);
    status.set_yaw(e.yaw);
    status.set_x(e.x);
    status.set_y(e.y);
    status.set_agl(this->m_agl);
    status.set_vz(e.vz);
    status.set_gyroBiasX(e.bias[0]);
    status.set_gyroBiasY(e.bias[1]);
    status.set_gyroBiasZ(e.bias[2]);
    return status;
}

void FlightCtrl ::controlStep() {
    const F32 dt = this->m_fresh ? CONTROL_PERIOD : 0.0f;
    F32 accelX = 0.0f;
    F32 accelY = 0.0f;
    F32 torqueRoll = 0.0f;
    F32 torquePitch = 0.0f;
    F32 torqueYaw = 0.0f;
    this->m_thrust = this->computeThrust();
    this->computeTilt(accelX, accelY, dt);
    this->computeTorques(accelX, accelY, dt, torqueRoll, torquePitch, torqueYaw);

    const F64 previous = this->m_state.get_sampleTime();
    this->m_state =
        this->stepOut_out(0, this->m_thrust, torqueRoll, torquePitch, torqueYaw, CONTROL_PERIOD, this->status());
    // A repeated sample means the world is frozen: nothing to estimate nor to decide
    this->m_fresh = (this->m_state.get_sampleTime() != previous);
    // The clock of the vehicle going back means a new power-on (world reset): the vehicle is on the pad
    // again, the navigation restarts and the flight in progress is forgotten (no Landed event)
    if (this->m_state.get_sampleTime() < previous) {
        this->powerOn();
    }
    if (this->m_fresh) {
        this->updateEstimates(CONTROL_PERIOD);
        this->updateMode(CONTROL_PERIOD);
    }
}

void FlightCtrl ::updateEstimates(F32 dt) {
    Fw::ParamValid valid;
    StateEstimator::Gains gains;
    gains.velocity = this->paramGet_NAV_VEL_GAIN(valid);
    gains.position = this->paramGet_NAV_POS_GAIN(valid);
    gains.tilt = this->paramGet_NAV_TILT_GAIN(valid);
    gains.bias = this->paramGet_NAV_BIAS_GAIN(valid);
    gains.heading = this->paramGet_NAV_HEADING_GAIN(valid);
    gains.height = this->paramGet_NAV_HEIGHT_GAIN(valid);
    gains.climb = this->paramGet_NAV_CLIMB_GAIN(valid);
    gains.accelBias = this->paramGet_NAV_ACCEL_BIAS_GAIN(valid);
    gains.calibrationTime = this->paramGet_NAV_CALIBRATION_TIME(valid);
    // Calibration on the ground: only with the rotors idle, i.e. a vehicle at rest
    const bool still = this->m_state.get_onGround() && ((not this->isFlying()) || this->isAligning());
    this->m_nav.update(this->m_state, dt, this->gravity(), this->paramGet_RANGEFINDER_HEIGHT(valid), still, gains);
    // Air data, on the vehicles that have air data sensors: smoothed over about one second
    if (this->m_state.get_airDensityValid()) {
        const F32 density = this->m_state.get_airDensity();
        this->m_airDensity =
            (this->m_airDensity < 0.0f) ? density : this->m_airDensity + (density - this->m_airDensity) * dt;
    } else {
        this->m_airDensity = -1.0f;
    }
    this->updatePerformance();

    this->m_agl = this->m_state.get_onGround() ? 0.0f : this->m_nav.get().agl;
    this->m_rangeAge = this->m_state.get_rangeValid() ? 0.0f : this->m_rangeAge + dt;
    this->m_navAge = this->m_state.get_navValid() ? 0.0f : this->m_navAge + dt;
    this->m_navStable = this->m_state.get_navValid() ? this->m_navStable + dt : 0.0f;
    // Last point where the camera saw the ground well, for a flight back after its loss (NAV_LOST_ACTION 1)
    if ((not this->m_state.get_onGround()) && (not this->m_navLost) && (this->m_navStable >= NAV_STABLE_TIME)) {
        const StateEstimator::Estimate& e = this->m_nav.get();
        this->m_goodX = e.x;
        this->m_goodY = e.y;
        this->m_goodKnown = true;
        this->m_returnDone = false;
    }
}

bool FlightCtrl ::autoAdapt() {
    Fw::ParamValid valid;
    return this->paramGet_AUTO_ADAPT(valid) != 0;
}

F32 FlightCtrl ::gravity() {
    Fw::ParamValid valid;
    const F32 measured = this->m_nav.gravity();
    return (this->autoAdapt() && (measured > 0.0f)) ? measured : this->paramGet_GRAVITY(valid);
}

const FlightCtrl::Performance& FlightCtrl ::performance() const {
    return this->m_perf;
}

void FlightCtrl ::updatePerformance() {
    Fw::ParamValid valid;
    Performance& p = this->m_perf;
    p.gravity = this->gravity();
    // Measured air density (vehicles with air data sensors, AUTO_ADAPT 1), or the one loaded from the ground
    p.density = (this->autoAdapt() && (this->m_airDensity >= 0.0f)) ? this->m_airDensity
                                                                    : std::max(this->paramGet_AIR_DENSITY(valid), 0.0f);
    const F32 weight = this->paramGet_VEHICLE_MASS(valid) * p.gravity;
    const F32 radius = this->paramGet_ROTOR_RADIUS(valid);
    // Two coaxial rotors (the lower one in the wake of the upper one) or four side by side (quadcopter)
    const bool quadcopter = this->paramGet_ROTOR_COUNT(valid) >= 4;
    const F32 area = (quadcopter ? 4.0f : 2.0f) * PI * radius * radius;
    const F32 coaxial = quadcopter ? 1.0f : 1.0f - 0.5f * clamp(this->paramGet_COAXIAL_LOSS(valid), 0.0f, 1.0f);
    const F32 thrustCoeff = coaxial * this->paramGet_THRUST_COEFF(valid);
    const F32 tiltLimit = p.gravity * std::tan(clamp(this->paramGet_MAX_TILT(valid), 0.0f, 1.2f));
    const F32 minRatio = 1.0f - clamp(this->paramGet_MIN_THRUST_DROP(valid), 0.0f, 1.0f);
    if ((p.density < 1.0e-5f) || (thrustCoeff <= 0.0f) || (weight <= 0.0f)) {
        // No air: no rotor thrust, no flapping, no inflow damping
        p.hoverTipSpeed = 0.0f;
        p.thrustMargin = 0.0f;
        p.inflowSpeed = 0.0f;
        p.maxAirspeed = 0.0f;
        p.maxTiltAccel = tiltLimit;
        p.blindThrustRatio = 0.98f;
        return;
    }
    // Hover: T = C_T rho A (Omega R)^2 = weight; momentum theory for the induced speed
    p.hoverTipSpeed = std::sqrt(weight / (thrustCoeff * p.density * area));
    const F32 maxTipSpeed = this->paramGet_MAX_ROTOR_RPM(valid) * 2.0f * PI / 60.0f * radius;
    p.thrustMargin = (maxTipSpeed / p.hoverTipSpeed) * (maxTipSpeed / p.hoverTipSpeed);
    p.inflowSpeed = std::sqrt(weight / (2.0f * p.density * area));
    // Blade flapping: H-force k T v / (Omega R) at the rotor hubs; it beats the control torque
    // (CONTROL_TORQUE_ARM T) above the air speed CONTROL_TORQUE_ARM (Omega R) / (FLAP_MOMENT_ARM k)
    const F32 flapMoment = this->paramGet_FLAP_MOMENT_ARM(valid) * this->paramGet_ROTOR_DRAG_COEFF(valid);
    p.maxAirspeed =
        (flapMoment > 0.0f) ? this->paramGet_CONTROL_TORQUE_ARM(valid) * p.hoverTipSpeed / flapMoment : 0.0f;
    // Horizontal acceleration: the tilt limit, and the thrust left for it (tilted thrust still carries the weight)
    const F32 thrustLimit = p.gravity * std::sqrt(std::max(p.thrustMargin * p.thrustMargin - 1.0f, 0.0f));
    p.maxTiltAccel = std::min(tiltLimit, thrustLimit);
    // Landing without the rangefinder: a thrust r W falls at the speed v where the inflow damping
    // r W v / (2 v_i) takes the rest of the weight: r = 1 / (1 + v / (2 v_i))
    const F32 speed = std::max(this->paramGet_BLIND_DESCENT_SPEED(valid), 0.05f);
    p.blindThrustRatio = clamp(1.0f / (1.0f + speed / (2.0f * p.inflowSpeed)), minRatio, 0.98f);
}

F32 FlightCtrl ::computeThrust() {
    Fw::ParamValid valid;
    const StateEstimator::Estimate& e = this->m_nav.get();
    F32 speedSetpoint = 0.0f;
    // Rotors idle until the IMU calibration on the pad is complete
    if (this->isAligning()) {
        return 0.0f;
    }

    switch (this->m_mode.e) {
        case FlightMode::CLIMBING:
        case FlightMode::HOVERING:
        case FlightMode::DESCENDING:
        case FlightMode::CRUISING: {
            // Outer loop: height error -> vertical speed setpoint
            const F32 altGain = this->paramGet_ALT_GAIN(valid);
            const F32 climbRate = this->paramGet_CLIMB_RATE(valid);
            const F32 descentRate = this->paramGet_DESCENT_RATE(valid);
            speedSetpoint = altGain * (this->m_target - this->m_agl);
            speedSetpoint = std::min(std::max(speedSetpoint, -descentRate), climbRate);
            break;
        }
        case FlightMode::LANDING:
        case FlightMode::EMERGENCY_LANDING: {
            // Fast descent, then slow final approach below the flare height.
            // Without the rangefinder the height is unknown: slow descent all the way.
            // Without the camera the horizontal drift grows with time: come down faster.
            const F32 flare = this->paramGet_FLARE_ALTITUDE(valid);
            const bool fast = (not this->m_rangeLost) && (this->m_agl > flare);
            const F32 fastRate =
                this->m_navLost ? this->paramGet_BLIND_DESCENT_RATE(valid) : this->paramGet_DESCENT_RATE(valid);
            // Without the camera the final descent is slower: the vehicle touches down level
            const F32 finalRate =
                this->m_navLost ? this->paramGet_BLIND_LANDING_SPEED(valid) : this->paramGet_LANDING_SPEED(valid);
            speedSetpoint = fast ? -fastRate : -finalRate;
            // A landing commanded while moving: stop first (the height is held), then come down. Coming down
            // while braking would touch down sliding sideways. (Without the camera the speed is not known well
            // enough: the descent goes on)
            const F32 hspeed = std::sqrt(e.vx * e.vx + e.vy * e.vy);
            if ((not this->m_navLost) && (not this->m_rangeLost) && (hspeed > STOP_BEFORE_LANDING_SPEED)) {
                speedSetpoint = 0.0f;
            }
            break;
        }
        default:
            // LANDED and CRASHED: rotors idle
            return 0.0f;
    }

    // Inner loop: vertical speed error -> thrust, with gravity feed-forward,
    // divided by the tilt so that the vertical component is the one requested
    const F32 mass = this->paramGet_VEHICLE_MASS(valid);
    const F32 velGain = this->paramGet_VEL_GAIN(valid);
    const F32 tilt = std::cos(e.roll) * std::cos(e.pitch);
    const F32 gravity = this->gravity();
    // Landing without the rangefinder: the vertical speed integrated from the accelerometers drifts and
    // could make the vehicle hover (or climb) while believing it descends. Fixed thrust below the hover
    // thrust instead: the descent is guaranteed, slowed down by the rotor inflow and by the ground effect.
    if (this->m_rangeLost &&
        ((this->m_mode == FlightMode::LANDING) || (this->m_mode == FlightMode::EMERGENCY_LANDING))) {
        return this->m_perf.blindThrustRatio * mass * gravity / std::max(tilt, 0.7f);
    }
    // Never ask for less than (1 - MIN_THRUST_DROP) of the hover thrust: the attitude control authority
    // comes from the thrust, a vehicle with idle rotors cannot be kept level (matters at low gravity)
    const F32 accel = std::max(velGain * (speedSetpoint - e.vz), -this->paramGet_MIN_THRUST_DROP(valid) * gravity);
    const F32 thrust = mass * (gravity + accel) / std::max(tilt, 0.7f);
    return std::max(thrust, 0.0f);
}

void FlightCtrl ::computeTilt(F32& accelX, F32& accelY, F32 dt) {
    accelX = 0.0f;
    accelY = 0.0f;
    if (not this->isFlying()) {
        this->m_integX = 0.0f;
        this->m_integY = 0.0f;
        return;
    }
    Fw::ParamValid valid;
    const StateEstimator::Estimate& e = this->m_nav.get();
    const F32 maxAccel = this->m_perf.maxTiltAccel;
    const F32 integLimit = 0.5f * maxAccel;
    const F32 hvelGain = this->paramGet_HVEL_GAIN(valid);
    if (not this->navUsable()) {
        // No camera: no position, but the velocity integrated from the accelerometers is good for a
        // few seconds. Brake to a stop on it, keeping the last wind compensation. While searching for
        // ground features, follow the speed of a small figure-eight instead (the camera sweeps the ground).
        F32 searchVx = 0.0f;
        F32 searchVy = 0.0f;
        if (this->m_returning) {
            // Flying back to the last point where the camera saw the ground, slowly, on the dead reckoning
            const F32 dx = this->m_goodX - e.x;
            const F32 dy = this->m_goodY - e.y;
            const F32 distance = std::sqrt(dx * dx + dy * dy);
            if (distance > 1.0e-3f) {
                const F32 speed =
                    std::min(this->paramGet_NAV_RETURN_SPEED(valid), this->paramGet_POS_GAIN(valid) * distance);
                searchVx = dx / distance * speed;
                searchVy = dy / distance * speed;
            }
        } else if (this->m_searching) {
            const F32 radius = this->paramGet_NAV_SEARCH_RADIUS(valid);
            const F32 omega = 2.0f * PI / std::max(this->paramGet_NAV_SEARCH_PERIOD(valid), 1.0f);
            // x = R sin(w t), y = R/2 sin(2 w t)
            searchVx = radius * omega * std::cos(omega * this->m_searchTime);
            searchVy = radius * omega * std::cos(2.0f * omega * this->m_searchTime);
        }
        accelX = this->m_integX + hvelGain * (searchVx - e.vx);
        accelY = this->m_integY + hvelGain * (searchVy - e.vy);
        const F32 accel = std::sqrt(accelX * accelX + accelY * accelY);
        if (accel > maxAccel) {
            accelX *= maxAccel / accel;
            accelY *= maxAccel / accel;
        }
        return;
    }
    const F32 cruiseSpeed = this->paramGet_CRUISE_SPEED(valid);
    const F32 posGain = this->paramGet_POS_GAIN(valid);
    const F32 intGain = this->paramGet_HVEL_INT_GAIN(valid);

    // Outer loop: position error -> horizontal speed setpoint, limited to the cruise speed
    const F32 ex = this->m_targetX - e.x;
    const F32 ey = this->m_targetY - e.y;
    const F32 distance = std::sqrt(ex * ex + ey * ey);
    F32 vx = 0.0f;
    F32 vy = 0.0f;
    if (distance > 1.0e-3f) {
        const F32 speed = std::min(cruiseSpeed, posGain * distance);
        vx = ex / distance * speed;
        vy = ey / distance * speed;
    }
    // Inner loop: speed error -> acceleration (vehicle tilt), PI with anti-windup
    const F32 errX = vx - e.vx;
    const F32 errY = vy - e.vy;
    this->m_integX = clamp(this->m_integX + intGain * errX * dt, -integLimit, integLimit);
    this->m_integY = clamp(this->m_integY + intGain * errY * dt, -integLimit, integLimit);
    accelX = hvelGain * errX + this->m_integX;
    accelY = hvelGain * errY + this->m_integY;
    const F32 accel = std::sqrt(accelX * accelX + accelY * accelY);
    if (accel > maxAccel) {
        accelX *= maxAccel / accel;
        accelY *= maxAccel / accel;
    }
}

void FlightCtrl ::computeTorques(F32 accelX, F32 accelY, F32 dt, F32& torqueRoll, F32& torquePitch, F32& torqueYaw) {
    torqueRoll = 0.0f;
    torquePitch = 0.0f;
    torqueYaw = 0.0f;
    if (not this->isFlying()) {
        this->m_rollCmd = 0.0f;
        this->m_pitchCmd = 0.0f;
        for (U32 i = 0; i < 3; i++) {
            this->m_attInt[i] = 0.0f;
        }
        return;
    }
    Fw::ParamValid valid;
    const StateEstimator::Estimate& e = this->m_nav.get();
    // Acceleration in the heading frame -> tilt of the thrust vector
    const F32 yaw = e.yaw;
    const F32 forward = std::cos(yaw) * accelX + std::sin(yaw) * accelY;
    const F32 left = -std::sin(yaw) * accelX + std::cos(yaw) * accelY;
    const F32 gravity = this->gravity();
    // Close to the ground at the end of a landing the vehicle must stay nearly level (touchdown on all legs)
    const bool finalApproach =
        ((this->m_mode == FlightMode::LANDING) || (this->m_mode == FlightMode::EMERGENCY_LANDING)) &&
        (this->m_agl < this->paramGet_FINAL_APPROACH_HEIGHT(valid));
    // (the tilt needed against the wind is still allowed, plus a small margin, but no maneuvers)
    const F32 windTilt =
        std::atan2(std::sqrt(this->m_integX * this->m_integX + this->m_integY * this->m_integY), gravity);
    const F32 tiltLimit = this->paramGet_MAX_TILT(valid);
    const F32 maxTilt =
        finalApproach ? std::min(windTilt + this->paramGet_FINAL_APPROACH_TILT(valid), tiltLimit) : tiltLimit;
    this->m_pitchCmd = clamp(std::atan2(forward, gravity), -maxTilt, maxTilt);
    this->m_rollCmd = clamp(-std::atan2(left * std::cos(this->m_pitchCmd), gravity), -maxTilt, maxTilt);

    // Attitude PID on the estimated angles and on the bias-corrected gyro rates; the integral
    // terms hold the steady torques (rotor flapping in forward flight, rotor imbalance in yaw)
    const F32 ixy = this->paramGet_VEHICLE_INERTIA_XY(valid);
    const F32 iz = this->paramGet_VEHICLE_INERTIA_Z(valid);
    const F32 attGain = this->paramGet_ATT_GAIN(valid);
    const F32 rateGain = this->paramGet_RATE_GAIN(valid);
    const F32 intGain = this->paramGet_ATT_INT_GAIN(valid);
    const F32 rollError = this->m_rollCmd - e.roll;
    const F32 pitchError = this->m_pitchCmd - e.pitch;
    const F32 yawError = wrapAngle(this->m_heading - yaw);
    // Integrate only once airborne: on the ground the vehicle cannot follow the commands
    if (not this->m_state.get_onGround()) {
        const F32 limit = this->paramGet_MAX_INTEGRAL_SHARE(valid) * this->paramGet_CONTROL_TORQUE_ARM(valid) *
                          this->paramGet_VEHICLE_MASS(valid) * gravity;
        this->m_attInt[0] = clamp(this->m_attInt[0] + ixy * intGain * rollError * dt, -limit, limit);
        this->m_attInt[1] = clamp(this->m_attInt[1] + ixy * intGain * pitchError * dt, -limit, limit);
        this->m_attInt[2] = clamp(this->m_attInt[2] + iz * intGain * 0.5f * yawError * dt, -limit, limit);
    }
    torqueRoll = ixy * (attGain * rollError - rateGain * e.p) + this->m_attInt[0];
    torquePitch = ixy * (attGain * pitchError - rateGain * e.q) + this->m_attInt[1];
    torqueYaw = iz * (this->paramGet_YAW_GAIN(valid) * yawError - this->paramGet_YAW_RATE_GAIN(valid) * e.r) +
                this->m_attInt[2];
}

void FlightCtrl ::updateMode(F32 dt) {
    Fw::ParamValid valid;
    const StateEstimator::Estimate& e = this->m_nav.get();

    // Loss and recovery of the vehicle
    if (this->m_state.get_crashed()) {
        if (this->m_mode != FlightMode::CRASHED) {
            this->setMode(FlightMode::CRASHED);
            this->log_WARNING_HI_VehicleLost();
        }
        return;
    }
    if (this->m_mode == FlightMode::CRASHED) {
        this->m_rangeLost = false;
        this->m_navLost = false;
        this->m_nav.reset();
        this->setMode(FlightMode::LANDED);
        this->log_ACTIVITY_HI_VehicleRecovered();
        return;
    }
    if ((this->m_mode == FlightMode::LANDED) || this->isAligning()) {
        return;
    }

    // Flight statistics
    const F32 hspeed = std::sqrt(e.vx * e.vx + e.vy * e.vy);
    this->m_flightTime += dt;
    if (this->navUsable()) {
        this->m_flightDistance += hspeed * dt;
    }
    this->m_maxAltitude = std::max(this->m_maxAltitude, this->m_agl);

    // Rotors at full power but still on the ground (heavy vehicle, no air): give up
    if ((this->m_mode == FlightMode::CLIMBING) && this->m_state.get_onGround() &&
        (this->m_flightTime > this->paramGet_TAKEOFF_TIMEOUT(valid))) {
        this->setMode(FlightMode::LANDED);
        this->log_WARNING_HI_TakeoffAborted(this->m_flightTime);
        return;
    }

    // An action at a route point ends with a mode change too (operator command, emergency)
    if (this->m_actionActive && (this->m_mode != FlightMode::HOVERING)) {
        this->m_actionActive = false;
    }
    // A search or a flight back ends with a flight mode change (operator command, emergency)
    if (this->m_searching && (this->m_mode != FlightMode::HOVERING)) {
        this->m_searching = false;
    }
    if (this->m_returning && (this->m_mode != FlightMode::HOVERING)) {
        this->m_returning = false;
    }
    if (this->m_searching) {
        this->m_searchTime += dt;
    }
    if (this->m_returning) {
        this->m_returnTime += dt;
    }

    if (this->checkSensors()) {
        return;
    }

    if (this->isAltitudeHold()) {
        // Safety check: keep enough battery to land
        const F32 reserve = this->paramGet_BATTERY_RESERVE(valid);
        const F32 battery = this->m_state.get_battery();
        const bool critical = battery < this->paramGet_BATTERY_CRITICAL(valid);
        // LOW_BATTERY_ACTION 1: home to land there, while above the critical level (on its way it carries on)
        if ((battery < reserve) && (not critical) && (not this->m_lowBatteryReturn) && (not this->m_navLost) &&
            (this->paramGet_LOW_BATTERY_ACTION(valid) == 1) &&
            (this->distanceTo(this->m_homeX, this->m_homeY) > this->paramGet_POSITION_TOLERANCE(valid))) {
            this->abandonRoute();
            this->m_searching = false;
            this->m_returning = false;
            this->m_lowBatteryReturn = true;
            this->startCruise(this->m_homeX, this->m_homeY, true);
            this->log_WARNING_HI_LowBatteryReturnHome(battery, reserve, this->distanceTo(this->m_homeX, this->m_homeY));
            return;
        }
        // (flying home only while it really cruises home: another command ends it, and lands)
        const bool goingHome = this->m_lowBatteryReturn && (this->m_mode == FlightMode::CRUISING) &&
                               this->m_landAtTarget && (this->m_targetX == this->m_homeX) &&
                               (this->m_targetY == this->m_homeY);
        if ((battery < reserve) && ((not goingHome) || critical)) {
            this->m_lowBatteryReturn = false;
            this->abandonRoute();
            this->m_searching = false;
            this->m_returning = false;
            this->stopPoint(this->m_targetX, this->m_targetY);
            this->setMode(FlightMode::EMERGENCY_LANDING);
            this->log_WARNING_HI_EmergencyLanding(this->m_state.get_battery(), reserve);
            return;
        }
        if (this->m_mode == FlightMode::CRUISING) {
            const bool arrived =
                this->distanceTo(this->m_targetX, this->m_targetY) < this->paramGet_POSITION_TOLERANCE(valid);
            if (arrived && (hspeed < this->paramGet_HSPEED_TOLERANCE(valid))) {
                if (this->m_routeActive) {
                    // The action of the point, then the next point of the route (or its end)
                    this->routePointReached();
                } else if (this->m_landAtTarget) {
                    this->setMode(FlightMode::LANDING);
                    this->log_ACTIVITY_HI_LandingStarted(this->m_agl);
                } else {
                    this->setMode(FlightMode::HOVERING);
                    this->log_ACTIVITY_HI_WaypointReached(this->m_targetX, this->m_targetY);
                }
            }
            return;
        }
        // Action at the point of the route reached (the vehicle hovers there meanwhile)
        if (this->m_actionActive) {
            this->updateRouteAction(dt);
            return;
        }
        const bool atTarget = std::fabs(this->m_target - this->m_agl) < this->paramGet_ALTITUDE_TOLERANCE(valid);
        const bool steady = std::fabs(e.vz) < this->paramGet_SPEED_TOLERANCE(valid);
        if (atTarget && steady && (this->m_mode != FlightMode::HOVERING)) {
            this->setMode(FlightMode::HOVERING);
            this->log_ACTIVITY_HI_AltitudeReached(this->m_agl);
        }
        return;
    }

    // LANDING or EMERGENCY_LANDING: flight ends at touchdown
    if (this->m_state.get_onGround()) {
        this->m_flightCount++;
        this->m_lowBatteryReturn = false;
        this->setMode(FlightMode::LANDED);
        this->log_ACTIVITY_HI_Landed(this->m_flightTime, this->m_maxAltitude, this->m_flightDistance);
    }
}

bool FlightCtrl ::checkSensors() {
    Fw::ParamValid valid;
    const F32 timeout = this->paramGet_SENSOR_TIMEOUT(valid);
    const bool airborne = not this->m_state.get_onGround();

    if ((not this->m_rangeLost) && airborne && (this->m_rangeAge > timeout)) {
        this->m_rangeLost = true;
        this->log_WARNING_HI_SensorLost(SensorId::RANGEFINDER);
    } else if (this->m_rangeLost && (this->m_rangeAge <= 0.0f)) {
        this->m_rangeLost = false;
        this->log_ACTIVITY_HI_SensorRecovered(SensorId::RANGEFINDER);
    }

    // Close to the ground the rotor downwash raises dust: losing the camera there is expected
    const bool lowFlight = this->m_agl < this->paramGet_NAV_MIN_AGL(valid);
    if ((not this->m_navLost) && airborne && (not lowFlight) && (this->m_navAge > this->paramGet_NAV_TIMEOUT(valid))) {
        this->m_navLost = true;
        this->log_WARNING_HI_SensorLost(SensorId::NAVCAM);
    } else if (this->m_navLost && (this->m_navAge <= 0.0f)) {
        this->m_navLost = false;
        this->log_ACTIVITY_HI_SensorRecovered(SensorId::NAVCAM);
    }

    // Camera lost (rangefinder still working): search for ground features before giving up. Over poorly
    // textured ground the camera may come and go: the search succeeds only with the camera valid for
    // NAV_STABLE_TIME, and its time limit holds even while the camera flickers
    // NAV_LOST_ACTION 1: first fly back to the last point where the camera saw the ground well (e.g. out of
    // a sand field), hover there as soon as the camera tracks again; the search follows if it does not
    if (this->m_returning) {
        if (this->m_rangeLost) {
            this->m_returning = false;  // no height without the rangefinder: land at once (below)
        } else if ((not this->m_navLost) && (this->m_navStable >= NAV_STABLE_TIME)) {
            this->finishNavReturn();
            return false;
        } else if ((this->m_returnTime < this->m_returnLimit) &&
                   ((this->distanceTo(this->m_goodX, this->m_goodY) > this->paramGet_POSITION_TOLERANCE(valid)) ||
                    (this->m_navAge <= NAV_STABLE_TIME))) {
            // On the way, or there with the camera coming and going (the edge of the poor ground is patchy):
            // hover there until it tracks steadily
            return false;
        } else {
            this->log_WARNING_LO_NavReturnFailed(this->m_returnTime);
            this->m_returning = false;
            this->m_returnDone = true;
        }
    } else if (this->isAltitudeHold() && this->m_navLost && (not this->m_rangeLost) && (not this->m_searching) &&
               (not this->m_returnDone) && this->m_goodKnown && (this->paramGet_NAV_LOST_ACTION(valid) == 1)) {
        const F32 distance = this->distanceTo(this->m_goodX, this->m_goodY);
        if ((distance > this->paramGet_POSITION_TOLERANCE(valid)) &&
            (distance <= this->paramGet_NAV_RETURN_MAX_DISTANCE(valid))) {
            this->startNavReturn();
            return false;
        }
        this->m_returnDone = true;  // too close or too far: search where the vehicle is
    }

    const F32 searchTime = this->paramGet_NAV_SEARCH_TIME(valid);
    bool searchFailed = false;
    if (this->m_searching && this->m_rangeLost) {
        this->m_searching = false;  // no height without the rangefinder: land at once (below)
    }
    if (this->m_searching) {
        if ((not this->m_navLost) && (this->m_navStable >= NAV_STABLE_TIME)) {
            this->finishNavSearch();
            return false;
        }
        if (this->m_searchTime < searchTime) {
            return false;
        }
        this->log_WARNING_HI_NavSearchFailed(this->m_searchTime);
        this->m_searching = false;
        searchFailed = true;
    } else if (this->isAltitudeHold() && this->m_navLost && (not this->m_rangeLost) && (searchTime > 0.0f) &&
               (this->paramGet_NAV_LOST_ACTION(valid) != 2)) {
        // (NAV_LOST_ACTION 2: no search, the emergency landing below at once)
        this->startNavSearch();
        // (a search resumed within SEARCH_BUDGET_RESET of the last one may have no time left)
        if (this->m_searchTime < searchTime) {
            return false;
        }
        this->log_WARNING_HI_NavSearchFailed(this->m_searchTime);
        this->m_searching = false;
        searchFailed = true;
    }

    if (this->isAltitudeHold() && (this->m_rangeLost || this->m_navLost || searchFailed)) {
        const StateEstimator::Estimate& e = this->m_nav.get();
        const SensorId sensor = this->m_rangeLost ? SensorId::RANGEFINDER : SensorId::NAVCAM;
        this->abandonRoute();
        this->m_searching = false;
        this->m_returning = false;
        this->m_targetX = e.x;
        this->m_targetY = e.y;
        this->setMode(FlightMode::EMERGENCY_LANDING);
        this->log_WARNING_HI_SensorEmergencyLanding(sensor);
        return true;
    }
    return false;
}

void FlightCtrl ::startNavSearch() {
    Fw::ParamValid valid;
    const StateEstimator::Estimate& e = this->m_nav.get();
    this->m_searching = true;
    // The camera lost again soon after a search: the same search goes on (its time is not given again),
    // so that the whole blind phase stays short
    if ((this->m_flightTime - this->m_lastSearchEnd) > SEARCH_BUDGET_RESET) {
        this->m_searchTime = 0.0f;
    }
    this->m_searchSavedTarget = this->m_target;
    this->m_searchResumeCruise = (this->m_mode == FlightMode::CRUISING);
    this->m_searchResumeX = this->m_targetX;
    this->m_searchResumeY = this->m_targetY;
    this->m_searchResumeLand = this->m_landAtTarget;
    // Height change of the search: negative = lower, where the camera resolves the small details of the
    // ground; positive = higher, a wider view (e.g. to see the edge of a sand field). Never above
    // MAX_ALTITUDE, never below MIN_CRUISE_AGL (nor below the current target if that is already lower)
    const F32 floor = std::min(this->m_target, this->paramGet_MIN_CRUISE_AGL(valid));
    const F32 searchTarget = this->m_target + this->paramGet_NAV_SEARCH_CLIMB(valid);
    this->m_target = std::min(std::max(searchTarget, floor), this->paramGet_MAX_ALTITUDE(valid));
    this->m_targetX = e.x;
    this->m_targetY = e.y;
    this->setMode(FlightMode::HOVERING);
    this->log_WARNING_LO_NavSearchStarted(this->m_target);
}

void FlightCtrl ::finishNavSearch() {
    this->m_searching = false;
    this->m_lastSearchEnd = this->m_flightTime;
    this->m_target = this->m_searchSavedTarget;
    this->log_ACTIVITY_HI_NavSearchSucceeded(this->m_searchTime);
    if (this->m_searchResumeCruise) {
        // Back on the way to the point (a route in progress continues from there)
        this->startCruise(this->m_searchResumeX, this->m_searchResumeY, this->m_searchResumeLand);
    } else {
        const StateEstimator::Estimate& e = this->m_nav.get();
        this->m_targetX = e.x;
        this->m_targetY = e.y;
    }
}

void FlightCtrl ::startNavReturn() {
    Fw::ParamValid valid;
    const StateEstimator::Estimate& e = this->m_nav.get();
    // The last good point is at the edge of the poor ground: go NAV_RETURN_MARGIN beyond it, on the way back
    const F32 back = this->distanceTo(this->m_goodX, this->m_goodY);
    const F32 margin = std::max(this->paramGet_NAV_RETURN_MARGIN(valid), 0.0f);
    this->m_goodX += (this->m_goodX - e.x) / back * margin;
    this->m_goodY += (this->m_goodY - e.y) / back * margin;
    const F32 distance = back + margin;
    this->abandonRoute();
    this->m_returning = true;
    this->m_returnTime = 0.0f;
    // Time to fly back at the return speed, with a margin for the stop and the wind, and for the camera to
    // track steadily there
    this->m_returnLimit =
        1.5f * distance / std::max(this->paramGet_NAV_RETURN_SPEED(valid), 0.1f) + 5.0f + 2.0f * NAV_STABLE_TIME;
    // (once the camera tracks again, even briefly, the normal position control also heads there)
    this->m_targetX = this->m_goodX;
    this->m_targetY = this->m_goodY;
    this->setMode(FlightMode::HOVERING);
    this->log_WARNING_LO_NavReturnStarted(distance);
}

void FlightCtrl ::finishNavReturn() {
    const StateEstimator::Estimate& e = this->m_nav.get();
    this->m_returning = false;
    this->m_returnDone = false;
    this->m_targetX = e.x;
    this->m_targetY = e.y;
    this->log_ACTIVITY_HI_NavReturnSucceeded(this->m_returnTime);
}

void FlightCtrl ::startRouteLeg(U32 index) {
    FW_ASSERT(index < this->m_routeLength, static_cast<FwAssertArgType>(index));
    const RoutePoint& p = this->m_route[index];
    this->m_routeIndex = index;
    this->m_routeActive = true;
    // The height of the leg applies on the way to the point
    this->m_target = p.altitude;
    this->startCruise(p.x, p.y, false);
    this->log_ACTIVITY_HI_RouteLegStarted(index + 1, p.x, p.y, p.altitude);
}

void FlightCtrl ::abandonRoute() {
    this->m_actionActive = false;
    if (this->m_routeActive) {
        this->m_routeActive = false;
        this->log_WARNING_LO_RouteAbandoned(this->m_routeIndex + 1);
    }
}

void FlightCtrl ::routePointReached() {
    const RoutePoint& p = this->m_route[this->m_routeIndex];
    if (p.action == MissionTestKit::RouteAction::NONE) {
        this->nextRoutePoint();
        return;
    }
    this->log_ACTIVITY_HI_RouteActionStarted(this->m_routeIndex + 1, p.action);
    if (p.action == MissionTestKit::RouteAction::LAND) {
        // The route ends here, with a landing at the point
        this->m_routeActive = false;
        this->log_ACTIVITY_HI_RouteCompleted(this->m_routeIndex + 1);
        this->m_landAtTarget = false;
        this->setMode(FlightMode::LANDING);
        this->log_ACTIVITY_HI_LandingStarted(this->m_agl);
        return;
    }
    // Hover at the point while the action goes on (the route stays active)
    this->m_actionActive = true;
    this->m_actionTime = 0.0f;
    this->m_actionTurned = 0.0f;
    this->m_photoTaken = false;
    this->setMode(FlightMode::HOVERING);
}

void FlightCtrl ::nextRoutePoint() {
    if (this->m_routeIndex + 1 < this->m_routeLength) {
        this->startRouteLeg(this->m_routeIndex + 1);
    } else {
        this->m_routeActive = false;
        this->setMode(FlightMode::HOVERING);
        this->log_ACTIVITY_HI_RouteCompleted(this->m_routeLength);
    }
}

void FlightCtrl ::updateRouteAction(F32 dt) {
    Fw::ParamValid valid;
    const RoutePoint& p = this->m_route[this->m_routeIndex];
    this->m_actionTime += dt;
    bool done = false;
    switch (p.action) {
        case MissionTestKit::RouteAction::HOLD:
            done = this->m_actionTime >= p.value;
            break;
        case MissionTestKit::RouteAction::LOOK_AROUND: {
            // The held heading turns at LOOK_AROUND_RATE: the attitude controller follows it
            const F32 step = std::max(this->paramGet_LOOK_AROUND_RATE(valid), 1.0f) / RAD_TO_DEG * dt;
            const F32 left = p.value - this->m_actionTurned;
            const F32 turn = std::min(step, std::max(left, 0.0f));
            this->m_heading = wrapAngle(this->m_heading + turn);
            this->m_actionTurned += turn;
            // Done once the whole angle is turned and the vehicle is back on the held heading
            done = (left <= 0.0f) && (std::fabs(wrapAngle(this->m_heading - this->m_nav.get().yaw)) < 0.05f);
            break;
        }
        case MissionTestKit::RouteAction::PHOTO: {
            // Steady hover first (no motion blur), then the picture, then a moment for the camera
            const F32 settle = std::max(this->paramGet_PHOTO_SETTLE_TIME(valid), 0.0f);
            if ((not this->m_photoTaken) && (this->m_actionTime >= settle)) {
                this->takePhoto();
                this->m_photoTaken = true;
            }
            done = this->m_photoTaken && (this->m_actionTime >= settle + 0.5f);
            break;
        }
        default:
            done = true;
            break;
    }
    if (done) {
        this->m_actionActive = false;
        this->log_ACTIVITY_HI_RouteActionDone(this->m_routeIndex + 1, p.action);
        this->nextRoutePoint();
    }
}

void FlightCtrl ::takePhoto() {
    this->m_photos++;
    this->log_ACTIVITY_HI_PhotoRequested(this->m_photos);
}

void FlightCtrl ::setMode(FlightMode::T mode) {
    // Modes are only set by the flight software itself
    FW_ASSERT(FlightMode(mode).isValid(), static_cast<FwAssertArgType>(mode));
    if (this->m_mode != mode) {
        this->log_ACTIVITY_LO_ModeChanged(this->m_mode, mode);
        this->m_mode = mode;
        this->tlmWrite_Mode(this->m_mode);
    }
}

bool FlightCtrl ::isAltitudeHold() const {
    return (this->m_mode == FlightMode::CLIMBING) || (this->m_mode == FlightMode::HOVERING) ||
           (this->m_mode == FlightMode::DESCENDING) || (this->m_mode == FlightMode::CRUISING);
}

bool FlightCtrl ::isFlying() const {
    return this->isAltitudeHold() || (this->m_mode == FlightMode::LANDING) ||
           (this->m_mode == FlightMode::EMERGENCY_LANDING);
}

void FlightCtrl ::powerOn() {
    this->m_nav.reset();
    this->m_rangeLost = false;
    this->m_navLost = false;
    this->m_lowBatteryReturn = false;
    this->m_rangeAge = 0.0f;
    this->m_navAge = 0.0f;
    this->m_navStable = 0.0f;
    this->m_lastSearchEnd = -1.0e9f;
    this->m_agl = 0.0f;
    this->m_target = 0.0f;
    this->m_targetX = 0.0f;
    this->m_targetY = 0.0f;
    this->m_homeX = 0.0f;
    this->m_homeY = 0.0f;
    this->m_landAtTarget = false;
    this->m_integX = 0.0f;
    this->m_integY = 0.0f;
    for (U32 i = 0; i < 3; i++) {
        this->m_attInt[i] = 0.0f;
    }
    // The route stays planned, but is not being flown any more
    this->m_routeActive = false;
    this->m_routeIndex = 0;
    this->m_searching = false;
    this->m_returning = false;
    this->m_returnDone = false;
    this->m_goodKnown = false;
    this->m_actionActive = false;
    this->m_photos = 0;
    // A lost vehicle is recovered by the mode logic (VehicleRecovered event)
    if ((this->m_mode != FlightMode::LANDED) && (this->m_mode != FlightMode::CRASHED)) {
        this->setMode(FlightMode::LANDED);
    }
}

bool FlightCtrl ::isAligning() const {
    return (this->m_mode == FlightMode::CLIMBING) && this->m_state.get_onGround() && (not this->m_nav.calibrated());
}

bool FlightCtrl ::navUsable() {
    // Gaps of the camera solutions are bridged by the navigation filter up to NAV_TIMEOUT
    Fw::ParamValid valid;
    return (not this->m_navLost) && (this->m_navAge < this->paramGet_NAV_TIMEOUT(valid));
}

bool FlightCtrl ::checkAltitude(F32 altitude) {
    Fw::ParamValid valid;
    const F32 maxAltitude = this->paramGet_MAX_ALTITUDE(valid);
    if ((altitude <= 0.0f) || (altitude > maxAltitude)) {
        this->log_WARNING_LO_AltitudeOutOfRange(altitude, maxAltitude);
        return false;
    }
    return true;
}

bool FlightCtrl ::checkCruise(F32 x, F32 y, Fw::CmdResponse& response) {
    Fw::ParamValid valid;
    const F32 geofence = this->paramGet_GEOFENCE(valid);
    if ((std::fabs(x) > geofence) || (std::fabs(y) > geofence)) {
        this->log_WARNING_LO_GeofenceViolation(x, y, geofence);
        response = Fw::CmdResponse::VALIDATION_ERROR;
        return false;
    }
    const F32 minimum = this->paramGet_MIN_CRUISE_AGL(valid);
    if (this->m_target < minimum) {
        this->log_WARNING_LO_CruiseAltitudeTooLow(this->m_target, minimum);
        response = Fw::CmdResponse::EXECUTION_ERROR;
        return false;
    }
    response = Fw::CmdResponse::OK;
    return true;
}

void FlightCtrl ::stopPoint(F32& x, F32& y) const {
    // Braking at 70% of the largest horizontal acceleration: the stop distance is v^2 / (2 a)
    const StateEstimator::Estimate& e = this->m_nav.get();
    const F32 speed = std::sqrt(e.vx * e.vx + e.vy * e.vy);
    const F32 ahead = speed / (2.0f * std::max(0.7f * this->m_perf.maxTiltAccel, 0.1f));
    x = e.x + e.vx * ahead;
    y = e.y + e.vy * ahead;
}

F32 FlightCtrl ::distanceTo(F32 x, F32 y) const {
    const StateEstimator::Estimate& e = this->m_nav.get();
    const F32 dx = x - e.x;
    const F32 dy = y - e.y;
    return std::sqrt(dx * dx + dy * dy);
}

void FlightCtrl ::startCruise(F32 x, F32 y, bool landAtTarget) {
    this->m_targetX = x;
    this->m_targetY = y;
    this->m_landAtTarget = landAtTarget;
    this->setMode(FlightMode::CRUISING);
}

void FlightCtrl ::writeTelemetry() {
    const StateEstimator::Estimate& e = this->m_nav.get();
    this->tlmWrite_Mode(this->m_mode);
    this->tlmWrite_TargetAltitude(this->m_target);
    this->tlmWrite_MeasuredAgl(this->m_agl);
    this->tlmWrite_PositionX(e.x);
    this->tlmWrite_PositionY(e.y);
    this->tlmWrite_TargetX(this->m_targetX);
    this->tlmWrite_TargetY(this->m_targetY);
    this->tlmWrite_DistanceToTarget(this->distanceTo(this->m_targetX, this->m_targetY));
    this->tlmWrite_ThrustCmd(this->m_thrust);
    this->tlmWrite_FlightTime(this->m_flightTime);
    this->tlmWrite_FlightMaxAltitude(this->m_maxAltitude);
    this->tlmWrite_FlightDistance(this->m_flightDistance);
    this->tlmWrite_FlightCount(this->m_flightCount);
    this->tlmWrite_Roll(e.roll * RAD_TO_DEG);
    this->tlmWrite_Pitch(e.pitch * RAD_TO_DEG);
    this->tlmWrite_Heading(e.yaw * RAD_TO_DEG);
    this->tlmWrite_RollCmd(this->m_rollCmd * RAD_TO_DEG);
    this->tlmWrite_PitchCmd(this->m_pitchCmd * RAD_TO_DEG);
    this->tlmWrite_WindCompensation(std::sqrt(this->m_integX * this->m_integX + this->m_integY * this->m_integY));
    this->tlmWrite_RangeValid(this->m_state.get_rangeValid());
    this->tlmWrite_NavValid(this->m_state.get_navValid());
    this->tlmWrite_NavFeatures(this->m_state.get_navFeatures());
    this->tlmWrite_VerticalSpeed(e.vz);
    this->tlmWrite_GyroBiasX(e.bias[0] * RAD_TO_DEG);
    this->tlmWrite_GyroBiasY(e.bias[1] * RAD_TO_DEG);
    this->tlmWrite_GyroBiasZ(e.bias[2] * RAD_TO_DEG);
    this->tlmWrite_RouteLength(this->m_routeLength);
    this->tlmWrite_RouteIndex(this->m_routeActive ? this->m_routeIndex + 1 : 0);
    this->tlmWrite_NavSearching(this->m_searching);
    this->tlmWrite_NavReturning(this->m_returning);
    this->tlmWrite_RouteActionNow(this->m_actionActive ? this->m_route[this->m_routeIndex].action
                                                       : MissionTestKit::RouteAction::NONE);
    this->tlmWrite_PhotoCount(this->m_photos);
    // Performance in the current world
    Fw::ParamValid valid;
    const Performance& p = this->m_perf;
    const F32 measuredGravity = this->m_nav.gravity();
    this->tlmWrite_MeasuredGravity((measuredGravity > 0.0f) ? measuredGravity : this->paramGet_GRAVITY(valid));
    this->tlmWrite_AirDensity(p.density);
    const F32 radius = std::max(this->paramGet_ROTOR_RADIUS(valid), 0.01f);
    this->tlmWrite_HoverRpm(p.hoverTipSpeed / radius * 60.0f / (2.0f * PI));
    this->tlmWrite_ThrustMargin(p.thrustMargin);
    this->tlmWrite_MaxAirspeed(p.maxAirspeed);
    this->tlmWrite_MaxTiltAccel(p.maxTiltAccel);
    this->tlmWrite_BlindThrustRatio(p.blindThrustRatio);
}

// ----------------------------------------------------------------------
// Handler implementations for commands
// ----------------------------------------------------------------------

void FlightCtrl ::TAKEOFF_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 altitude) {
    Fw::ParamValid valid;
    if ((this->m_mode != FlightMode::LANDED) || (not this->m_state.get_onGround())) {
        this->log_WARNING_LO_CommandRefused(this->m_mode);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    if (not this->checkAltitude(altitude)) {
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    const F32 reserve = this->paramGet_BATTERY_RESERVE(valid);
    if (this->m_state.get_battery() <= reserve) {
        this->log_WARNING_LO_TakeoffRefusedBattery(this->m_state.get_battery(), reserve);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    // Never take off blind
    if ((not this->m_state.get_rangeValid()) || (not this->m_state.get_navValid())) {
        this->log_WARNING_LO_TakeoffRefusedSensor(this->m_state.get_rangeValid() ? SensorId::NAVCAM
                                                                                 : SensorId::RANGEFINDER);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    // The takeoff point is home; climb vertically above it keeping the current heading
    const StateEstimator::Estimate& e = this->m_nav.get();
    this->m_homeX = e.x;
    this->m_homeY = e.y;
    this->m_targetX = this->m_homeX;
    this->m_targetY = this->m_homeY;
    this->m_heading = e.yaw;
    this->m_landAtTarget = false;
    this->m_target = altitude;
    this->m_integX = 0.0f;
    this->m_integY = 0.0f;
    this->m_rangeAge = 0.0f;
    this->m_navAge = 0.0f;
    this->m_rangeLost = false;
    this->m_navLost = false;
    this->m_navStable = 0.0f;
    this->m_lastSearchEnd = -1.0e9f;
    this->m_goodKnown = false;
    this->m_returning = false;
    this->m_returnDone = false;
    this->m_flightTime = 0.0f;
    this->m_maxAltitude = 0.0f;
    this->m_flightDistance = 0.0f;
    // Values loaded from the ground (AUTO_ADAPT 0): a warning when the vehicle measures something else
    if (not this->autoAdapt()) {
        const F32 measuredGravity = this->m_nav.gravity();
        const F32 loadedGravity = this->paramGet_GRAVITY(valid);
        if ((measuredGravity > 0.0f) &&
            (std::fabs(measuredGravity - loadedGravity) > MISMATCH_SHARE * std::max(loadedGravity, 0.01f))) {
            this->log_WARNING_LO_ParameterMismatch(Fw::String("gravity"), measuredGravity, loadedGravity);
        }
        const F32 loadedDensity = this->paramGet_AIR_DENSITY(valid);
        if ((this->m_airDensity >= 0.0f) &&
            (std::fabs(this->m_airDensity - loadedDensity) > MISMATCH_SHARE * std::max(loadedDensity, 1.0e-4f))) {
            this->log_WARNING_LO_ParameterMismatch(Fw::String("air density"), this->m_airDensity, loadedDensity);
        }
    }
    this->setMode(FlightMode::CLIMBING);
    this->log_ACTIVITY_HI_TakeoffStarted(altitude);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void FlightCtrl ::GOTO_ALTITUDE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 altitude) {
    if (not this->isAltitudeHold()) {
        this->log_WARNING_LO_CommandRefused(this->m_mode);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    if (not this->checkAltitude(altitude)) {
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    this->m_target = altitude;
    if (this->m_mode != FlightMode::CRUISING) {
        this->setMode((altitude > this->m_agl) ? FlightMode::CLIMBING : FlightMode::DESCENDING);
    }
    this->log_ACTIVITY_HI_NewTargetAltitude(altitude);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void FlightCtrl ::GOTO_POSITION_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 x, F32 y) {
    // Not before the liftoff (the takeoff must complete first), not without the camera (no position)
    if ((not this->isAltitudeHold()) || this->m_state.get_onGround() || this->m_navLost) {
        this->log_WARNING_LO_CommandRefused(this->m_mode);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    Fw::CmdResponse response;
    if (not this->checkCruise(x, y, response)) {
        this->cmdResponse_out(opCode, cmdSeq, response);
        return;
    }
    this->abandonRoute();
    this->startCruise(x, y, false);
    this->log_ACTIVITY_HI_WaypointAccepted(x, y, this->distanceTo(x, y));
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void FlightCtrl ::RETURN_HOME_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    if ((not this->isAltitudeHold()) || this->m_state.get_onGround() || this->m_navLost) {
        this->log_WARNING_LO_CommandRefused(this->m_mode);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    Fw::CmdResponse response;
    if (not this->checkCruise(this->m_homeX, this->m_homeY, response)) {
        this->cmdResponse_out(opCode, cmdSeq, response);
        return;
    }
    this->abandonRoute();
    this->startCruise(this->m_homeX, this->m_homeY, true);
    this->log_ACTIVITY_HI_ReturningHome(this->m_homeX, this->m_homeY);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void FlightCtrl ::LAND_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    if (this->m_mode == FlightMode::LANDING) {
        // Already landing: nothing to do
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
        return;
    }
    if (not this->isAltitudeHold()) {
        this->log_WARNING_LO_CommandRefused(this->m_mode);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    if (this->m_state.get_onGround()) {
        // Still on the pad (calibrating or spinning up): the takeoff is cancelled, no flight happened
        this->setMode(FlightMode::LANDED);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
        return;
    }
    // Stop and land where the vehicle can stop: ahead of it if it is moving (braking at the largest
    // horizontal acceleration, with a margin), so that it does not fly back to where the command found it
    this->abandonRoute();
    this->stopPoint(this->m_targetX, this->m_targetY);
    this->m_landAtTarget = false;
    this->setMode(FlightMode::LANDING);
    this->log_ACTIVITY_HI_LandingStarted(this->m_agl);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void FlightCtrl ::ROUTE_ADD_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 x, F32 y, F32 altitude) {
    Fw::ParamValid valid;
    // Points are checked when they are added: the whole route is valid when it starts
    if (this->m_routeLength >= MAX_ROUTE_POINTS) {
        this->log_WARNING_LO_RouteFull(MAX_ROUTE_POINTS);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    const F32 geofence = this->paramGet_GEOFENCE(valid);
    if ((std::fabs(x) > geofence) || (std::fabs(y) > geofence)) {
        this->log_WARNING_LO_GeofenceViolation(x, y, geofence);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    if (not this->checkAltitude(altitude)) {
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    const F32 minimum = this->paramGet_MIN_CRUISE_AGL(valid);
    if (altitude < minimum) {
        this->log_WARNING_LO_CruiseAltitudeTooLow(altitude, minimum);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    this->m_route[this->m_routeLength] = RoutePoint{x, y, altitude, MissionTestKit::RouteAction::NONE, 0.0f};
    this->m_routeLength++;
    this->log_ACTIVITY_HI_RoutePointAdded(this->m_routeLength, x, y, altitude);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void FlightCtrl ::ROUTE_CLEAR_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    if (this->m_routeActive) {
        // Stop where the vehicle is
        this->abandonRoute();
        if (this->m_mode == FlightMode::CRUISING) {
            const StateEstimator::Estimate& e = this->m_nav.get();
            this->m_targetX = e.x;
            this->m_targetY = e.y;
            this->setMode(FlightMode::HOVERING);
        }
    }
    this->m_routeLength = 0;
    this->m_routeIndex = 0;
    this->log_ACTIVITY_HI_RouteCleared();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void FlightCtrl ::ROUTE_START_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    if ((not this->isAltitudeHold()) || this->m_state.get_onGround() || this->m_navLost) {
        this->log_WARNING_LO_CommandRefused(this->m_mode);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    if (this->m_routeLength == 0) {
        this->log_WARNING_LO_RouteEmpty();
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    this->m_searching = false;
    this->m_returning = false;
    this->log_ACTIVITY_HI_RouteStarted(this->m_routeLength);
    this->startRouteLeg(0);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void FlightCtrl ::ROUTE_POINT_ACTION_cmdHandler(FwOpcodeType opCode,
                                                U32 cmdSeq,
                                                const MissionTestKit::RouteAction& action,
                                                F32 value) {
    // For the last point added, while the route is not being flown
    const bool holdOk = (action != MissionTestKit::RouteAction::HOLD) || ((value > 0.0f) && (value <= 120.0f));
    const bool turnOk = (action != MissionTestKit::RouteAction::LOOK_AROUND) || ((value >= 0.0f) && (value <= 720.0f));
    if ((this->m_routeLength == 0) || this->m_routeActive || (not action.isValid()) || (not holdOk) || (not turnOk) ||
        (not std::isfinite(value))) {
        this->log_WARNING_LO_RouteActionRefused(action, value);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    RoutePoint& p = this->m_route[this->m_routeLength - 1];
    p.action = action.e;
    // LOOK_AROUND: degrees on the ground, radians on board (0: a full turn)
    p.value = (action == MissionTestKit::RouteAction::LOOK_AROUND) ? ((value > 0.0f) ? value : 360.0f) / RAD_TO_DEG : value;
    this->log_ACTIVITY_HI_RouteActionSet(this->m_routeLength, action, value);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void FlightCtrl ::TAKE_PHOTO_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->takePhoto();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void FlightCtrl ::SET_HEADING_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 heading) {
    // On the ground only: the heading of a vehicle at rest, before the takeoff
    if ((this->m_mode != FlightMode::LANDED) || (not this->m_state.get_onGround())) {
        this->log_WARNING_LO_CommandRefused(this->m_mode);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    if (not std::isfinite(heading)) {
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    this->m_nav.setHeading(wrapAngle(heading / RAD_TO_DEG));
    this->log_ACTIVITY_HI_HeadingSet(heading);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

}  // namespace MissionTestKit
