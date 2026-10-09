// ======================================================================
// \title  AdcsCtrl.cpp
// \brief  cpp file for the attitude determination and control software of the CubeSat
//
// Estimation at 10 Hz: the gyros (minus their estimated bias) propagate the attitude, each star tracker
// solution corrects it (STAR_GAIN) and the bias (BIAS_GAIN). Control: quaternion feedback on the reaction
// wheels, T = I (wn^2 e + 2 z wn (w_ref - w)) + w x (I w + h), with the rate of the target frame (the orbit
// turns the nadir); detumbling by rate damping; safe mode on the sun sensors alone. The thrusters dump the
// momentum of the wheels while the wheels hold the attitude.
// ======================================================================

#include "MissionTestKit/AdcsCtrl/AdcsCtrl.hpp"

#include <Fw/Types/Assert.hpp>

#include <algorithm>
#include <cmath>

namespace MissionTestKit {

constexpr U32 AdcsCtrl::CONTROL_STEPS_PER_TICK;
constexpr F32 AdcsCtrl::CONTROL_PERIOD;
constexpr F32 AdcsCtrl::DETUMBLE_CALM_TIME;
constexpr F32 AdcsCtrl::CAMERA_FIRST_ANGLE;

using Space::Quat;
using Space::Vec;

namespace {
constexpr F64 DEG = Space::PI / 180.0;
const Vec SUN = {1.0, 0.0, 0.0};
const Vec CAMERA = {0.0, 0.0, 1.0};
const Vec PANELS = {1.0, 0.0, 0.0};

F64 clampF(F64 value, F64 low, F64 high) {
    return std::min(std::max(value, low), high);
}

Vec fromArray(const MissionTestKit::Vec3& a) {
    return Vec{static_cast<F64>(a[0]), static_cast<F64>(a[1]), static_cast<F64>(a[2])};
}

MissionTestKit::Vec3 toArray(const Vec& v) {
    return MissionTestKit::Vec3({static_cast<F32>(v.x), static_cast<F32>(v.y), static_cast<F32>(v.z)});
}

MissionTestKit::SatState initialState() {
    MissionTestKit::SatState state;
    state.set_battery(100.0f);
    state.set_propellant(100.0f);
    return state;
}
}  // namespace

// ----------------------------------------------------------------------
// Construction
// ----------------------------------------------------------------------

AdcsCtrl ::AdcsCtrl(const char* const compName)
    : AdcsCtrlComponentBase(compName),
      m_mode(MissionTestKit::AdcsMode::DETUMBLE),
      m_state(initialState()),
      m_fresh(false),
      m_q(Space::identity()),
      m_w{0.0, 0.0, 0.0},
      m_bias{0.0, 0.0, 0.0},
      m_attValid(false),
      m_starLost(0.0f),
      m_calm(0.0f),
      m_dumping(false),
      m_targetSet(false),
      m_targetLat(0.0f),
      m_targetLon(0.0f),
      m_targetVisible(false),
      m_qTargetPrev(Space::identity()),
      m_targetPrevValid(false),
      m_pointingError(180.0),
      m_imaging(false),
      m_images(0) {}

AdcsCtrl ::~AdcsCtrl() {}

AdcsCtrl::Estimate AdcsCtrl ::getEstimate() const {
    return Estimate{this->m_q, this->m_w, this->m_bias, this->m_attValid, this->m_pointingError};
}

MissionTestKit::AdcsMode AdcsCtrl ::getMode() const {
    return this->m_mode;
}

// ----------------------------------------------------------------------
// Control loop
// ----------------------------------------------------------------------

void AdcsCtrl ::schedIn_handler(FwIndexType portNum, U32 context) {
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

MissionTestKit::SatStatus AdcsCtrl ::status() const {
    MissionTestKit::SatStatus status;
    status.set_mode(this->m_mode);
    status.set_pointingError(static_cast<F32>(this->m_pointingError));
    status.set_imaging(this->m_imaging);
    return status;
}

void AdcsCtrl ::controlStep() {
    Vec wheel = {0.0, 0.0, 0.0}, thruster = {0.0, 0.0, 0.0};
    this->computeTorques(wheel, thruster);
    const F64 previous = this->m_state.get_sampleTime();
    this->m_state = this->stepOut_out(0, toArray(wheel), toArray(thruster), CONTROL_PERIOD, this->status());
    // (a picture is requested for one step)
    this->m_imaging = false;
    this->m_fresh = (this->m_state.get_sampleTime() != previous);
    if (this->m_state.get_sampleTime() < previous) {
        this->powerOn();
        return;
    }
    if (this->m_fresh) {
        this->updateEstimates(CONTROL_PERIOD);
        this->updateMode(CONTROL_PERIOD);
    }
}

F64 AdcsCtrl ::wheelShare() const {
    Fw::ParamValid valid;
    const Vec h = fromArray(this->m_state.get_wheelMomentum());
    const F64 largest = std::max(std::fabs(h.x), std::max(std::fabs(h.y), std::fabs(h.z)));
    return largest /
           std::max(static_cast<F64>(const_cast<AdcsCtrl*>(this)->paramGet_WHEEL_MAX_MOMENTUM(valid)), 1.0e-9);
}

void AdcsCtrl ::updateEstimates(F32 dt) {
    Fw::ParamValid valid;
    const MissionTestKit::SatState& m = this->m_state;
    const F64 h = static_cast<F64>(dt);
    this->m_w = fromArray(m.get_gyro()) - this->m_bias;
    if (this->m_attValid) {
        this->m_q = Space::propagate(this->m_q, this->m_w, h);
    }
    if (m.get_starValid()) {
        const MissionTestKit::Quat4& s = m.get_starQuat();
        const Quat star = Space::normalized(
            Quat{static_cast<F64>(s[0]), static_cast<F64>(s[1]), static_cast<F64>(s[2]), static_cast<F64>(s[3])});
        if (not this->m_attValid) {
            // First solution since the power-on: the attitude is known from now on
            this->m_q = star;
            this->m_attValid = true;
        } else {
            const Vec e = Space::errorVector(this->m_q, star);
            const F64 gain = clampF(static_cast<F64>(this->paramGet_STAR_GAIN(valid)), 0.0, 1.0);
            this->m_q = Space::normalized(Space::mul(this->m_q, Space::axisAngle(e, gain * Space::norm(e))));
            // The attitude ran ahead of the stars: the gyros read too much
            this->m_bias = this->m_bias - static_cast<F64>(this->paramGet_BIAS_GAIN(valid)) * e;
        }
    }
    const bool pointing = (this->m_mode == MissionTestKit::AdcsMode::NADIR) || (this->m_mode == MissionTestKit::AdcsMode::TARGET);
    this->m_starLost = (pointing && (not m.get_starValid())) ? this->m_starLost + dt : 0.0f;
}

void AdcsCtrl ::updateMode(F32 dt) {
    Fw::ParamValid valid;
    const F64 rate = Space::norm(this->m_w) / DEG;
    if (this->m_mode == MissionTestKit::AdcsMode::DETUMBLE) {
        this->m_calm = (rate < static_cast<F64>(this->paramGet_DETUMBLE_DONE_RATE(valid))) ? this->m_calm + dt : 0.0f;
        if (this->m_calm >= DETUMBLE_CALM_TIME) {
            this->safeMode(MissionTestKit::SafeReason::DETUMBLED, MissionTestKit::AdcsMode::SUN_SAFE);
        }
        return;
    }
    if (rate > static_cast<F64>(this->paramGet_DETUMBLE_START_RATE(valid))) {
        this->safeMode(MissionTestKit::SafeReason::RATE_HIGH, MissionTestKit::AdcsMode::DETUMBLE);
        return;
    }
    if ((this->m_mode == MissionTestKit::AdcsMode::NADIR) || (this->m_mode == MissionTestKit::AdcsMode::TARGET)) {
        if (this->m_state.get_battery() < this->paramGet_BATTERY_RESERVE(valid)) {
            this->safeMode(MissionTestKit::SafeReason::BATTERY, MissionTestKit::AdcsMode::SUN_SAFE);
        } else if (this->m_starLost > this->paramGet_STAR_LOST_LIMIT(valid)) {
            this->safeMode(MissionTestKit::SafeReason::STAR_TRACKER_LOST, MissionTestKit::AdcsMode::SUN_SAFE);
        }
    }
}

bool AdcsCtrl ::targetAttitude(Quat& q, Vec& boresight) {
    const Vec r = fromArray(this->m_state.get_position());
    if (this->m_mode == MissionTestKit::AdcsMode::TARGET) {
        const Vec ground = Space::surfacePoint(static_cast<F64>(this->m_targetLat), static_cast<F64>(this->m_targetLon),
                                               this->m_state.get_sampleTime());
        boresight = Space::unit(ground - r);
        // Above the horizon of the target: the CubeSat is on the side of Mars that sees it
        this->m_targetVisible = Space::dot(Space::unit(ground), Space::unit(r - ground)) > 0.0;
    } else {
        boresight = Space::unit(-r);
        this->m_targetVisible = true;
    }
    q = Space::pointing(boresight, SUN);
    return true;
}

void AdcsCtrl ::computeTorques(Vec& wheel, Vec& thruster) {
    Fw::ParamValid valid;
    wheel = Vec{0.0, 0.0, 0.0};
    thruster = Vec{0.0, 0.0, 0.0};
    if (this->m_state.get_battery() <= 0.0f) {
        return;
    }
    const Vec inertia = {static_cast<F64>(this->paramGet_INERTIA_X(valid)),
                         static_cast<F64>(this->paramGet_INERTIA_Y(valid)),
                         static_cast<F64>(this->paramGet_INERTIA_Z(valid))};
    const F64 wn = static_cast<F64>(this->paramGet_BANDWIDTH(valid));
    const F64 zeta = static_cast<F64>(this->paramGet_DAMPING(valid));
    const F64 maxTorque = static_cast<F64>(this->paramGet_WHEEL_MAX_TORQUE(valid));
    const Vec w = this->m_w;
    const Vec h = fromArray(this->m_state.get_wheelMomentum());
    const Vec iw = {inertia.x * w.x, inertia.y * w.y, inertia.z * w.z};
    const Vec gyroscopic = Space::cross(w, iw + h);
    auto scaled = [&inertia](const Vec& a) { return Vec{inertia.x * a.x, inertia.y * a.y, inertia.z * a.z}; };
    // A large error is slewed at MAX_SLEW_RATE at most: the error is limited to what asks for that rate
    const F64 maxError =
        2.0 * zeta * static_cast<F64>(this->paramGet_MAX_SLEW_RATE(valid)) * DEG / std::max(wn, 1.0e-6);
    auto limited = [maxError](const Vec& e) {
        const F64 n = Space::norm(e);
        return (n > maxError) ? (maxError / n) * e : e;
    };
    Vec torque = {0.0, 0.0, 0.0};

    if (this->m_mode == MissionTestKit::AdcsMode::DETUMBLE) {
        torque = -static_cast<F64>(this->paramGet_DETUMBLE_GAIN(valid)) * w;
        this->m_targetPrevValid = false;
    } else if (this->m_mode == MissionTestKit::AdcsMode::SUN_SAFE) {
        // Panels to the Sun with the sun sensors; in the shadow, the rates held at zero
        Vec e = {0.0, 0.0, 0.0};
        if (this->m_state.get_sunValid()) {
            const Vec s = fromArray(this->m_state.get_sunBody());
            const F64 a = Space::angle(PANELS, s);
            e = limited(a * Space::unit(Space::cross(PANELS, s)));
            this->m_pointingError = a / DEG;
        }
        torque = scaled(wn * wn * e - 2.0 * zeta * wn * w) + gyroscopic;
        this->m_targetPrevValid = false;
    } else if (this->m_attValid) {
        Quat qt;
        Vec boresight;
        this->targetAttitude(qt, boresight);
        // The rate of the target frame (the orbit turns the nadir), from the target of the previous step
        Vec wRef = {0.0, 0.0, 0.0};
        if (this->m_targetPrevValid) {
            // (in the frame of the target, turned into the body frame)
            wRef = Space::unrotate(this->m_q, Space::rotate(qt, (1.0 / static_cast<F64>(CONTROL_PERIOD)) *
                                                                    Space::errorVector(this->m_qTargetPrev, qt)));
        }
        this->m_qTargetPrev = qt;
        this->m_targetPrevValid = true;
        // Far from the target the camera goes first, the shortest way (a rotation about the axis square to the
        // camera and to the target); close to it the whole attitude, the solar panels to the Sun too. Correcting
        // the whole attitude from far made the camera wander away before it came (the slew is the shortest
        // rotation of the body, not of the camera)
        // (close to it the panels turn to the Sun about the camera axis itself: that does not move the camera)
        const Vec seen = Space::unrotate(this->m_q, boresight);
        const F64 off = Space::angle(CAMERA, seen);
        const Vec align = (off > 1.0e-9) ? off * Space::unit(Space::cross(CAMERA, seen)) : Vec{0.0, 0.0, 0.0};
        const F64 roll = Space::dot(Space::errorVector(this->m_q, qt), CAMERA);
        // (each part slewed at its own limited rate: a long roll does not slow the camera down)
        const Vec e = (off > static_cast<F64>(CAMERA_FIRST_ANGLE) * DEG) ? limited(align)
                                                                         : limited(align) + limited(roll * CAMERA);
        torque = scaled(wn * wn * e + 2.0 * zeta * wn * (wRef - w)) + gyroscopic;
        this->m_pointingError = off / DEG;
    }

    // Momentum dump: the thrusters push the wheels back towards rest, the wheels hold the attitude
    const F64 share = this->wheelShare();
    if ((not this->m_dumping) && (share > static_cast<F64>(this->paramGet_DUMP_START(valid))) &&
        (this->m_state.get_propellant() > 0.0f)) {
        this->m_dumping = true;
        this->log_ACTIVITY_HI_DumpStarted(static_cast<F32>(100.0 * share));
    }
    if (this->m_dumping) {
        if ((share < static_cast<F64>(this->paramGet_DUMP_STOP(valid))) || (this->m_state.get_propellant() <= 0.0f)) {
            this->m_dumping = false;
            this->log_ACTIVITY_HI_DumpDone(static_cast<F32>(100.0 * share));
        } else {
            const F64 t = static_cast<F64>(this->paramGet_THRUSTER_TORQUE(valid));
            const F64 maxMomentum = std::max(static_cast<F64>(this->paramGet_WHEEL_MAX_MOMENTUM(valid)), 1.0e-9);
            // Proportional near zero, not to chatter around it
            thruster = Vec{-t * clampF(h.x / (0.05 * maxMomentum), -1.0, 1.0),
                           -t * clampF(h.y / (0.05 * maxMomentum), -1.0, 1.0),
                           -t * clampF(h.z / (0.05 * maxMomentum), -1.0, 1.0)};
        }
    }
    wheel = torque - thruster;
    wheel = Vec{clampF(wheel.x, -maxTorque, maxTorque), clampF(wheel.y, -maxTorque, maxTorque),
                clampF(wheel.z, -maxTorque, maxTorque)};
}

// ----------------------------------------------------------------------
// Mode changes
// ----------------------------------------------------------------------

bool AdcsCtrl ::canEnter(MissionTestKit::AdcsMode mode) const {
    Fw::ParamValid valid;
    if ((mode == MissionTestKit::AdcsMode::DETUMBLE) || (mode == MissionTestKit::AdcsMode::SUN_SAFE)) {
        return true;
    }
    // Pointing the camera: the attitude known, a star tracker solution now, not tumbling, battery above the
    // reserve, and a target for TARGET
    AdcsCtrl* self = const_cast<AdcsCtrl*>(this);
    return this->m_attValid && this->m_state.get_starValid() && (this->m_mode != MissionTestKit::AdcsMode::DETUMBLE) &&
           (this->m_state.get_battery() >= self->paramGet_BATTERY_RESERVE(valid)) &&
           ((mode != MissionTestKit::AdcsMode::TARGET) || this->m_targetSet);
}

void AdcsCtrl ::setMode(MissionTestKit::AdcsMode mode) {
    if (mode != this->m_mode) {
        this->log_ACTIVITY_HI_ModeChanged(this->m_mode, mode);
    }
    this->m_mode = mode;
    this->m_calm = 0.0f;
    this->m_starLost = 0.0f;
    this->m_targetPrevValid = false;
}

void AdcsCtrl ::safeMode(MissionTestKit::SafeReason reason, MissionTestKit::AdcsMode mode) {
    this->log_WARNING_HI_SafeMode(reason, mode);
    this->setMode(mode);
}

void AdcsCtrl ::powerOn() {
    this->m_mode = MissionTestKit::AdcsMode::DETUMBLE;
    this->m_q = Space::identity();
    this->m_w = Vec{0.0, 0.0, 0.0};
    this->m_bias = Vec{0.0, 0.0, 0.0};
    this->m_attValid = false;
    this->m_starLost = 0.0f;
    this->m_calm = 0.0f;
    this->m_dumping = false;
    this->m_targetPrevValid = false;
    this->m_pointingError = 180.0;
    this->m_imaging = false;
    this->m_images = 0;
    this->log_ACTIVITY_HI_PowerOn();
}

// ----------------------------------------------------------------------
// Commands
// ----------------------------------------------------------------------

void AdcsCtrl ::SET_MODE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, const MissionTestKit::AdcsMode& mode) {
    if (not this->canEnter(mode)) {
        this->log_WARNING_LO_ModeRefused(mode);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    this->setMode(mode);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void AdcsCtrl ::POINT_TARGET_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 latitude, F32 longitude) {
    if (not((latitude >= -90.0f) && (latitude <= 90.0f))) {
        this->log_WARNING_LO_InvalidArgument(latitude);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    if (not((longitude >= -180.0f) && (longitude <= 360.0f))) {
        this->log_WARNING_LO_InvalidArgument(longitude);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    this->m_targetLat = latitude;
    this->m_targetLon = longitude;
    this->m_targetSet = true;
    this->log_ACTIVITY_HI_TargetSet(latitude, longitude);
    if (not this->canEnter(MissionTestKit::AdcsMode::TARGET)) {
        this->log_WARNING_LO_ModeRefused(MissionTestKit::AdcsMode::TARGET);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    this->setMode(MissionTestKit::AdcsMode::TARGET);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void AdcsCtrl ::TAKE_IMAGE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    Fw::ParamValid valid;
    const bool pointing = (this->m_mode == MissionTestKit::AdcsMode::NADIR) || (this->m_mode == MissionTestKit::AdcsMode::TARGET);
    if ((not pointing) || (not this->m_targetVisible) ||
        (this->m_pointingError > static_cast<F64>(this->paramGet_IMAGE_POINTING_LIMIT(valid)))) {
        this->log_WARNING_LO_ImageRefused(static_cast<F32>(this->m_pointingError));
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::EXECUTION_ERROR);
        return;
    }
    this->m_imaging = true;
    this->m_images++;
    this->log_ACTIVITY_HI_ImageRequested(static_cast<F32>(this->m_pointingError));
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void AdcsCtrl ::DUMP_MOMENTUM_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    if (not this->m_dumping) {
        this->m_dumping = true;
        this->log_ACTIVITY_HI_DumpStarted(static_cast<F32>(100.0 * this->wheelShare()));
    }
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

// ----------------------------------------------------------------------
// Telemetry
// ----------------------------------------------------------------------

void AdcsCtrl ::writeTelemetry() {
    this->tlmWrite_Mode(this->m_mode);
    this->tlmWrite_PointingError(static_cast<F32>(this->m_pointingError));
    this->tlmWrite_EstRate(static_cast<F32>(Space::norm(this->m_w) / DEG));
    this->tlmWrite_GyroBias(static_cast<F32>(Space::norm(this->m_bias) / DEG));
    this->tlmWrite_WheelMomentum(static_cast<F32>(100.0 * this->wheelShare()));
    this->tlmWrite_Dumping(this->m_dumping);
    this->tlmWrite_StarValid(this->m_state.get_starValid());
    this->tlmWrite_SunValid(this->m_state.get_sunValid());
    this->tlmWrite_TargetLatitude(this->m_targetLat);
    this->tlmWrite_TargetLongitude(this->m_targetLon);
    this->tlmWrite_TargetVisible(this->m_targetVisible);
    this->tlmWrite_ImageCount(this->m_images);
    this->tlmWrite_Battery(this->m_state.get_battery());
    this->tlmWrite_Propellant(this->m_state.get_propellant());
}

}  // namespace MissionTestKit
