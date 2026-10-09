// ======================================================================
// \title  OrbitSim.cpp
// \brief  cpp file for the simulated CubeSat in orbit around Mars
//
// Orbit: two bodies plus the oblateness of Mars (J2), RK4, in the inertial frame centered on Mars (X to
// the Sun, Z along the spin axis). Attitude: rigid body with three reaction wheels (Euler equations with
// the momentum of the wheels), gravity gradient and solar pressure torques, cold gas thrusters.
// The orbit time runs TIME_WARP times faster than the attitude, which is always real time.
// ======================================================================

#include "MissionTestKit/OrbitSim/OrbitSim.hpp"

#include <Fw/Types/Assert.hpp>

#include <algorithm>
#include <cmath>

namespace MissionTestKit {

constexpr F64 OrbitSim::ATTITUDE_STEP;
constexpr F64 OrbitSim::MAX_STEP;
constexpr F64 OrbitSim::ORBIT_STEP;
constexpr F64 OrbitSim::SUN_X;
constexpr F64 OrbitSim::STAR_MARS_MARGIN;

using Space::Quat;
using Space::Vec;

namespace {
constexpr F64 DEG = Space::PI / 180.0;

F64 clampF(F64 value, F64 low, F64 high) {
    return std::min(std::max(value, low), high);
}

Vec fromArray(const MissionTestKit::Vec3& a) {
    return Vec{static_cast<F64>(a[0]), static_cast<F64>(a[1]), static_cast<F64>(a[2])};
}

MissionTestKit::Vec3 toArray(const Vec& v) {
    return MissionTestKit::Vec3({static_cast<F32>(v.x), static_cast<F32>(v.y), static_cast<F32>(v.z)});
}

F64 component(const Vec& v, U32 i) {
    return (i == 0) ? v.x : (i == 1) ? v.y : v.z;
}

void setComponent(Vec& v, U32 i, F64 value) {
    if (i == 0) {
        v.x = value;
    } else if (i == 1) {
        v.y = value;
    } else {
        v.z = value;
    }
}

const Vec SUN = {OrbitSim::SUN_X, 0.0, 0.0};
}  // namespace

// ----------------------------------------------------------------------
// Construction
// ----------------------------------------------------------------------

OrbitSim ::OrbitSim(const char* const compName)
    : OrbitSimComponentBase(compName),
      m_rng(7),
      m_time(0.0),
      m_paused(false),
      m_r{Space::MARS_RADIUS + 400.0e3, 0.0, 0.0},
      m_v{0.0, 0.0, 0.0},
      m_q(Space::identity()),
      m_w{0.0, 0.0, 0.0},
      m_h{0.0, 0.0, 0.0},
      m_bias{0.0, 0.0, 0.0},
      m_battery(100.0f),
      m_propellant(100.0f),
      m_power(0.0f),
      m_solar(0.0f),
      m_eclipse(false),
      m_starFailed(false),
      m_sunFailed(false),
      m_imaging(false),
      m_images(0),
      m_propellantEmptySent(false),
      m_batteryEmptySent(false),
      m_measured() {
    for (U32 i = 0; i < 3; i++) {
        this->m_saturated[i] = false;
    }
}

OrbitSim ::~OrbitSim() {}

OrbitSim::Truth OrbitSim ::getTruth() const {
    Truth t;
    t.time = this->m_time;
    t.r = this->m_r;
    t.v = this->m_v;
    t.q = this->m_q;
    t.w = this->m_w;
    t.h = this->m_h;
    t.battery = this->m_battery;
    t.propellant = this->m_propellant;
    t.eclipse = this->m_eclipse;
    t.offNadir = this->offNadir();
    t.sunAngle = this->sunAngle();
    t.images = this->m_images;
    return t;
}

void OrbitSim ::parametersLoaded() {
    this->resetState();
}

void OrbitSim ::resetState() {
    Fw::ParamValid valid;
    this->m_time = 0.0;
    // Circular orbit from its elements
    const F64 a = Space::MARS_RADIUS + 1000.0 * clampF(this->paramGet_ORBIT_ALTITUDE(valid), 100.0, 20000.0);
    const F64 inc = static_cast<F64>(this->paramGet_INCLINATION(valid)) * DEG;
    const F64 node = static_cast<F64>(this->paramGet_ASCENDING_NODE(valid)) * DEG;
    const F64 u = static_cast<F64>(this->paramGet_START_ANOMALY(valid)) * DEG;
    const Vec p = {std::cos(node) * std::cos(u) - std::sin(node) * std::sin(u) * std::cos(inc),
                   std::sin(node) * std::cos(u) + std::cos(node) * std::sin(u) * std::cos(inc),
                   std::sin(u) * std::sin(inc)};
    const Vec t = {-std::cos(node) * std::sin(u) - std::sin(node) * std::cos(u) * std::cos(inc),
                   -std::sin(node) * std::sin(u) + std::cos(node) * std::cos(u) * std::cos(inc),
                   std::cos(u) * std::sin(inc)};
    this->m_r = a * p;
    this->m_v = std::sqrt(Space::MARS_MU / a) * t;
    // Out of the deployer: spinning about a skewed axis, wheels at rest
    this->m_q = Space::identity();
    this->m_w = (static_cast<F64>(this->paramGet_START_RATE(valid)) * DEG) * Space::unit(Vec{1.0, 0.6, 0.3});
    this->m_h = Vec{0.0, 0.0, 0.0};
    this->m_battery = 100.0f;
    this->m_propellant = 100.0f;
    this->m_power = 0.0f;
    this->m_solar = 0.0f;
    this->m_rng = std::max(this->paramGet_NOISE_SEED(valid), 1u);
    this->m_bias = this->gaussianVec(static_cast<F64>(this->paramGet_GYRO_BIAS(valid)) * DEG);
    this->m_eclipse = Space::inShadow(this->m_r, SUN);
    this->m_imaging = false;
    this->m_images = 0;
    for (U32 i = 0; i < 3; i++) {
        this->m_saturated[i] = false;
    }
    this->m_propellantEmptySent = false;
    this->m_batteryEmptySent = false;
    this->m_measured = this->measure();
}

// ----------------------------------------------------------------------
// Physics
// ----------------------------------------------------------------------

void OrbitSim ::propagateOrbit(F64 dt) {
    if (dt <= 0.0) {
        return;
    }
    const U32 n = static_cast<U32>(std::ceil(dt / ORBIT_STEP));
    const F64 h = dt / static_cast<F64>(n);
    for (U32 i = 0; i < n; i++) {
        const Vec r = this->m_r, v = this->m_v;
        const Vec k1r = v, k1v = Space::gravity(r);
        const Vec k2r = v + (0.5 * h) * k1v, k2v = Space::gravity(r + (0.5 * h) * k1r);
        const Vec k3r = v + (0.5 * h) * k2v, k3v = Space::gravity(r + (0.5 * h) * k2r);
        const Vec k4r = v + h * k3v, k4v = Space::gravity(r + h * k3r);
        this->m_r = r + (h / 6.0) * (k1r + 2.0 * k2r + 2.0 * k3r + k4r);
        this->m_v = v + (h / 6.0) * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
    }
}

void OrbitSim ::integrateAttitude(const Vec& wheelCmd, const Vec& thrusterCmd, F64 h) {
    Fw::ParamValid valid;
    const Vec inertia = {static_cast<F64>(this->paramGet_INERTIA_X(valid)),
                         static_cast<F64>(this->paramGet_INERTIA_Y(valid)),
                         static_cast<F64>(this->paramGet_INERTIA_Z(valid))};
    const F64 maxTorque = static_cast<F64>(this->paramGet_WHEEL_MAX_TORQUE(valid));
    const F64 maxMomentum = static_cast<F64>(this->paramGet_WHEEL_MAX_MOMENTUM(valid));
    const F64 thrust = static_cast<F64>(this->paramGet_THRUSTER_TORQUE(valid));
    const bool powered = this->m_battery > 0.0f;

    // Wheels: their torque on the body is limited, and a saturated wheel cannot spin faster
    Vec wheel = {0.0, 0.0, 0.0};
    for (U32 i = 0; i < 3; i++) {
        F64 tau = powered ? clampF(component(wheelCmd, i), -maxTorque, maxTorque) : 0.0;
        const F64 momentum = component(this->m_h, i);
        // (the wheel gets the opposite torque: its momentum grows along -tau)
        if ((std::fabs(momentum) >= maxMomentum) && (-tau * momentum > 0.0)) {
            tau = 0.0;
            if (not this->m_saturated[i]) {
                this->m_saturated[i] = true;
                this->log_WARNING_LO_WheelSaturated(static_cast<U8>(i));
            }
        } else if (std::fabs(momentum) < 0.9 * maxMomentum) {
            this->m_saturated[i] = false;
        }
        setComponent(wheel, i, tau);
    }
    // Thrusters, while there is propellant
    Vec thruster = {0.0, 0.0, 0.0};
    if (this->m_propellant > 0.0f) {
        thruster = Vec{clampF(thrusterCmd.x, -thrust, thrust), clampF(thrusterCmd.y, -thrust, thrust),
                       clampF(thrusterCmd.z, -thrust, thrust)};
        const F64 impulse = (std::fabs(thruster.x) + std::fabs(thruster.y) + std::fabs(thruster.z)) * h;
        this->m_propellant -=
            static_cast<F32>(impulse * static_cast<F64>(this->paramGet_PROPELLANT_PER_IMPULSE(valid)));
        if (this->m_propellant <= 0.0f) {
            this->m_propellant = 0.0f;
            if (not this->m_propellantEmptySent) {
                this->m_propellantEmptySent = true;
                this->log_WARNING_HI_PropellantEmpty();
            }
        }
    }
    // Environment: gravity gradient, solar pressure in sunlight
    const F64 rn = Space::norm(this->m_r);
    const Vec nadirBody = Space::unrotate(this->m_q, Space::unit(this->m_r));
    const Vec iNadir = {inertia.x * nadirBody.x, inertia.y * nadirBody.y, inertia.z * nadirBody.z};
    const Vec gravityGradient = (3.0 * Space::MARS_MU / (rn * rn * rn)) * Space::cross(nadirBody, iNadir);
    const Vec solarPressure = this->m_eclipse
                                  ? Vec{0.0, 0.0, 0.0}
                                  : Vec{0.0, static_cast<F64>(this->paramGet_DISTURBANCE_TORQUE(valid)), 0.0};
    const Vec torque = wheel + thruster + gravityGradient + solarPressure;

    // Euler equations with the momentum of the wheels: I dw/dt = T - w x (I w + h); dh/dt = -wheel torque.
    // RK4 on the rate (a fast spin couples the axes strongly), the attitude turned by the mean rate
    const Vec hw = this->m_h;
    auto rate = [&inertia, &torque, &hw](const Vec& w) {
        const Vec iw = {inertia.x * w.x, inertia.y * w.y, inertia.z * w.z};
        const Vec rhs = torque - Space::cross(w, iw + hw);
        return Vec{rhs.x / inertia.x, rhs.y / inertia.y, rhs.z / inertia.z};
    };
    const Vec w0 = this->m_w;
    const Vec k1 = rate(w0);
    const Vec k2 = rate(w0 + (0.5 * h) * k1);
    const Vec k3 = rate(w0 + (0.5 * h) * k2);
    const Vec k4 = rate(w0 + h * k3);
    this->m_w = w0 + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
    this->m_q = Space::propagate(this->m_q, 0.5 * (w0 + this->m_w), h);
    this->m_h = this->m_h - h * wheel;

    // Energy: the panels in sunlight, the avionics and the wheels
    const F64 sunCos = Space::unrotate(this->m_q, SUN).x;
    this->m_solar =
        this->m_eclipse
            ? 0.0f
            : static_cast<F32>(std::max(sunCos, 0.0) * static_cast<F64>(this->paramGet_SOLAR_FLUX(valid) *
                                                                        this->paramGet_SOLAR_PANEL_AREA(valid) *
                                                                        this->paramGet_SOLAR_EFFICIENCY(valid)));
    const F64 effort =
        (std::fabs(wheel.x) + std::fabs(wheel.y) + std::fabs(wheel.z)) / (3.0 * std::max(maxTorque, 1.0e-9));
    this->m_power =
        powered ? this->paramGet_AVIONICS_POWER(valid) + static_cast<F32>(effort) * this->paramGet_WHEEL_POWER(valid)
                : 0.0f;
    const F32 capacity = std::max(this->paramGet_BATTERY_CAPACITY(valid), 1.0f);
    this->m_battery += (this->m_solar - this->m_power) * static_cast<F32>(h) / (capacity * 3600.0f) * 100.0f;
    this->m_battery = std::min(std::max(this->m_battery, 0.0f), 100.0f);
    if ((this->m_battery <= 0.0f) && (not this->m_batteryEmptySent)) {
        this->m_batteryEmptySent = true;
        this->log_WARNING_HI_BatteryEmpty();
    } else if (this->m_battery > 1.0f) {
        this->m_batteryEmptySent = false;
    }
}

F64 OrbitSim ::offNadir() const {
    return Space::angle(Space::rotate(this->m_q, Vec{0.0, 0.0, 1.0}), -this->m_r) / DEG;
}

F64 OrbitSim ::sunAngle() const {
    return Space::angle(Space::rotate(this->m_q, Vec{1.0, 0.0, 0.0}), SUN) / DEG;
}

void OrbitSim ::takeImage() {
    // Where the line of sight of the camera meets the surface (the sphere of Mars)
    const Vec b = Space::rotate(this->m_q, Vec{0.0, 0.0, 1.0});
    const F64 along = -Space::dot(this->m_r, b);
    const F64 miss2 = Space::dot(this->m_r, this->m_r) - along * along;
    const F64 r2 = Space::MARS_RADIUS * Space::MARS_RADIUS;
    if ((along <= 0.0) || (miss2 > r2) || (this->m_battery <= 0.0f)) {
        this->log_WARNING_LO_ImageMissed();
        return;
    }
    const Vec hit = this->m_r + (along - std::sqrt(r2 - miss2)) * b;
    F64 latitude = 0.0, longitude = 0.0;
    Space::groundPoint(hit, this->m_time, latitude, longitude);
    this->m_images++;
    this->log_ACTIVITY_HI_ImageTaken(static_cast<F32>(latitude), static_cast<F32>(longitude),
                                     static_cast<F32>(this->offNadir()));
}

MissionTestKit::SatState OrbitSim ::measure() {
    Fw::ParamValid valid;
    MissionTestKit::SatState m;
    m.set_sampleTime(this->m_time);
    const Vec gyro =
        this->m_w + this->m_bias + this->gaussianVec(static_cast<F64>(this->paramGet_GYRO_NOISE(valid)) * DEG);
    m.set_gyro(toArray(gyro));
    // Star tracker (looking along -Y, square to the camera and to the panels): not with the Sun or Mars in its
    // field, not spinning
    const Vec boresight = Space::rotate(this->m_q, Vec{0.0, -1.0, 0.0});
    const F64 rn = Space::norm(this->m_r);
    const F64 marsRadius = std::asin(std::min(Space::MARS_RADIUS / rn, 1.0)) / DEG;
    const bool starValid =
        (not this->m_starFailed) && (this->m_battery > 0.0f) &&
        (Space::norm(this->m_w) / DEG < static_cast<F64>(this->paramGet_STAR_MAX_RATE(valid))) &&
        (Space::angle(boresight, SUN) / DEG > static_cast<F64>(this->paramGet_STAR_SUN_EXCLUSION(valid))) &&
        (Space::angle(boresight, -this->m_r) / DEG > marsRadius + STAR_MARS_MARGIN);
    m.set_starValid(starValid);
    if (starValid) {
        const Vec e = this->gaussianVec(static_cast<F64>(this->paramGet_STAR_NOISE(valid)) * DEG);
        const Quat q = Space::mul(this->m_q, Space::axisAngle(e, Space::norm(e)));
        m.set_starQuat(
            MissionTestKit::Quat4({static_cast<F32>(q.w), static_cast<F32>(q.x), static_cast<F32>(q.y), static_cast<F32>(q.z)}));
    } else {
        m.set_starQuat(MissionTestKit::Quat4({1.0f, 0.0f, 0.0f, 0.0f}));
    }
    // Coarse sun sensors: in sunlight
    const bool sunValid = (not this->m_sunFailed) && (not this->m_eclipse) && (this->m_battery > 0.0f);
    m.set_sunValid(sunValid);
    const Vec sunBody = Space::unrotate(this->m_q, SUN);
    m.set_sunBody(toArray(
        sunValid
            ? Space::unit(sunBody + this->gaussianVec(static_cast<F64>(this->paramGet_SUN_SENSOR_NOISE(valid)) * DEG))
            : Vec{0.0, 0.0, 0.0}));
    // The orbit known from the ground
    m.set_position(toArray(this->m_r + this->gaussianVec(static_cast<F64>(this->paramGet_EPHEMERIS_NOISE(valid)))));
    m.set_velocity(toArray(this->m_v));
    m.set_wheelMomentum(toArray(this->m_h));
    m.set_battery(this->m_battery);
    m.set_propellant(this->m_propellant);
    return m;
}

// ----------------------------------------------------------------------
// Port
// ----------------------------------------------------------------------

MissionTestKit::SatState OrbitSim ::step_handler(FwIndexType portNum,
                                      const MissionTestKit::Vec3& wheelTorque,
                                      const MissionTestKit::Vec3& thrusterTorque,
                                      F32 dt,
                                      const MissionTestKit::SatStatus& status) {
    (void)portNum;
    Fw::ParamValid valid;
    if (not this->m_paused) {
        const F64 warp = clampF(static_cast<F64>(this->paramGet_TIME_WARP(valid)), 1.0, 200.0);
        // (a step of at most MAX_STEP: the loop below stays bounded whatever dt is; not a number: no step)
        F64 remaining = (dt > 0.0f) ? std::min(static_cast<F64>(dt), MAX_STEP) : 0.0;
        while (remaining > 1.0e-9) {
            const F64 h = std::min(ATTITUDE_STEP, remaining);
            this->integrateAttitude(fromArray(wheelTorque), fromArray(thrusterTorque), h);
            this->propagateOrbit(h * warp);
            this->m_time += h * warp;
            remaining -= h;
            const bool eclipse = Space::inShadow(this->m_r, SUN);
            if (eclipse != this->m_eclipse) {
                this->m_eclipse = eclipse;
                if (eclipse) {
                    this->log_ACTIVITY_LO_EclipseEntered();
                } else {
                    this->log_ACTIVITY_LO_EclipseExited();
                }
            }
        }
        // A picture on each request of the attitude software
        if (status.get_imaging() && (not this->m_imaging)) {
            this->takeImage();
        }
        this->m_imaging = status.get_imaging();
        this->m_measured = this->measure();
    }
    this->writeTelemetry();
    return this->m_measured;
}

// ----------------------------------------------------------------------
// Commands
// ----------------------------------------------------------------------

void OrbitSim ::SIM_RESET_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->resetState();
    this->m_paused = false;
    this->log_ACTIVITY_HI_SimReset();
    this->writeTelemetry();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void OrbitSim ::SIM_PAUSE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->m_paused = true;
    this->log_ACTIVITY_HI_SimPaused();
    this->writeTelemetry();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void OrbitSim ::SIM_RESUME_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    this->m_paused = false;
    this->log_ACTIVITY_HI_SimResumed();
    this->writeTelemetry();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void OrbitSim ::SIM_SET_BATTERY_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 level) {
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

void OrbitSim ::SIM_SENSOR_FAULT_cmdHandler(FwOpcodeType opCode,
                                            U32 cmdSeq,
                                            const MissionTestKit::SatSensor& sensor,
                                            bool failed) {
    if (sensor == MissionTestKit::SatSensor::STAR_TRACKER) {
        this->m_starFailed = failed;
    } else {
        this->m_sunFailed = failed;
    }
    this->log_WARNING_LO_SensorFaultSet(sensor, failed);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void OrbitSim ::SIM_TUMBLE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 rate) {
    if (not((rate >= 0.0f) && (rate <= 30.0f))) {
        this->log_WARNING_LO_InvalidArgument(rate);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    this->m_w = this->m_w + (static_cast<F64>(rate) * DEG) * Space::unit(Vec{0.3, -1.0, 0.5});
    this->log_WARNING_LO_Tumbled(rate);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

// ----------------------------------------------------------------------
// Telemetry
// ----------------------------------------------------------------------

void OrbitSim ::writeTelemetry() {
    Fw::ParamValid valid;
    F64 latitude = 0.0, longitude = 0.0;
    Space::groundPoint(this->m_r, this->m_time, latitude, longitude);
    this->tlmWrite_SimTime(this->m_time);
    this->tlmWrite_Altitude(static_cast<F32>((Space::norm(this->m_r) - Space::MARS_RADIUS) / 1000.0));
    this->tlmWrite_Latitude(static_cast<F32>(latitude));
    this->tlmWrite_Longitude(static_cast<F32>(longitude));
    this->tlmWrite_Speed(static_cast<F32>(Space::norm(this->m_v) / 1000.0));
    this->tlmWrite_PosX(static_cast<F32>(this->m_r.x / 1000.0));
    this->tlmWrite_PosY(static_cast<F32>(this->m_r.y / 1000.0));
    this->tlmWrite_PosZ(static_cast<F32>(this->m_r.z / 1000.0));
    this->tlmWrite_QuatW(static_cast<F32>(this->m_q.w));
    this->tlmWrite_QuatX(static_cast<F32>(this->m_q.x));
    this->tlmWrite_QuatY(static_cast<F32>(this->m_q.y));
    this->tlmWrite_QuatZ(static_cast<F32>(this->m_q.z));
    this->tlmWrite_BodyRate(static_cast<F32>(Space::norm(this->m_w) / DEG));
    this->tlmWrite_OffNadir(static_cast<F32>(this->offNadir()));
    this->tlmWrite_SunAngle(static_cast<F32>(this->sunAngle()));
    this->tlmWrite_InEclipse(this->m_eclipse);
    this->tlmWrite_SolarPower(this->m_solar);
    this->tlmWrite_Power(this->m_power);
    this->tlmWrite_Battery(this->m_battery);
    const F64 maxMomentum = std::max(static_cast<F64>(this->paramGet_WHEEL_MAX_MOMENTUM(valid)), 1.0e-9);
    const F64 largest = std::max(std::fabs(this->m_h.x), std::max(std::fabs(this->m_h.y), std::fabs(this->m_h.z)));
    this->tlmWrite_WheelMomentum(static_cast<F32>(100.0 * largest / maxMomentum));
    this->tlmWrite_Propellant(this->m_propellant);
    this->tlmWrite_ImageCount(this->m_images);
    this->tlmWrite_Paused(this->m_paused);
}

// ----------------------------------------------------------------------
// Noise (xorshift32: the same seed gives the same run)
// ----------------------------------------------------------------------

F64 OrbitSim ::uniform() {
    U32 x = this->m_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    this->m_rng = x;
    return (static_cast<F64>(x >> 8) + 0.5) / 16777216.0;
}

F64 OrbitSim ::gaussian() {
    const F64 u1 = this->uniform();
    const F64 u2 = this->uniform();
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * Space::PI * u2);
}

Vec OrbitSim ::gaussianVec(F64 sigma) {
    const F64 x = this->gaussian(), y = this->gaussian(), z = this->gaussian();
    return sigma * Vec{x, y, z};
}

}  // namespace MissionTestKit
