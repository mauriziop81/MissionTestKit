// ======================================================================
// \title  AdcsCtrlTester.cpp
// \brief  cpp file for AdcsCtrl component test harness implementation class
// ======================================================================

#include "AdcsCtrlTester.hpp"

#include <algorithm>
#include <cmath>

// Send a command; the next tick dispatches it
#define SEND(NAME, ...) this->sendCmd_##NAME(TEST_INSTANCE_ID, this->m_seq++, __VA_ARGS__)
#define SEND0(NAME) this->sendCmd_##NAME(TEST_INSTANCE_ID, this->m_seq++)

namespace MissionTestKit {

using Space::Vec;

namespace {
constexpr F64 DEG = Space::PI / 180.0;
}

// ----------------------------------------------------------------------
// Construction
// ----------------------------------------------------------------------

AdcsCtrlTester ::AdcsCtrlTester()
    : AdcsCtrlGTestBase("AdcsCtrlTester", AdcsCtrlTester::MAX_HISTORY_SIZE),
      component("AdcsCtrl"),
      m_sim("OrbitSim"),
      m_seq(1),
      m_starOff(false),
      m_battery(-1.0f),
      m_gyroOffset{0.0, 0.0, 0.0},
      m_momentum(-1.0),
      m_timeShift(0.0) {
    this->initComponents();
    this->connectPorts();
    // The simulator in the loop, with its default parameters (a parameter port with nothing stored)
    this->m_sim.init(0);
    this->m_simPrmGet.init();
    this->m_simPrmGet.addCallComp(this, simParam);
    this->m_sim.set_prmGetOut_OutputPort(0, &this->m_simPrmGet);
    this->m_sim.loadParameters();
    this->component.loadParameters();
}

AdcsCtrlTester ::~AdcsCtrlTester() {
    // Release the message queue of the queued component
    this->component.deinit();
}

// ----------------------------------------------------------------------
// The simulator in the loop, and the degraded measurements
// ----------------------------------------------------------------------

Fw::ParamValid AdcsCtrlTester ::simParam(Fw::PassiveComponentBase* comp,
                                         FwIndexType port,
                                         FwPrmIdType id,
                                         Fw::ParamBuffer& val) {
    (void)comp;
    (void)port;
    (void)id;
    (void)val;
    return Fw::ParamValid::INVALID;
}

MissionTestKit::SatState AdcsCtrlTester ::from_stepOut_handler(FwIndexType portNum,
                                                    const MissionTestKit::Vec3& wheelTorque,
                                                    const MissionTestKit::Vec3& thrusterTorque,
                                                    F32 dt,
                                                    const MissionTestKit::SatStatus& status) {
    (void)portNum;
    MissionTestKit::SatState m = this->m_sim.get_step_InputPort(0)->invoke(wheelTorque, thrusterTorque, dt, status);
    if (this->m_starOff) {
        m.set_starValid(false);
    }
    if (this->m_battery >= 0.0f) {
        m.set_battery(this->m_battery);
    }
    const MissionTestKit::Vec3& g = m.get_gyro();
    m.set_gyro(MissionTestKit::Vec3({g[0] + static_cast<F32>(this->m_gyroOffset.x), g[1] + static_cast<F32>(this->m_gyroOffset.y),
                          g[2] + static_cast<F32>(this->m_gyroOffset.z)}));
    if (this->m_momentum >= 0.0) {
        const MissionTestKit::Vec3& h = m.get_wheelMomentum();
        m.set_wheelMomentum(MissionTestKit::Vec3({static_cast<F32>(this->m_momentum), h[1], h[2]}));
    }
    m.set_sampleTime(m.get_sampleTime() + this->m_timeShift);
    return m;
}

void AdcsCtrlTester ::run(U32 seconds) {
    for (U32 i = 0; i < seconds; i++) {
        this->invoke_to_schedIn(0, 0);
    }
}

bool AdcsCtrlTester ::runUntil(MissionTestKit::AdcsMode mode, U32 seconds) {
    for (U32 i = 0; i < seconds; i++) {
        if (this->component.getMode() == mode) {
            return true;
        }
        this->invoke_to_schedIn(0, 0);
    }
    return this->component.getMode() == mode;
}

void AdcsCtrlTester ::toSunSafe() {
    ASSERT_TRUE(this->runUntil(MissionTestKit::AdcsMode::SUN_SAFE, 180));
    // (settled on the Sun, the attitude known from the star tracker)
    this->run(320);
    ASSERT_TRUE(this->component.getEstimate().valid);
}

void AdcsCtrlTester ::toNadir() {
    this->toSunSafe();
    SEND(SET_MODE, MissionTestKit::AdcsMode::NADIR);
    this->run(1);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::AdcsMode::NADIR);
    this->run(420);
}

// ----------------------------------------------------------------------
// Tests
// ----------------------------------------------------------------------

void AdcsCtrlTester ::testDetumbleThenSunSafe() {
    ASSERT_EQ(this->component.getMode(), MissionTestKit::AdcsMode::DETUMBLE);
    ASSERT_NEAR(Space::norm(this->m_sim.getTruth().w) / DEG, 4.0, 1.0e-3);
    // The rotation of the deployer damped in less than a minute (and 10 s calm)
    ASSERT_TRUE(this->runUntil(MissionTestKit::AdcsMode::SUN_SAFE, 60));
    ASSERT_EVENTS_SafeMode_SIZE(1);
    ASSERT_EQ(this->eventHistory_SafeMode->at(0).reason, MissionTestKit::SafeReason::DETUMBLED);
    ASSERT_LT(Space::norm(this->m_sim.getTruth().w) / DEG, 0.2);
    // The rotation is now in the wheels
    ASSERT_GT(Space::norm(this->m_sim.getTruth().h), 0.0015);
    // Then the panels to the Sun
    this->run(360);
    ASSERT_LT(this->m_sim.getTruth().sunAngle, 2.0);
    ASSERT_LT(last(this->tlmHistory_PointingError), 2.0f);
    ASSERT_TRUE(last(this->tlmHistory_SunValid));
    ASSERT_GT(this->m_sim.getTruth().battery, 99.0f);
}

void AdcsCtrlTester ::testNadirPointing() {
    this->toSunSafe();
    SEND(SET_MODE, MissionTestKit::AdcsMode::NADIR);
    this->run(1);
    // The camera goes towards its target from the start: the error only decreases during the slew
    F64 previous = this->m_sim.getTruth().offNadir;
    for (U32 i = 0; (i < 30) && (previous > 12.0); i++) {
        this->run(10);
        const F64 now = this->m_sim.getTruth().offNadir;
        ASSERT_LT(now, previous + 0.5) << "the camera moved away from the nadir at step " << i;
        previous = now;
    }
    ASSERT_LT(previous, 12.0);
    // (then the panels turn to the Sun about the camera axis: up to 180 deg at 0.8 deg/s)
    this->run(300);
    const OrbitSim::Truth t = this->m_sim.getTruth();
    // The camera on the center of Mars, following the orbit
    ASSERT_LT(t.offNadir, 0.3);
    const AdcsCtrl::Estimate e = this->component.getEstimate();
    ASSERT_LT(e.pointingError, 0.3);
    // The estimate agrees with the truth: attitude, rate (the gyro bias removed)
    ASSERT_LT(Space::norm(Space::errorVector(e.q, t.q)) / DEG, 0.1);
    // (one sample: the gyro noise alone is about 0.009 deg/s on the three axes)
    ASSERT_LT(Space::norm(e.w - t.w) / DEG, 0.02);
    ASSERT_GT(Space::norm(e.bias) / DEG, 0.005);
    // Pointing the nadir the body turns once per orbit
    ASSERT_NEAR(Space::norm(t.w), Space::norm(t.v) / Space::norm(t.r), 2.0e-4);
    ASSERT_TRUE(last(this->tlmHistory_StarValid));
}

void AdcsCtrlTester ::testTargetAndImage() {
    // In the safe mode no picture
    this->toSunSafe();
    SEND0(TAKE_IMAGE);
    this->run(1);
    ASSERT_EVENTS_ImageRefused_SIZE(1);
    // A target 3 deg ahead of the ground track
    this->run(1);
    F64 latitude = 0.0, longitude = 0.0;
    OrbitSim::Truth t = this->m_sim.getTruth();
    Space::groundPoint(t.r + 180.0 * t.v, t.time + 180.0, latitude, longitude);
    SEND(POINT_TARGET, static_cast<F32>(latitude), static_cast<F32>(longitude));
    this->run(1);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::AdcsMode::TARGET);
    ASSERT_EVENTS_TargetSet_SIZE(1);
    // (the slew to the target, then the tracking: the picture as soon as the camera is on it)
    for (U32 i = 0; (i < 400) && ((i < 30) || (last(this->tlmHistory_PointingError) > 0.3f)); i++) {
        this->run(1);
    }
    ASSERT_TRUE(last(this->tlmHistory_TargetVisible));
    ASSERT_LT(last(this->tlmHistory_PointingError), 0.5f);
    SEND0(TAKE_IMAGE);
    this->run(1);
    ASSERT_EVENTS_ImageRequested_SIZE(1);
    ASSERT_EQ(this->m_sim.getTruth().images, 1U);
    ASSERT_EQ(last(this->tlmHistory_ImageCount), 1U);
    // A target on the other side of Mars: below the horizon, no picture
    SEND(POINT_TARGET, static_cast<F32>(-latitude), static_cast<F32>(longitude + 180.0));
    this->run(5);
    ASSERT_FALSE(last(this->tlmHistory_TargetVisible));
    SEND0(TAKE_IMAGE);
    this->run(1);
    ASSERT_EVENTS_ImageRefused_SIZE(2);
    ASSERT_EQ(this->m_sim.getTruth().images, 1U);
}

void AdcsCtrlTester ::testMomentumDump() {
    this->toSunSafe();
    const F64 before = Space::norm(this->m_sim.getTruth().h);
    ASSERT_GT(before, 0.0015);
    // On command: the thrusters unload the wheels, the panels stay on the Sun
    SEND0(DUMP_MOMENTUM);
    this->run(1);
    ASSERT_EVENTS_DumpStarted_SIZE(1);
    for (U32 i = 0; (i < 120) && last(this->tlmHistory_Dumping); i++) {
        this->run(1);
        ASSERT_LT(this->m_sim.getTruth().sunAngle, 5.0);
    }
    ASSERT_EVENTS_DumpDone_SIZE(1);
    // (down to DUMP_STOP: each wheel below 10% of its highest momentum)
    const Vec h = this->m_sim.getTruth().h;
    ASSERT_LT(std::max(std::fabs(h.x), std::max(std::fabs(h.y), std::fabs(h.z))), 0.00105);
    ASSERT_LT(Space::norm(h), 0.6 * before);
    ASSERT_LT(this->m_sim.getTruth().propellant, 100.0f);
    // By itself: a wheel read at 95% starts a dump
    this->m_momentum = 0.0095;
    this->run(1);
    ASSERT_EVENTS_DumpStarted_SIZE(2);
    this->m_momentum = -1.0;
    this->run(5);
    ASSERT_EVENTS_DumpDone_SIZE(2);
    ASSERT_FALSE(last(this->tlmHistory_Dumping));
}

void AdcsCtrlTester ::testSafetyBattery() {
    this->toNadir();
    this->m_battery = 20.0f;
    this->run(1);
    ASSERT_EVENTS_SafeMode_SIZE(2);
    ASSERT_EQ(this->eventHistory_SafeMode->at(1).reason, MissionTestKit::SafeReason::BATTERY);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::AdcsMode::SUN_SAFE);
    // While the battery is low, no pointing of the camera
    SEND(SET_MODE, MissionTestKit::AdcsMode::NADIR);
    this->run(1);
    ASSERT_EVENTS_ModeRefused_SIZE(1);
    // The panels back on the Sun
    this->run(320);
    ASSERT_LT(this->m_sim.getTruth().sunAngle, 2.0);
}

void AdcsCtrlTester ::testSafetyStarTracker() {
    this->toNadir();
    // Without the star tracker the gyros keep the pointing for a while...
    this->m_starOff = true;
    this->run(240);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::AdcsMode::NADIR);
    ASSERT_LT(this->m_sim.getTruth().offNadir, 1.0);
    // ...then (after STAR_LOST_LIMIT, 5 minutes) the software gives up the camera and points the panels to the Sun
    this->run(65);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::AdcsMode::SUN_SAFE);
    ASSERT_EQ(this->eventHistory_SafeMode->at(1).reason, MissionTestKit::SafeReason::STAR_TRACKER_LOST);
    this->run(360);
    ASSERT_LT(this->m_sim.getTruth().sunAngle, 2.0);
}

void AdcsCtrlTester ::testSafetyRate() {
    this->toSunSafe();
    // A rate of 5 deg/s read by the gyros: detumbling first
    this->m_gyroOffset = Vec{5.0 * DEG, 0.0, 0.0};
    this->run(1);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::AdcsMode::DETUMBLE);
    ASSERT_EQ(this->eventHistory_SafeMode->at(1).reason, MissionTestKit::SafeReason::RATE_HIGH);
    this->m_gyroOffset = Vec{0.0, 0.0, 0.0};
    // (the false rate made the body turn a little: damped again, then the Sun)
    ASSERT_TRUE(this->runUntil(MissionTestKit::AdcsMode::SUN_SAFE, 60));
    this->run(360);
    ASSERT_LT(this->m_sim.getTruth().sunAngle, 2.0);
}

void AdcsCtrlTester ::testRefusals() {
    // Detumbling: the camera cannot be pointed yet
    SEND(SET_MODE, MissionTestKit::AdcsMode::NADIR);
    this->run(1);
    ASSERT_EVENTS_ModeRefused_SIZE(1);
    ASSERT_CMD_RESPONSE(0, AdcsCtrlComponentBase::OPCODE_SET_MODE, 1, Fw::CmdResponse::EXECUTION_ERROR);
    // Invalid targets
    SEND(POINT_TARGET, 100.0f, 0.0f);
    SEND(POINT_TARGET, 0.0f, 400.0f);
    this->run(1);
    ASSERT_EVENTS_InvalidArgument_SIZE(2);
    // TARGET without a target
    this->toSunSafe();
    SEND(SET_MODE, MissionTestKit::AdcsMode::TARGET);
    this->run(1);
    ASSERT_EVENTS_ModeRefused_SIZE(2);
    // SUN_SAFE and DETUMBLE are always possible
    SEND(SET_MODE, MissionTestKit::AdcsMode::DETUMBLE);
    this->run(1);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::AdcsMode::DETUMBLE);
}

void AdcsCtrlTester ::testPowerOn() {
    this->toSunSafe();
    // The clock of the CubeSat goes back: a new power-on
    this->m_timeShift = -1.0e4;
    this->run(1);
    ASSERT_EVENTS_PowerOn_SIZE(1);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::AdcsMode::DETUMBLE);
    // (the attitude is known again at the first star tracker solution)
    this->run(2);
    ASSERT_TRUE(this->component.getEstimate().valid);
    ASSERT_TRUE(this->runUntil(MissionTestKit::AdcsMode::SUN_SAFE, 30));
}

}  // namespace MissionTestKit
