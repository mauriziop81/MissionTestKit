// ======================================================================
// \title  OrbitSimTester.cpp
// \brief  cpp file for OrbitSim component test harness implementation class
// ======================================================================

#include "OrbitSimTester.hpp"

#include <algorithm>
#include <cmath>

// Update a parameter through the PRM_SET command, as the ground would do
#define SET_PARAM(NAME, VALUE)                                   \
    do {                                                         \
        this->paramSet_##NAME(VALUE, Fw::ParamValid::VALID);     \
        this->paramSend_##NAME(TEST_INSTANCE_ID, this->m_seq++); \
    } while (0)

namespace MissionTestKit {

using Space::Vec;

namespace {
constexpr F64 DEG = Space::PI / 180.0;
//! Period of the circular orbit at 400 km [s]
const F64 PERIOD = 2.0 * Space::PI * std::sqrt(std::pow(Space::MARS_RADIUS + 400.0e3, 3) / Space::MARS_MU);

Vec fromArray(const MissionTestKit::Vec3& a) {
    return Vec{static_cast<F64>(a[0]), static_cast<F64>(a[1]), static_cast<F64>(a[2])};
}

//! Total angular momentum in the inertial frame: body and wheels
Vec totalMomentum(const OrbitSim::Truth& t) {
    const Vec iw = {0.035 * t.w.x, 0.035 * t.w.y, 0.008 * t.w.z};
    return Space::rotate(t.q, iw + t.h);
}
}  // namespace

// ----------------------------------------------------------------------
// Construction
// ----------------------------------------------------------------------

OrbitSimTester ::OrbitSimTester()
    : OrbitSimGTestBase("OrbitSimTester", OrbitSimTester::MAX_HISTORY_SIZE), component("OrbitSim"), m_seq(1000) {
    this->initComponents();
    this->connectPorts();
    // At rest at the start (no rotation of the deployment): every other parameter keeps its default
    this->paramSet_START_RATE(0.0f, Fw::ParamValid::VALID);
    this->component.loadParameters();
}

OrbitSimTester ::~OrbitSimTester() {}

MissionTestKit::SatState OrbitSimTester ::run(F32 duration, const Vec& wheel, const Vec& thruster, bool imaging) {
    MissionTestKit::SatState state;
    MissionTestKit::SatStatus status;
    status.set_imaging(imaging);
    const U32 steps = static_cast<U32>(std::lround(duration / STEP));
    const MissionTestKit::Vec3 w({static_cast<F32>(wheel.x), static_cast<F32>(wheel.y), static_cast<F32>(wheel.z)});
    const MissionTestKit::Vec3 t({static_cast<F32>(thruster.x), static_cast<F32>(thruster.y), static_cast<F32>(thruster.z)});
    for (U32 i = 0; i < steps; i++) {
        state = this->invoke_to_step(0, w, t, STEP, status);
    }
    return state;
}

// ----------------------------------------------------------------------
// Tests
// ----------------------------------------------------------------------

void OrbitSimTester ::testCircularOrbit() {
    // 100 times faster: one orbit (about 2 hours) in 71 s
    SET_PARAM(TIME_WARP, 100.0f);
    SET_PARAM(DISTURBANCE_TORQUE, 0.0f);
    const OrbitSim::Truth start = this->component.getTruth();
    ASSERT_NEAR(Space::norm(start.v), 3359.0, 5.0);
    F32 lowest = 1.0e9f, highest = 0.0f;
    const U32 steps = static_cast<U32>(PERIOD / 100.0 / static_cast<F64>(STEP));
    for (U32 i = 0; i < steps; i++) {
        this->run(STEP);
        const F32 h = last(this->tlmHistory_Altitude);
        lowest = std::min(lowest, h);
        highest = std::max(highest, h);
    }
    const OrbitSim::Truth end = this->component.getTruth();
    ASSERT_NEAR(end.time, PERIOD, 10.0);
    // Circular within the oblateness of Mars: a few km up and down
    ASSERT_GT(lowest, 385.0f);
    ASSERT_LT(highest, 415.0f);
    // Back where it started, but for the drift of J2 (tens of km on a 24000 km orbit)
    ASSERT_LT(Space::norm(end.r - start.r), 60.0e3);
    ASSERT_NEAR(last(this->tlmHistory_Speed), 3.36f, 0.03f);
    // The attitude stays real time: 71 s of rotation, almost none here (no torque but the gravity gradient)
    ASSERT_LT(Space::norm(end.w), 5.0e-4);
}

void OrbitSimTester ::testEclipse() {
    SET_PARAM(TIME_WARP, 100.0f);
    // The start of the orbit faces the Sun; half an orbit later it is behind Mars
    ASSERT_FALSE(this->component.getTruth().eclipse);
    ASSERT_TRUE(this->run(1.0f).get_sunValid());
    const MissionTestKit::SatState m = this->run(static_cast<F32>(PERIOD / 2.0 / 100.0));
    ASSERT_TRUE(this->component.getTruth().eclipse);
    ASSERT_EVENTS_EclipseEntered_SIZE(1);
    ASSERT_TRUE(last(this->tlmHistory_InEclipse));
    ASSERT_EQ(last(this->tlmHistory_SolarPower), 0.0f);
    ASSERT_FALSE(m.get_sunValid());
    // Out again before the end of the orbit
    this->run(static_cast<F32>(PERIOD / 2.0 / 100.0));
    ASSERT_EVENTS_EclipseExited_SIZE(1);
    ASSERT_FALSE(this->component.getTruth().eclipse);
}

void OrbitSimTester ::testMomentumExchange() {
    // Spinning at 4 deg/s, no outside torque: the wheels damp the rotation, the momentum goes into them
    SET_PARAM(DISTURBANCE_TORQUE, 0.0f);
    SET_PARAM(START_RATE, 4.0f);
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 1);
    const OrbitSim::Truth start = this->component.getTruth();
    ASSERT_NEAR(Space::norm(start.w) / DEG, 4.0, 1.0e-6);
    const Vec h0 = totalMomentum(start);
    for (U32 i = 0; i < 300; i++) {
        const Vec w = this->component.getTruth().w;
        this->run(STEP, -0.02 * w);
    }
    const OrbitSim::Truth end = this->component.getTruth();
    ASSERT_LT(Space::norm(end.w) / DEG, 0.05);
    // (gravity gradient only: the total is kept within a few percent)
    ASSERT_LT(Space::norm(totalMomentum(end) - h0), 0.03 * Space::norm(h0));
    ASSERT_GT(Space::norm(end.h), 0.9 * Space::norm(h0));
    ASSERT_GT(last(this->tlmHistory_WheelMomentum), 20.0f);
}

void OrbitSimTester ::testWheelsAndThrusters() {
    // The X wheel at its highest torque: its momentum grows to the limit (0.01 N m s in 5 s), then no more torque
    this->run(10.0f, Vec{0.002, 0.0, 0.0});
    OrbitSim::Truth t = this->component.getTruth();
    ASSERT_EVENTS_WheelSaturated_SIZE(1);
    ASSERT_EQ(this->eventHistory_WheelSaturated->at(0).axis, 0);
    ASSERT_NEAR(t.h.x, -0.01, 2.0e-4);
    // The body got the same momentum: 0.01 / 0.035 rad/s
    ASSERT_NEAR(t.w.x, 0.01 / 0.035, 0.01);
    ASSERT_NEAR(last(this->tlmHistory_WheelMomentum), 100.0f, 2.0f);
    // A torque the other way unloads the wheel again
    this->run(2.0f, Vec{-0.002, 0.0, 0.0});
    ASSERT_NEAR(this->component.getTruth().h.x, -0.006, 2.0e-4);

    // Thrusters: 1% of propellant per second at full torque here, until it is used up
    SET_PARAM(PROPELLANT_PER_IMPULSE, 1000.0f);
    const Vec w0 = this->component.getTruth().w;
    this->run(10.0f, Vec{0.0, 0.0, 0.0}, Vec{0.0, 0.0, 0.001});
    t = this->component.getTruth();
    ASSERT_NEAR(t.propellant, 90.0f, 0.2f);
    ASSERT_GT(t.w.z - w0.z, 0.5 * 0.01 / 0.008);
    // (back and forth, not to spin the CubeSat up)
    this->run(10.0f, Vec{0.0, 0.0, 0.0}, Vec{0.0, 0.0, -0.001});
    for (U32 i = 0; i < 90; i++) {
        this->run(1.0f, Vec{0.0, 0.0, 0.0}, Vec{0.0, 0.0, ((i % 2) == 0) ? 0.001 : -0.001});
    }
    ASSERT_EVENTS_PropellantEmpty_SIZE(1);
    ASSERT_EQ(this->component.getTruth().propellant, 0.0f);
    // Empty: the thrusters do nothing (the total angular momentum stays, the body and the wheels exchange it)
    const Vec h1 = totalMomentum(this->component.getTruth());
    this->run(5.0f, Vec{0.0, 0.0, 0.0}, Vec{0.0, 0.0, 0.001});
    ASSERT_LT(Space::norm(totalMomentum(this->component.getTruth()) - h1), 0.02 * Space::norm(h1));
}

void OrbitSimTester ::testSensors() {
    // At rest, panels to the Sun: the star tracker (along -Y) sees stars, the sun sensors the Sun
    MissionTestKit::SatState m = this->run(1.0f);
    ASSERT_TRUE(m.get_starValid());
    const MissionTestKit::Quat4& s = m.get_starQuat();
    const Space::Quat star = {static_cast<F64>(s[0]), static_cast<F64>(s[1]), static_cast<F64>(s[2]),
                              static_cast<F64>(s[3])};
    ASSERT_LT(Space::norm(Space::errorVector(this->component.getTruth().q, star)) / DEG, 0.05);
    ASSERT_TRUE(m.get_sunValid());
    ASSERT_LT(Space::angle(fromArray(m.get_sunBody()), Vec{1.0, 0.0, 0.0}) / DEG, 4.0);
    // The gyros read their bias at rest
    ASSERT_LT(Space::norm(fromArray(m.get_gyro())) / DEG, 0.12);
    ASSERT_GT(Space::norm(fromArray(m.get_gyro())) / DEG, 0.001);
    // The orbit from the ground, within 50 m per axis
    ASSERT_LT(Space::norm(fromArray(m.get_position()) - this->component.getTruth().r), 400.0);

    // Failed star tracker, failed sun sensors
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 1, MissionTestKit::SatSensor::STAR_TRACKER, true);
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 2, MissionTestKit::SatSensor::SUN_SENSOR, true);
    ASSERT_EVENTS_SensorFaultSet_SIZE(2);
    m = this->run(0.5f);
    ASSERT_FALSE(m.get_starValid());
    ASSERT_FALSE(m.get_sunValid());
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 3, MissionTestKit::SatSensor::STAR_TRACKER, false);
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 4, MissionTestKit::SatSensor::SUN_SENSOR, false);
    ASSERT_TRUE(this->run(0.5f).get_starValid());

    // Spinning faster than 1 deg/s: the star tracker loses the stars; the gyros measure the rate
    this->sendCmd_SIM_TUMBLE(TEST_INSTANCE_ID, 5, 3.0f);
    m = this->run(1.0f);
    ASSERT_FALSE(m.get_starValid());
    ASSERT_NEAR(Space::norm(fromArray(m.get_gyro())) / DEG, 3.0, 0.15);
}

void OrbitSimTester ::testImages() {
    // At the start the camera (+Z) looks along the orbit, not at Mars: a picture of the black sky
    this->run(STEP, Vec{0.0, 0.0, 0.0}, Vec{0.0, 0.0, 0.0}, true);
    ASSERT_EVENTS_ImageMissed_SIZE(1);
    ASSERT_EQ(this->component.getTruth().images, 0U);
    this->run(STEP);
    // Over the south pole the camera looks almost straight down: a picture of the polar cap
    SET_PARAM(START_ANOMALY, 270.0f);
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 1);
    ASSERT_LT(this->component.getTruth().offNadir, 5.0);
    this->run(STEP, Vec{0.0, 0.0, 0.0}, Vec{0.0, 0.0, 0.0}, true);
    ASSERT_EVENTS_ImageTaken_SIZE(1);
    ASSERT_LT(this->eventHistory_ImageTaken->at(0).latitude, -80.0f);
    ASSERT_NEAR(this->eventHistory_ImageTaken->at(0).offNadir, this->component.getTruth().offNadir, 0.1);
    // One picture per request, not one per step
    this->run(STEP);
    this->run(1.0f, Vec{0.0, 0.0, 0.0}, Vec{0.0, 0.0, 0.0}, true);
    ASSERT_EVENTS_ImageTaken_SIZE(2);
    ASSERT_EQ(last(this->tlmHistory_ImageCount), 2U);
}

void OrbitSimTester ::testPower() {
    // Panels square to the Sun: 590 W/m^2 x 0.09 m^2 x 28% = 14.9 W, 4 W of avionics (no solar pressure: the
    // CubeSat stays where it is, but for the slow turn of the gravity gradient)
    SET_PARAM(DISTURBANCE_TORQUE, 0.0f);
    this->sendCmd_SIM_SET_BATTERY(TEST_INSTANCE_ID, 1, 50.0f);
    this->run(360.0f);
    ASSERT_LT(this->component.getTruth().sunAngle, 10.0);
    ASSERT_NEAR(last(this->tlmHistory_SolarPower), 14.87f, 0.3f);
    ASSERT_NEAR(this->component.getTruth().battery, 50.0f + (14.87f - 4.0f) * 0.1f / 40.0f * 100.0f, 0.1f);

    // In the shadow with an empty battery: nothing works, the wheels give no torque
    SET_PARAM(START_ANOMALY, 180.0f);
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 2);
    ASSERT_TRUE(this->component.getTruth().eclipse);
    this->sendCmd_SIM_SET_BATTERY(TEST_INSTANCE_ID, 3, 0.0f);
    const MissionTestKit::SatState m = this->run(2.0f, Vec{0.002, 0.0, 0.0});
    ASSERT_EVENTS_BatteryEmpty_SIZE(1);
    ASSERT_LT(Space::norm(this->component.getTruth().w), 1.0e-6);
    ASSERT_FALSE(m.get_starValid());
    ASSERT_EQ(last(this->tlmHistory_Power), 0.0f);
}

void OrbitSimTester ::testSimulationControl() {
    this->sendCmd_SIM_SET_BATTERY(TEST_INSTANCE_ID, 1, 120.0f);
    ASSERT_CMD_RESPONSE(0, OrbitSimComponentBase::OPCODE_SIM_SET_BATTERY, 1, Fw::CmdResponse::VALIDATION_ERROR);
    this->sendCmd_SIM_TUMBLE(TEST_INSTANCE_ID, 2, 50.0f);
    ASSERT_CMD_RESPONSE(1, OrbitSimComponentBase::OPCODE_SIM_TUMBLE, 2, Fw::CmdResponse::VALIDATION_ERROR);
    ASSERT_EVENTS_InvalidArgument_SIZE(2);

    // Paused: the orbit and the attitude stand still
    this->sendCmd_SIM_TUMBLE(TEST_INSTANCE_ID, 3, 5.0f);
    ASSERT_EVENTS_Tumbled_SIZE(1);
    this->run(1.0f);
    const OrbitSim::Truth before = this->component.getTruth();
    this->sendCmd_SIM_PAUSE(TEST_INSTANCE_ID, 4);
    this->run(2.0f);
    ASSERT_TRUE(last(this->tlmHistory_Paused));
    ASSERT_EQ(this->component.getTruth().time, before.time);
    ASSERT_EQ(this->component.getTruth().q.w, before.q.w);
    this->sendCmd_SIM_RESUME(TEST_INSTANCE_ID, 5);
    this->run(1.0f);
    ASSERT_NEAR(this->component.getTruth().time, before.time + 1.0, 1.0e-6);
    ASSERT_NEAR(Space::norm(this->component.getTruth().w) / DEG, 5.0, 0.2);

    // Reset: the start of the orbit, at rest (START_RATE 0 here), full
    this->sendCmd_SIM_SET_BATTERY(TEST_INSTANCE_ID, 6, 30.0f);
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 7);
    ASSERT_EVENTS_SimReset_SIZE(1);
    const OrbitSim::Truth t = this->component.getTruth();
    ASSERT_EQ(t.time, 0.0);
    ASSERT_EQ(t.battery, 100.0f);
    ASSERT_EQ(t.propellant, 100.0f);
    ASSERT_LT(Space::norm(t.w), 1.0e-9);
}

}  // namespace MissionTestKit
