// ======================================================================
// \title  DriveCtrlTester.cpp
// \brief  cpp file for DriveCtrl component test harness implementation class
// ======================================================================

#include "DriveCtrlTester.hpp"

#include <algorithm>
#include <cmath>

// Update a parameter through the PRM_SET command, as the ground would do
#define SET_PARAM(NAME, VALUE)                                   \
    do {                                                         \
        this->paramSet_##NAME(VALUE, Fw::ParamValid::VALID);     \
        this->paramSend_##NAME(TEST_INSTANCE_ID, this->m_seq++); \
    } while (0)

// Send a command; the next tick dispatches it
#define SEND(NAME, ...) this->sendCmd_##NAME(TEST_INSTANCE_ID, this->m_seq++, __VA_ARGS__)
#define SEND0(NAME) this->sendCmd_##NAME(TEST_INSTANCE_ID, this->m_seq++)

namespace MissionTestKit {

namespace {
constexpr F32 PI = 3.14159265358979f;
constexpr F32 DEG = PI / 180.0f;
constexpr F32 G = 3.721f;
constexpr F32 TRACK = 2.2f;
constexpr F32 FAR = 1.0e6f;

F32 wrap(F32 a) {
    // Whole turns removed at once, no loop: bounded for any input (an infinite angle gives NaN)
    a = std::remainder(a, 2.0f * PI);
    return (a <= -PI) ? a + 2.0f * PI : a;
}
}  // namespace

// ----------------------------------------------------------------------
// Construction
// ----------------------------------------------------------------------

DriveCtrlTester ::DriveCtrlTester()
    : DriveCtrlGTestBase("DriveCtrlTester", DriveCtrlTester::MAX_HISTORY_SIZE),
      component("DriveCtrl"),
      m_seq(1),
      m_time(0.0),
      m_x(0.0f),
      m_y(0.0f),
      m_yaw(0.0f),
      m_slip(0.0f),
      m_pitch(0.0f),
      m_gyroBias(0.0f),
      m_battery(100.0f),
      m_drain(0.0f),
      m_crashed(false),
      m_voValid(true),
      m_sun(false),
      m_rockX(FAR),
      m_rockY(FAR),
      m_voSeq(0),
      m_nextVo(0.0),
      m_maxSpeed(0.0f) {
    for (U32 i = 0; i < 3; i++) {
        this->m_vo[i] = 0.0f;
        this->m_voLast[i] = 0.0f;
    }
    this->m_wheels[0] = 0.0f;
    this->m_wheels[1] = 0.0f;
    this->initComponents();
    this->connectPorts();
    // No parameter set by the tester: the component uses its defaults
    this->component.loadParameters();
}

DriveCtrlTester ::~DriveCtrlTester() {
    // Release the message queue of the queued component
    this->component.deinit();
}

// ----------------------------------------------------------------------
// The rover model
// ----------------------------------------------------------------------

MissionTestKit::RoverState DriveCtrlTester ::from_stepOut_handler(FwIndexType portNum,
                                                       F32 wheelLeft,
                                                       F32 wheelRight,
                                                       F32 dt,
                                                       const MissionTestKit::RoverStatus& status) {
    (void)portNum;
    (void)status;
    this->m_time += static_cast<F64>(dt);
    const bool moving = (not this->m_crashed) && (this->m_battery > 0.0f);
    const F32 wl = moving ? wheelLeft : 0.0f;
    const F32 wr = moving ? wheelRight : 0.0f;
    this->m_maxSpeed = std::max(this->m_maxSpeed, std::max(std::fabs(wl), std::fabs(wr)));
    // Skid steering with slip
    const F32 v = 0.5f * (wl + wr) * (1.0f - this->m_slip);
    const F32 w = (wr - wl) / TRACK * (1.0f - 0.5f * this->m_slip);
    this->m_x += v * std::cos(this->m_yaw) * dt;
    this->m_y += v * std::sin(this->m_yaw) * dt;
    this->m_yaw = wrap(this->m_yaw + w * dt);
    this->m_wheels[0] += wl * dt;
    this->m_wheels[1] += wr * dt;
    this->m_battery = std::max(this->m_battery - this->m_drain * dt * (std::fabs(wl) + std::fabs(wr)) / 0.3f, 0.0f);

    MissionTestKit::RoverState m;
    m.set_sampleTime(this->m_time);
    m.set_gyroZ(w + this->m_gyroBias);
    m.set_accelX(G * std::sin(this->m_pitch));
    m.set_accelY(0.0f);
    m.set_accelZ(G * std::cos(this->m_pitch));
    m.set_wheelLeft(this->m_wheels[0]);
    m.set_wheelRight(this->m_wheels[1]);
    // Visual odometry once per second: the true motion when valid
    if (this->m_time + 1.0e-6 >= this->m_nextVo) {
        this->m_nextVo = this->m_time + 1.0;
        if (this->m_voValid) {
            this->m_vo[0] += this->m_x - this->m_voLast[0];
            this->m_vo[1] += this->m_y - this->m_voLast[1];
            this->m_vo[2] = wrap(this->m_vo[2] + wrap(this->m_yaw - this->m_voLast[2]));
        }
        this->m_voLast[0] = this->m_x;
        this->m_voLast[1] = this->m_y;
        this->m_voLast[2] = this->m_yaw;
        this->m_voSeq++;
    }
    m.set_voSeq(this->m_voSeq);
    m.set_voValid(this->m_voValid);
    m.set_voX(this->m_vo[0]);
    m.set_voY(this->m_vo[1]);
    m.set_voYaw(this->m_vo[2]);
    // Hazard cameras: the edge of the rock, from the front of the rover (1 m ahead), within +-35 deg and 4 m
    F32 hazard = 99.0f;
    const F32 cx = this->m_x + std::cos(this->m_yaw), cy = this->m_y + std::sin(this->m_yaw);
    const F32 dx = this->m_rockX - cx, dy = this->m_rockY - cy;
    const F32 edge = std::sqrt(dx * dx + dy * dy) - 0.5f;
    if ((edge < 4.0f) && (std::fabs(wrap(std::atan2(dy, dx) - this->m_yaw)) < 35.0f * DEG)) {
        hazard = std::max(edge, 0.0f);
    }
    m.set_hazardRange(hazard);
    const bool still = (wl == 0.0f) && (wr == 0.0f);
    m.set_sunHeadingValid(this->m_sun && still);
    m.set_sunHeading(this->m_yaw);
    m.set_battery(this->m_battery);
    m.set_crashed(this->m_crashed);
    return m;
}

// ----------------------------------------------------------------------
// Helpers
// ----------------------------------------------------------------------

void DriveCtrlTester ::run(U32 seconds) {
    for (U32 i = 0; i < seconds; i++) {
        this->invoke_to_schedIn(0, 0);
    }
}

bool DriveCtrlTester ::runUntilStopped(U32 seconds) {
    // (the first tick dispatches the command)
    this->invoke_to_schedIn(0, 0);
    for (U32 i = 1; i < seconds; i++) {
        const MissionTestKit::DriveMode mode = this->component.getMode();
        if ((mode != MissionTestKit::DriveMode::DRIVING) && (mode != MissionTestKit::DriveMode::TURNING)) {
            return true;
        }
        this->invoke_to_schedIn(0, 0);
    }
    return false;
}

// ----------------------------------------------------------------------
// Tests
// ----------------------------------------------------------------------

void DriveCtrlTester ::testDriveToPoint() {
    SEND(DRIVE_TO, 3.0f, 0.0f);
    this->invoke_to_schedIn(0, 0);
    ASSERT_CMD_RESPONSE_SIZE(1);
    ASSERT_CMD_RESPONSE(0, DriveCtrlComponentBase::OPCODE_DRIVE_TO, 1, Fw::CmdResponse::OK);
    ASSERT_EVENTS_DriveStarted_SIZE(1);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::DRIVING);
    ASSERT_TRUE(this->runUntilStopped(60));
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::PARKED);
    ASSERT_EVENTS_Arrived_SIZE(1);
    ASSERT_NEAR(this->m_x, 3.0f, 0.2f);
    ASSERT_NEAR(this->m_y, 0.0f, 0.05f);
    // Driving speed: 0.15 m/s
    ASSERT_NEAR(this->m_maxSpeed, 0.15f, 0.01f);
    // The estimate follows the truth (no slip, perfect odometry)
    ASSERT_NEAR(this->component.getEstimate().x, this->m_x, 0.01f);
    this->run(1);
    ASSERT_EQ(last(this->tlmHistory_DriveCount), 1U);
    ASSERT_NEAR(last(this->tlmHistory_Odometer), this->m_x, 0.01f);
    ASSERT_EQ(last(this->tlmHistory_Mode), MissionTestKit::DriveMode::PARKED);
}

void DriveCtrlTester ::testTurnThenDrive() {
    SEND(DRIVE_TO, 0.0f, 3.0f);
    this->invoke_to_schedIn(0, 0);
    // 90 deg to the left: a turn in place first
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::TURNING);
    ASSERT_TRUE(this->runUntilStopped(120));
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::PARKED);
    ASSERT_NEAR(this->m_x, 0.0f, 0.1f);
    ASSERT_NEAR(this->m_y, 3.0f, 0.2f);
    ASSERT_NEAR(this->m_yaw / DEG, 90.0f, 3.0f);
    // Behind: another turn, then back to the origin
    SEND(DRIVE_TO, 0.0f, 0.0f);
    ASSERT_TRUE(this->runUntilStopped(120));
    ASSERT_NEAR(this->m_x, 0.0f, 0.1f);
    ASSERT_NEAR(this->m_y, 0.0f, 0.2f);
    ASSERT_EVENTS_Arrived_SIZE(2);
}

void DriveCtrlTester ::testTurnTo() {
    SEND(TURN_TO, -90.0f);
    ASSERT_TRUE(this->runUntilStopped(60));
    ASSERT_EVENTS_TurnStarted_SIZE(1);
    ASSERT_EVENTS_TurnDone_SIZE(1);
    ASSERT_NEAR(this->m_yaw / DEG, -90.0f, 1.5f);
    ASSERT_NEAR(this->m_x, 0.0f, 1.0e-3f);
    // Turn rate limited to 6 deg/s: wheels at 6 deg/s * 1.1 m
    ASSERT_NEAR(this->m_maxSpeed, 6.0f * DEG * 1.1f, 0.005f);
}

void DriveCtrlTester ::testRoute() {
    SEND(ROUTE_ADD, 2.0f, 0.0f);
    SEND(ROUTE_ADD, 2.0f, 2.0f);
    SEND(ROUTE_ADD, 0.0f, 2.0f);
    SEND0(ROUTE_START);
    ASSERT_TRUE(this->runUntilStopped(300));
    ASSERT_EVENTS_RoutePointAdded_SIZE(3);
    ASSERT_EVENTS_RouteStarted_SIZE(1);
    ASSERT_EVENTS_RoutePointReached_SIZE(3);
    ASSERT_EVENTS_RouteDone_SIZE(1);
    ASSERT_NEAR(this->m_x, 0.0f, 0.2f);
    ASSERT_NEAR(this->m_y, 2.0f, 0.2f);
    this->run(1);
    ASSERT_EQ(last(this->tlmHistory_RouteIndex), 0U);
    ASSERT_EQ(last(this->tlmHistory_RouteLength), 3U);

    // Again, stopped on the way: STOP parks the rover where it is
    SEND0(ROUTE_START);
    this->run(40);  // (a turn in place towards the first point, then the drive)
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::DRIVING);
    SEND0(STOP);
    this->run(1);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::PARKED);
    ASSERT_EVENTS_Stopped_SIZE(1);
    const F32 x = this->m_x, y = this->m_y;
    this->run(5);
    ASSERT_EQ(this->m_x, x);
    ASSERT_EQ(this->m_y, y);
    // Cleared: nothing to start
    SEND0(ROUTE_CLEAR);
    SEND0(ROUTE_START);
    this->run(1);
    ASSERT_EVENTS_RouteCleared_SIZE(1);
    ASSERT_EVENTS_RouteEmpty_SIZE(1);
}

void DriveCtrlTester ::testObstacleStop() {
    // A rock 6 m ahead on the way to (10, 0)
    this->m_rockX = 6.0f;
    this->m_rockY = 0.0f;
    SEND(DRIVE_TO, 10.0f, 0.0f);
    ASSERT_TRUE(this->runUntilStopped(120));
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::HAZARD_STOP);
    ASSERT_EVENTS_HazardStop_SIZE(1);
    ASSERT_EQ(this->eventHistory_HazardStop->at(0).kind, MissionTestKit::HazardKind::OBSTACLE);
    // Stopped about 1 m (HAZARD_DISTANCE) before the edge: front at 4.5 m, center at 3.5 m
    ASSERT_NEAR(this->m_x, 3.5f, 0.1f);
    this->run(1);
    ASSERT_EQ(last(this->tlmHistory_LastHazard), MissionTestKit::HazardKind::OBSTACLE);
    // Driving on is stopped again at once; backing up is allowed (the cameras look forward)
    SEND(DRIVE_TO, 10.0f, 0.0f);
    this->run(2);
    ASSERT_EVENTS_HazardStop_SIZE(2);
    ASSERT_NEAR(this->m_x, 3.5f, 0.1f);
    SEND(BACK_UP, 1.0f);
    ASSERT_TRUE(this->runUntilStopped(60));
    ASSERT_EVENTS_BackUpStarted_SIZE(1);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::PARKED);
    ASSERT_NEAR(this->m_x, 2.5f, 0.1f);
    // Around the rock: to the side, then past it
    SEND(ROUTE_ADD, 3.0f, 3.0f);
    SEND(ROUTE_ADD, 9.0f, 3.0f);
    SEND0(ROUTE_START);
    ASSERT_TRUE(this->runUntilStopped(300));
    ASSERT_EVENTS_RouteDone_SIZE(1);
    ASSERT_NEAR(this->m_x, 9.0f, 0.2f);
}

void DriveCtrlTester ::testSlip() {
    // 20% slip: the wheels over-report, the visual odometry measures the slip and keeps the position right
    this->m_slip = 0.2f;
    SEND(DRIVE_TO, 5.0f, 0.0f);
    ASSERT_TRUE(this->runUntilStopped(120));
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::PARKED);
    ASSERT_NEAR(this->m_x, 5.0f, 0.25f);
    ASSERT_NEAR(this->component.getEstimate().slip, 0.2f, 0.05f);
    this->run(1);
    ASSERT_NEAR(last(this->tlmHistory_EstSlip), 0.2f, 0.05f);

    // 80% slip: digging in, the drive stops
    this->m_slip = 0.8f;
    SEND(DRIVE_TO, 10.0f, 0.0f);
    ASSERT_TRUE(this->runUntilStopped(120));
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::HAZARD_STOP);
    ASSERT_EQ(this->eventHistory_HazardStop->at(0).kind, MissionTestKit::HazardKind::SLIP);
    ASSERT_LT(this->m_x, 6.0f);
}

void DriveCtrlTester ::testNavigationLost() {
    // Without visual odometry the wheels alone guide the rover: with slip it falls short of the target
    this->m_voValid = false;
    this->m_slip = 0.2f;
    SEND(DRIVE_TO, 1.0f, 0.0f);
    ASSERT_TRUE(this->runUntilStopped(60));
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::PARKED);
    ASSERT_NEAR(this->component.getEstimate().x, 1.0f, 0.2f);
    ASSERT_LT(this->m_x, 0.9f * this->component.getEstimate().x);
    // A long drive blind: stopped after VO_LOST_LIMIT (10 s)
    SEND(DRIVE_TO, 10.0f, 0.0f);
    ASSERT_TRUE(this->runUntilStopped(60));
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::HAZARD_STOP);
    ASSERT_EQ(this->eventHistory_HazardStop->at(0).kind, MissionTestKit::HazardKind::NAVIGATION);
    ASSERT_NEAR(this->eventHistory_HazardStop->at(0).value, 10.0f, 0.2f);
    // A longer limit: the drive goes on
    SET_PARAM(VO_LOST_LIMIT, 1000.0f);
    this->m_slip = 0.0f;
    SEND(DRIVE_TO, 4.0f, 0.0f);
    ASSERT_TRUE(this->runUntilStopped(60));
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::PARKED);
}

void DriveCtrlTester ::testTiltStop() {
    SEND(DRIVE_TO, 10.0f, 0.0f);
    this->run(5);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::DRIVING);
    // The ground rises: 20 deg is still fine, 30 deg is beyond TILT_LIMIT (25)
    this->m_pitch = 20.0f * DEG;
    this->run(3);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::DRIVING);
    ASSERT_NEAR(this->component.getEstimate().pitch / DEG, 20.0f, 0.5f);
    this->m_pitch = 30.0f * DEG;
    this->run(2);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::HAZARD_STOP);
    ASSERT_EQ(this->eventHistory_HazardStop->at(0).kind, MissionTestKit::HazardKind::TILT);
}

void DriveCtrlTester ::testBatteryReserve() {
    // Below the reserve (20%): refused
    this->m_battery = 15.0f;
    this->run(1);
    SEND(DRIVE_TO, 3.0f, 0.0f);
    this->run(1);
    ASSERT_CMD_RESPONSE(0, DriveCtrlComponentBase::OPCODE_DRIVE_TO, 1, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_EVENTS_DriveRefused_SIZE(1);
    ASSERT_EQ(this->eventHistory_DriveRefused->at(0).kind, MissionTestKit::HazardKind::BATTERY);
    ASSERT_EQ(this->m_x, 0.0f);
    // Above it, draining while driving: the drive stops at the reserve
    this->m_battery = 22.0f;
    this->m_drain = 0.2f;
    this->run(1);
    SEND(DRIVE_TO, 20.0f, 0.0f);
    ASSERT_TRUE(this->runUntilStopped(120));
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::HAZARD_STOP);
    ASSERT_EQ(this->eventHistory_HazardStop->at(0).kind, MissionTestKit::HazardKind::BATTERY);
    ASSERT_NEAR(this->m_battery, 20.0f, 0.1f);
    ASSERT_NEAR(this->m_x, 1.5f, 0.2f);
}

void DriveCtrlTester ::testHeadingSources() {
    // Gyro bias 0.2 deg/s: learned at rest (no visual odometry: it would correct the heading too)
    this->m_voValid = false;
    this->m_gyroBias = 0.2f * DEG;
    this->run(30);
    ASSERT_NEAR(this->component.getEstimate().bias / DEG, 0.2f, 0.01f);
    // Meanwhile the heading drifted (the bias was not known at the start)...
    const F32 drift = this->component.getEstimate().yaw;
    ASSERT_GT(std::fabs(drift) / DEG, 0.5f);
    // ...the sun at rest brings it back
    this->m_sun = true;
    this->run(20);
    ASSERT_NEAR(this->component.getEstimate().yaw / DEG, 0.0f, 0.1f);
    // The ground gives the heading
    SEND(SET_HEADING, 45.0f);
    this->run(1);
    ASSERT_EVENTS_HeadingSet_SIZE(1);
    ASSERT_NEAR(this->eventHistory_HeadingSet->at(0).heading, 45.0f, 1.0e-3f);
    // (the sun then pulls it back to the truth)
    this->run(20);
    ASSERT_NEAR(this->component.getEstimate().yaw / DEG, 0.0f, 0.5f);
}

void DriveCtrlTester ::testLost() {
    SEND(DRIVE_TO, 10.0f, 0.0f);
    this->run(5);
    this->m_crashed = true;
    this->run(1);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::LOST);
    ASSERT_EVENTS_VehicleLost_SIZE(1);
    SEND(DRIVE_TO, 0.0f, 0.0f);
    SEND(TURN_TO, 90.0f);
    SEND(BACK_UP, 1.0f);
    this->run(1);
    ASSERT_EVENTS_RoverLost_SIZE(3);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::LOST);
}

void DriveCtrlTester ::testPowerOn() {
    SEND(DRIVE_TO, 5.0f, 0.0f);
    this->run(10);
    ASSERT_GT(this->component.getEstimate().x, 1.0f);
    // The simulation restarts: clock and wheel counters back to zero, rover at the origin
    this->m_time = 0.0;
    this->m_nextVo = 0.0;
    this->m_x = 0.0f;
    this->m_wheels[0] = 0.0f;
    this->m_wheels[1] = 0.0f;
    this->run(1);
    ASSERT_EVENTS_PowerOn_SIZE(1);
    ASSERT_EQ(this->component.getMode(), MissionTestKit::DriveMode::PARKED);
    ASSERT_NEAR(this->component.getEstimate().x, 0.0f, 1.0e-3f);
    // It drives again from there
    SEND(DRIVE_TO, 2.0f, 0.0f);
    ASSERT_TRUE(this->runUntilStopped(60));
    ASSERT_NEAR(this->m_x, 2.0f, 0.2f);

    // Another landing site, given by the ground: the navigation starts there
    SET_PARAM(START_X, 1.0f);
    SET_PARAM(START_Y, -3.0f);
    this->m_time = 0.0;
    this->m_nextVo = 0.0;
    this->m_x = 1.0f;
    this->m_y = -3.0f;
    this->m_wheels[0] = 0.0f;
    this->m_wheels[1] = 0.0f;
    this->run(1);
    ASSERT_EVENTS_PowerOn_SIZE(2);
    // (the counters start again: the drive before is not of this power-on)
    ASSERT_EQ(last(this->tlmHistory_DriveCount), 0U);
    ASSERT_EQ(last(this->tlmHistory_Odometer), 0.0f);
    ASSERT_NEAR(this->component.getEstimate().x, 1.0f, 1.0e-3f);
    ASSERT_NEAR(this->component.getEstimate().y, -3.0f, 1.0e-3f);
    SEND(DRIVE_TO, 3.0f, -3.0f);
    ASSERT_TRUE(this->runUntilStopped(60));
    ASSERT_NEAR(this->m_x, 3.0f, 0.2f);
    ASSERT_NEAR(this->m_y, -3.0f, 0.1f);
}

void DriveCtrlTester ::testInvalidCommands() {
    SEND(DRIVE_TO, 200.0f, 0.0f);
    SEND(BACK_UP, 20.0f);
    SEND(BACK_UP, 0.0f);
    SEND(ROUTE_ADD, 0.0f, -150.0f);
    SEND0(ROUTE_START);
    this->run(1);
    ASSERT_EVENTS_InvalidArgument_SIZE(4);
    ASSERT_EVENTS_RouteEmpty_SIZE(1);
    ASSERT_CMD_RESPONSE(0, DriveCtrlComponentBase::OPCODE_DRIVE_TO, 1, Fw::CmdResponse::VALIDATION_ERROR);
    ASSERT_CMD_RESPONSE(4, DriveCtrlComponentBase::OPCODE_ROUTE_START, 5, Fw::CmdResponse::EXECUTION_ERROR);
    // A full route
    for (U32 i = 0; i < DriveCtrl::MAX_ROUTE_POINTS + 1; i++) {
        SEND(ROUTE_ADD, static_cast<F32>(i), 0.0f);
        this->run(1);
    }
    ASSERT_EVENTS_RouteFull_SIZE(1);
    ASSERT_EQ(this->m_x, 0.0f);
}

}  // namespace MissionTestKit
