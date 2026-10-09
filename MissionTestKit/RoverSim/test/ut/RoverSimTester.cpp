// ======================================================================
// \title  RoverSimTester.cpp
// \brief  cpp file for RoverSim component test harness implementation class
// ======================================================================

#include "RoverSimTester.hpp"

#include <cmath>
#include <fstream>
#include <string>

// Update a parameter through the PRM_SET command, as the ground would do
#define SET_PARAM(NAME, VALUE)                                   \
    do {                                                         \
        this->paramSet_##NAME(VALUE, Fw::ParamValid::VALID);     \
        this->paramSend_##NAME(TEST_INSTANCE_ID, this->m_seq++); \
    } while (0)

namespace MissionTestKit {

namespace {
constexpr F32 DEG = 3.14159265f / 180.0f;
}

// ----------------------------------------------------------------------
// Construction and destruction
// ----------------------------------------------------------------------

RoverSimTester ::RoverSimTester()
    : RoverSimGTestBase("RoverSimTester", RoverSimTester::MAX_HISTORY_SIZE), component("RoverSim"), m_seq(1000) {
    this->initComponents();
    this->connectPorts();
    // No generated rocks (only the ones placed by the tests); every other parameter keeps its default
    this->paramSet_TERRAIN_ROCKS(0, Fw::ParamValid::VALID);
    this->component.loadParameters();
}

RoverSimTester ::~RoverSimTester() {}

// ----------------------------------------------------------------------
// Helper functions
// ----------------------------------------------------------------------

MissionTestKit::RoverState RoverSimTester ::drive(F32 left, F32 right, F32 duration) {
    MissionTestKit::RoverState state;
    const U32 steps = static_cast<U32>(std::lround(duration / STEP));
    for (U32 i = 0; i < steps; i++) {
        state = this->invoke_to_step(0, left, right, STEP, MissionTestKit::RoverStatus());
    }
    return state;
}

// ----------------------------------------------------------------------
// Tests
// ----------------------------------------------------------------------

void RoverSimTester ::testDriveStraight() {
    // 20 s at 0.15 m/s on the firm ground of the landing area: 3 m of wheel turn, 3% of slip
    const MissionTestKit::RoverState m = this->drive(0.15f, 0.15f, 20.0f);
    const RoverSim::Truth t = this->component.getTruth();
    ASSERT_NEAR(t.x, 3.0f * (1.0f - 0.03f), 0.02f);
    ASSERT_NEAR(t.y, 0.0f, 1.0e-3f);
    ASSERT_NEAR(t.yaw, 0.0f, 1.0e-4f);
    ASSERT_FALSE(t.onSand);
    ASSERT_NEAR(t.slip, 0.03f, 1.0e-3f);
    // The wheels count the turn, slip included; the visual odometry follows the true motion
    ASSERT_NEAR(m.get_wheelLeft(), 3.0f, 0.05f);
    ASSERT_NEAR(m.get_wheelRight(), 3.0f, 0.05f);
    ASSERT_TRUE(m.get_voValid());
    ASSERT_GE(m.get_voSeq(), 19U);
    ASSERT_NEAR(m.get_voX(), t.x, 0.2f);
    ASSERT_NEAR(m.get_voY(), 0.0f, 0.1f);
    // Flat ground: gravity straight down in the body
    ASSERT_NEAR(m.get_accelZ(), 3.721f, 0.05f);
    ASSERT_NEAR(last(this->tlmHistory_GroundSpeed), 0.15f * 0.97f, 1.0e-3f);
    ASSERT_NEAR(last(this->tlmHistory_PosX), t.x, 1.0e-4f);
    ASSERT_FALSE(t.crashed);

    // Backwards: back to the start
    this->drive(-0.15f, -0.15f, 20.0f);
    ASSERT_NEAR(this->component.getTruth().x, 0.0f, 0.02f);
}

void RoverSimTester ::testTurnInPlace() {
    // Skid steering: wheels at opposite speeds turn the rover about its center
    const MissionTestKit::RoverState m = this->drive(-0.15f, 0.15f, 10.0f);
    const RoverSim::Truth t = this->component.getTruth();
    const F32 rate = 0.3f / 2.2f * (1.0f - 0.5f * 0.03f);
    ASSERT_NEAR(t.yaw, rate * 10.0f, 0.01f);
    ASSERT_NEAR(t.x, 0.0f, 1.0e-3f);
    ASSERT_NEAR(t.y, 0.0f, 1.0e-3f);
    ASSERT_NEAR(m.get_gyroZ(), rate, 0.005f);
    ASSERT_NEAR(last(this->tlmHistory_Yaw), rate * 10.0f / DEG, 0.5f);
    // The other way
    this->drive(0.15f, -0.15f, 10.0f);
    ASSERT_NEAR(this->component.getTruth().yaw, 0.0f, 0.01f);
}

void RoverSimTester ::testSandSlip() {
    // All sand outside the landing area; a faster rover to get there quickly
    SET_PARAM(TERRAIN_SAND, 1.0f);
    SET_PARAM(MAX_WHEEL_SPEED, 1.0f);
    for (U32 i = 0; (i < 1000) && (this->component.getTruth().x < 25.0f); i++) {
        this->drive(1.0f, 1.0f, STEP);
    }
    const RoverSim::Truth before = this->component.getTruth();
    ASSERT_GE(before.x, 25.0f);
    ASSERT_TRUE(before.onSand);
    const MissionTestKit::RoverState m0 = this->drive(0.5f, 0.5f, STEP);
    const RoverSim::Truth start = this->component.getTruth();
    const MissionTestKit::RoverState m1 = this->drive(0.5f, 0.5f, 5.0f);
    const RoverSim::Truth end = this->component.getTruth();
    ASSERT_TRUE(end.onSand);
    ASSERT_TRUE(last(this->tlmHistory_OnSand));
    ASSERT_GE(end.slip, 0.3f - 1.0e-4f);
    // The wheels turned more than the rover moved: the odometry over-reports
    const F32 wheels = m1.get_wheelLeft() - m0.get_wheelLeft();
    const F32 moved = std::hypot(end.x - start.x, end.y - start.y);
    ASSERT_NEAR(wheels, 2.5f, 0.1f);
    ASSERT_LE(moved, 0.75f * wheels);
    // No features on smooth sand: the visual odometry is lost
    ASSERT_FALSE(m1.get_voValid());
}

void RoverSimTester ::testRockBlocks() {
    // A rock 1 m high ahead: the hazard cameras see its edge 2 m from the front of the rover
    this->sendCmd_SIM_PLACE_ROCK(TEST_INSTANCE_ID, 1, 4.0f, 0.0f, 1.0f, 1.0f);
    ASSERT_CMD_RESPONSE(0, RoverSimComponentBase::OPCODE_SIM_PLACE_ROCK, 1, Fw::CmdResponse::OK);
    MissionTestKit::RoverState m = this->drive(0.0f, 0.0f, STEP);
    ASSERT_NEAR(m.get_hazardRange(), 2.0f, 0.05f);
    // Off to the side the cameras do not see it
    this->drive(-0.15f, 0.15f, 1.5708f / (0.3f / 2.2f * 0.985f));
    m = this->drive(0.0f, 0.0f, STEP);
    ASSERT_GT(m.get_hazardRange(), 50.0f);
    this->drive(0.15f, -0.15f, 1.5708f / (0.3f / 2.2f * 0.985f));
    ASSERT_NEAR(this->component.getTruth().yaw, 0.0f, 0.02f);

    // Driving on: higher than the ground clearance, the rock blocks the rover and the wheels spin
    m = this->drive(0.15f, 0.15f, 30.0f);
    const RoverSim::Truth t = this->component.getTruth();
    ASSERT_TRUE(t.blocked);
    ASSERT_EVENTS_Blocked_SIZE(1);
    ASSERT_NEAR(t.x, 1.97f, 0.1f);
    ASSERT_NEAR(t.slip, 1.0f, 1.0e-4f);
    ASSERT_NEAR(t.speed, 0.0f, 1.0e-4f);
    ASSERT_GT(m.get_wheelLeft(), 4.0f);
    ASSERT_LT(m.get_hazardRange(), 0.7f);
    // Backing off frees it
    this->drive(-0.15f, -0.15f, 2.0f);
    ASSERT_FALSE(this->component.getTruth().blocked);
    ASSERT_LT(this->component.getTruth().x, 1.8f);
}

void RoverSimTester ::testRollover() {
    // A rock lower than the ground clearance: the rover climbs it, pitching up about 14 deg (all on the flat
    // landing area: beyond 4 m from the origin the relief of the terrain starts)
    this->sendCmd_SIM_PLACE_ROCK(TEST_INSTANCE_ID, 1, 4.0f, 0.0f, 2.0f, 0.5f);
    F32 highest = 0.0f;
    for (U32 i = 0; (i < 500) && (this->component.getTruth().x < 3.5f); i++) {
        this->drive(0.15f, 0.15f, STEP);
        highest = std::max(highest, this->component.getTruth().pitch);
    }
    ASSERT_GE(this->component.getTruth().x, 3.5f);
    ASSERT_NEAR(highest / DEG, 14.0f, 2.0f);
    ASSERT_EVENTS_Rollover_SIZE(0);
    ASSERT_EVENTS_Blocked_SIZE(0);

    // With a tilt limit below that, the same climb rolls the rover over: lost, it does not move anymore
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 2);
    SET_PARAM(ROLLOVER_TILT, 10.0f);
    this->drive(0.15f, 0.15f, 30.0f);
    const RoverSim::Truth t = this->component.getTruth();
    ASSERT_TRUE(t.crashed);
    ASSERT_EVENTS_Rollover_SIZE(1);
    ASSERT_TRUE(last(this->tlmHistory_Crashed));
    const F32 x = t.x;
    this->drive(0.15f, 0.15f, 5.0f);
    ASSERT_NEAR(this->component.getTruth().x, x, 1.0e-4f);
}

void RoverSimTester ::testEnergy() {
    // Driving at full speed: 70 W of avionics + 150 W of motors, 110 W from the RTG: -110 W
    this->drive(0.15f, 0.15f, 60.0f);
    ASSERT_NEAR(last(this->tlmHistory_Power), 220.0f, 1.0f);
    const F32 drained = 100.0f - this->component.getTruth().battery;
    ASSERT_NEAR(drained, 110.0f * 60.0f / 3600.0f / 1600.0f * 100.0f, 0.005f);

    // At rest the RTG recharges it (+40 W)
    this->sendCmd_SIM_SET_BATTERY(TEST_INSTANCE_ID, 1, 50.0f);
    ASSERT_EVENTS_BatteryForced_SIZE(1);
    this->drive(0.0f, 0.0f, 360.0f);
    ASSERT_NEAR(this->component.getTruth().battery, 50.0f + 40.0f * 0.1f / 1600.0f * 100.0f, 0.005f);
    ASSERT_NEAR(last(this->tlmHistory_Power), 70.0f, 0.1f);

    // Without the RTG and with an empty battery the wheels stop
    SET_PARAM(RTG_POWER, 0.0f);
    this->sendCmd_SIM_SET_BATTERY(TEST_INSTANCE_ID, 2, 0.0f);
    const F32 x = this->component.getTruth().x;
    this->drive(0.15f, 0.15f, 5.0f);
    ASSERT_NEAR(this->component.getTruth().x, x, 1.0e-4f);
    ASSERT_NEAR(last(this->tlmHistory_Power), 0.0f, 1.0e-4f);
}

void RoverSimTester ::testSunSensor() {
    // At noon, at rest: the heading from the sun, about 1 deg of noise
    this->drive(-0.15f, 0.15f, 3.0f);
    MissionTestKit::RoverState m = this->drive(0.0f, 0.0f, 1.0f);
    ASSERT_TRUE(m.get_sunHeadingValid());
    ASSERT_NEAR(m.get_sunHeading(), this->component.getTruth().yaw, 4.0f * DEG);
    // Moving: no fix
    m = this->drive(0.15f, 0.15f, 1.0f);
    ASSERT_FALSE(m.get_sunHeadingValid());
    // At night: no fix
    SET_PARAM(START_SOLAR_HOUR, 22.0f);
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 1);
    m = this->drive(0.0f, 0.0f, 1.0f);
    ASSERT_FALSE(m.get_sunHeadingValid());
    ASSERT_NEAR(last(this->tlmHistory_SolarTime), 22.0f, 0.01f);
    // Daylight but a dust storm: no fix
    SET_PARAM(START_SOLAR_HOUR, 12.0f);
    SET_PARAM(DUST_OPACITY, 3.0f);
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 2);
    m = this->drive(0.0f, 0.0f, 1.0f);
    ASSERT_FALSE(m.get_sunHeadingValid());
}

void RoverSimTester ::testSensorFaults() {
    this->sendCmd_SIM_PLACE_ROCK(TEST_INSTANCE_ID, 1, 4.0f, 0.0f, 1.0f, 1.0f);
    MissionTestKit::RoverState m = this->drive(0.0f, 0.0f, 2.0f);
    ASSERT_TRUE(m.get_voValid());
    ASSERT_LT(m.get_hazardRange(), 3.0f);
    // Failed: no visual odometry, no hazard seen
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 2, MissionTestKit::RoverSensor::VISUAL_ODOMETRY, true);
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 3, MissionTestKit::RoverSensor::HAZCAM, true);
    ASSERT_EVENTS_SensorFaultSet_SIZE(2);
    const U32 seq = m.get_voSeq();
    m = this->drive(0.0f, 0.0f, 2.0f);
    ASSERT_GT(m.get_voSeq(), seq);
    ASSERT_FALSE(m.get_voValid());
    ASSERT_GT(m.get_hazardRange(), 50.0f);
    // Repaired
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 4, MissionTestKit::RoverSensor::VISUAL_ODOMETRY, false);
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 5, MissionTestKit::RoverSensor::HAZCAM, false);
    m = this->drive(0.0f, 0.0f, 2.0f);
    ASSERT_TRUE(m.get_voValid());
    ASSERT_LT(m.get_hazardRange(), 3.0f);
}

void RoverSimTester ::testSimulationControl() {
    // Invalid arguments are refused
    this->sendCmd_SIM_SET_BATTERY(TEST_INSTANCE_ID, 1, 120.0f);
    ASSERT_CMD_RESPONSE(0, RoverSimComponentBase::OPCODE_SIM_SET_BATTERY, 1, Fw::CmdResponse::VALIDATION_ERROR);
    this->sendCmd_SIM_PLACE_ROCK(TEST_INSTANCE_ID, 2, 1.0f, 0.0f, 1.0f, 1.0f);  // (under the rover)
    ASSERT_CMD_RESPONSE(1, RoverSimComponentBase::OPCODE_SIM_PLACE_ROCK, 2, Fw::CmdResponse::VALIDATION_ERROR);
    this->sendCmd_SIM_PLACE_ROCK(TEST_INSTANCE_ID, 3, 300.0f, 0.0f, 1.0f, 1.0f);
    ASSERT_CMD_RESPONSE(2, RoverSimComponentBase::OPCODE_SIM_PLACE_ROCK, 3, Fw::CmdResponse::VALIDATION_ERROR);
    ASSERT_EVENTS_InvalidArgument_SIZE(3);

    // Paused: nothing moves, the time stands still
    this->drive(0.15f, 0.15f, 2.0f);
    const RoverSim::Truth before = this->component.getTruth();
    this->sendCmd_SIM_PAUSE(TEST_INSTANCE_ID, 4);
    this->drive(0.15f, 0.15f, 2.0f);
    ASSERT_TRUE(last(this->tlmHistory_Paused));
    ASSERT_EQ(this->component.getTruth().time, before.time);
    ASSERT_EQ(this->component.getTruth().x, before.x);
    this->sendCmd_SIM_RESUME(TEST_INSTANCE_ID, 5);
    this->drive(0.15f, 0.15f, 2.0f);
    ASSERT_GT(this->component.getTruth().x, before.x + 0.2f);

    // Reset: back at the origin, battery full, time zero; placed rocks are kept, then removed
    this->sendCmd_SIM_PLACE_ROCK(TEST_INSTANCE_ID, 6, 20.0f, 0.0f, 1.0f, 1.0f);
    this->sendCmd_SIM_SET_BATTERY(TEST_INSTANCE_ID, 7, 30.0f);
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 8);
    ASSERT_EVENTS_SimReset_SIZE(1);
    const RoverSim::Truth t = this->component.getTruth();
    ASSERT_EQ(t.x, 0.0f);
    ASSERT_EQ(t.time, 0.0);
    ASSERT_EQ(t.battery, 100.0f);
    ASSERT_EQ(this->component.getTerrain().getPlacedRockCount(), 1U);
    this->sendCmd_SIM_CLEAR_ROCKS(TEST_INSTANCE_ID, 9);
    ASSERT_EQ(this->component.getTerrain().getPlacedRockCount(), 0U);
    ASSERT_EQ(last(this->tlmHistory_PlacedRocks), 0U);

    // Another landing site: the reset puts the rover there (beside the helicopter pad)
    SET_PARAM(START_X, 1.0f);
    SET_PARAM(START_Y, -3.0f);
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 10);
    ASSERT_EQ(this->component.getTruth().x, 1.0f);
    ASSERT_EQ(this->component.getTruth().y, -3.0f);
    const MissionTestKit::RoverState m = this->drive(0.15f, 0.15f, 3.0f);
    // (the visual odometry measures the motion from there, not from the origin)
    ASSERT_NEAR(m.get_voX(), this->component.getTruth().x - 1.0f, 0.05f);
    ASSERT_NEAR(m.get_voY(), 0.0f, 0.05f);

    // A new terrain seed: a new terrain at the next step
    SET_PARAM(TERRAIN_SEED, 42);
    this->drive(0.0f, 0.0f, STEP);
    ASSERT_EQ(this->component.getTerrain().getSeed(), 42U);
    ASSERT_EQ(last(this->tlmHistory_TerrainSeed), 42U);
}

void RoverSimTester ::testRecording() {
    // Parked: nothing to record, no file
    this->drive(0.0f, 0.0f, 2.0f);
    ASSERT_STREQ(this->component.getRecordingPath(), "");

    // Three seconds of drive into a rock
    this->sendCmd_SIM_PLACE_ROCK(TEST_INSTANCE_ID, 1, 3.4f, 0.0f, 1.0f, 1.0f);
    this->drive(0.15f, 0.15f, 3.0f);
    const std::string path = this->component.getRecordingPath();
    ASSERT_NE(path.find("/tmp/rover-ut-recordings/"), std::string::npos);
    ASSERT_NE(path.find("-rover-"), std::string::npos);

    std::ifstream file(path);
    std::string line;
    ASSERT_TRUE(std::getline(file, line));
    ASSERT_EQ(line.rfind("{\"meta\":{\"version\":4,\"vehicle\":\"rover\"", 0), 0U) << line;
    ASSERT_NE(line.find("\"fields\":[\"t\",\"fsw\",\"x\""), std::string::npos);
    ASSERT_NE(line.find("\"slip\",\"eSlip\",\"hazard\",\"onSand\",\"wheelL\",\"wheelR\"]"), std::string::npos);
    U32 frames = 0;
    bool rock = false;
    std::string lastFrame;
    while (std::getline(file, line)) {
        if (line[0] == '[') {
            frames++;
            lastFrame = line;
        } else {
            rock = rock || (line.find("{\"event\":\"RockPlaced\"") == 0);
        }
    }
    // 3 s at 5 Hz, the placed rock for the replay
    ASSERT_NEAR(frames, 15U, 1U);
    ASSERT_TRUE(rock);
    const F64 t = std::strtod(lastFrame.c_str() + 1, nullptr);
    ASSERT_NEAR(t, last(this->tlmHistory_SimTime), 0.21);

    // A reset closes the recording, the next drive opens a new one
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 2);
    ASSERT_STREQ(this->component.getRecordingPath(), "");
    this->drive(0.15f, 0.15f, 0.5f);
    ASSERT_STRNE(this->component.getRecordingPath(), path.c_str());
}

}  // namespace MissionTestKit
