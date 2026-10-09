// ======================================================================
// \title  RoverSimTestMain.cpp
// \brief  cpp file for RoverSim component test main function
// ======================================================================

#include "RoverSimTester.hpp"

TEST(Drive, Straight) {
    MissionTestKit::RoverSimTester tester;
    tester.testDriveStraight();
}

TEST(Drive, TurnInPlace) {
    MissionTestKit::RoverSimTester tester;
    tester.testTurnInPlace();
}

TEST(Ground, SandSlip) {
    MissionTestKit::RoverSimTester tester;
    tester.testSandSlip();
}

TEST(Ground, RockBlocks) {
    MissionTestKit::RoverSimTester tester;
    tester.testRockBlocks();
}

TEST(Ground, Rollover) {
    MissionTestKit::RoverSimTester tester;
    tester.testRollover();
}

TEST(Energy, BatteryAndRtg) {
    MissionTestKit::RoverSimTester tester;
    tester.testEnergy();
}

TEST(Sensors, SunSensor) {
    MissionTestKit::RoverSimTester tester;
    tester.testSunSensor();
}

TEST(Sensors, Faults) {
    MissionTestKit::RoverSimTester tester;
    tester.testSensorFaults();
}

TEST(Simulation, Control) {
    MissionTestKit::RoverSimTester tester;
    tester.testSimulationControl();
}

TEST(Recorder, DriveRecording) {
    // The recorder is enabled by the environment before the component loads its parameters
    ASSERT_EQ(system("rm -rf /tmp/rover-ut-recordings && mkdir -p /tmp/rover-ut-recordings"), 0);
    setenv(MissionTestKit::RoverSim::RECORD_DIR_ENV, "/tmp/rover-ut-recordings", 1);
    {
        MissionTestKit::RoverSimTester tester;
        tester.testRecording();
    }
    unsetenv(MissionTestKit::RoverSim::RECORD_DIR_ENV);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
