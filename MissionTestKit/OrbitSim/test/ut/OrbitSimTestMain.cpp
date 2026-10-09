// ======================================================================
// \title  OrbitSimTestMain.cpp
// \brief  cpp file for OrbitSim component test main function
// ======================================================================

#include "OrbitSimTester.hpp"

TEST(Orbit, Circular) {
    MissionTestKit::OrbitSimTester tester;
    tester.testCircularOrbit();
}

TEST(Orbit, Eclipse) {
    MissionTestKit::OrbitSimTester tester;
    tester.testEclipse();
}

TEST(Attitude, MomentumExchange) {
    MissionTestKit::OrbitSimTester tester;
    tester.testMomentumExchange();
}

TEST(Attitude, WheelsAndThrusters) {
    MissionTestKit::OrbitSimTester tester;
    tester.testWheelsAndThrusters();
}

TEST(Sensors, All) {
    MissionTestKit::OrbitSimTester tester;
    tester.testSensors();
}

TEST(Camera, Images) {
    MissionTestKit::OrbitSimTester tester;
    tester.testImages();
}

TEST(Energy, Power) {
    MissionTestKit::OrbitSimTester tester;
    tester.testPower();
}

TEST(Simulation, Control) {
    MissionTestKit::OrbitSimTester tester;
    tester.testSimulationControl();
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
