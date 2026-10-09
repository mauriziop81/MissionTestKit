// ======================================================================
// \title  AdcsCtrlTestMain.cpp
// \brief  cpp file for AdcsCtrl component test main function
// ======================================================================

#include "AdcsCtrlTester.hpp"

TEST(Modes, DetumbleThenSunSafe) {
    MissionTestKit::AdcsCtrlTester tester;
    tester.testDetumbleThenSunSafe();
}

TEST(Pointing, Nadir) {
    MissionTestKit::AdcsCtrlTester tester;
    tester.testNadirPointing();
}

TEST(Pointing, TargetAndImage) {
    MissionTestKit::AdcsCtrlTester tester;
    tester.testTargetAndImage();
}

TEST(Wheels, MomentumDump) {
    MissionTestKit::AdcsCtrlTester tester;
    tester.testMomentumDump();
}

TEST(Safety, Battery) {
    MissionTestKit::AdcsCtrlTester tester;
    tester.testSafetyBattery();
}

TEST(Safety, StarTracker) {
    MissionTestKit::AdcsCtrlTester tester;
    tester.testSafetyStarTracker();
}

TEST(Safety, Rate) {
    MissionTestKit::AdcsCtrlTester tester;
    tester.testSafetyRate();
}

TEST(Commands, Refusals) {
    MissionTestKit::AdcsCtrlTester tester;
    tester.testRefusals();
}

TEST(Modes, PowerOn) {
    MissionTestKit::AdcsCtrlTester tester;
    tester.testPowerOn();
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
