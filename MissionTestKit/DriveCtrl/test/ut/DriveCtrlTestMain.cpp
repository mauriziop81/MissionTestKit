// ======================================================================
// \title  DriveCtrlTestMain.cpp
// \brief  cpp file for DriveCtrl component test main function
// ======================================================================

#include "DriveCtrlTester.hpp"

TEST(Drive, DriveToPoint) {
    MissionTestKit::DriveCtrlTester tester;
    tester.testDriveToPoint();
}

TEST(Drive, TurnThenDrive) {
    MissionTestKit::DriveCtrlTester tester;
    tester.testTurnThenDrive();
}

TEST(Drive, TurnTo) {
    MissionTestKit::DriveCtrlTester tester;
    tester.testTurnTo();
}

TEST(Drive, Route) {
    MissionTestKit::DriveCtrlTester tester;
    tester.testRoute();
}

TEST(Safety, ObstacleStop) {
    MissionTestKit::DriveCtrlTester tester;
    tester.testObstacleStop();
}

TEST(Safety, Slip) {
    MissionTestKit::DriveCtrlTester tester;
    tester.testSlip();
}

TEST(Safety, NavigationLost) {
    MissionTestKit::DriveCtrlTester tester;
    tester.testNavigationLost();
}

TEST(Safety, TiltStop) {
    MissionTestKit::DriveCtrlTester tester;
    tester.testTiltStop();
}

TEST(Safety, BatteryReserve) {
    MissionTestKit::DriveCtrlTester tester;
    tester.testBatteryReserve();
}

TEST(Navigation, HeadingSources) {
    MissionTestKit::DriveCtrlTester tester;
    tester.testHeadingSources();
}

TEST(Safety, Lost) {
    MissionTestKit::DriveCtrlTester tester;
    tester.testLost();
}

TEST(Navigation, PowerOn) {
    MissionTestKit::DriveCtrlTester tester;
    tester.testPowerOn();
}

TEST(Commands, Invalid) {
    MissionTestKit::DriveCtrlTester tester;
    tester.testInvalidCommands();
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
