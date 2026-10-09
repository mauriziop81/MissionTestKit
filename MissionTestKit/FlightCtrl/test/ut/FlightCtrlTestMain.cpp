// ======================================================================
// \title  FlightCtrlTestMain.cpp
// \brief  cpp file for FlightCtrl component test main function
// ======================================================================

#include "FlightCtrlTester.hpp"

TEST(Vertical, TakeoffAndHover) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testTakeoffAndHover();
}

TEST(Vertical, GotoAltitude) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testGotoAltitude();
}

TEST(Vertical, GentleLanding) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testGentleLanding();
}

TEST(Horizontal, GotoPosition) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testGotoPosition();
}

TEST(Horizontal, AttitudeControl) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testAttitudeControl();
}

TEST(Horizontal, WindCompensation) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testWindCompensation();
}

TEST(Horizontal, TerrainFollowing) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testTerrainFollowing();
}

TEST(Horizontal, ReturnHome) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testReturnHome();
}

TEST(Safety, AltitudeLimit) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testAltitudeLimit();
}

TEST(Safety, MaxAltitudeParameter) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testMaxAltitudeParameter();
}

TEST(Safety, Geofence) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testGeofence();
}

TEST(Safety, CruiseTooLow) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testCruiseTooLow();
}

TEST(Safety, CommandsRefusedOnGround) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testCommandsRefusedOnGround();
}

TEST(Safety, TakeoffRefusedLowBattery) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testTakeoffRefusedLowBattery();
}

TEST(Safety, TakeoffRefusedSensor) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testTakeoffRefusedSensor();
}

TEST(Safety, EmergencyLanding) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testEmergencyLanding();
}

TEST(Safety, CrashDetection) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testCrashDetection();
}

TEST(Sensors, RangefinderLost) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testRangefinderLost();
}

TEST(Sensors, NavcamLost) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testNavcamLost();
}

TEST(Sensors, RangeTiltCorrection) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testRangeTiltCorrection();
}

TEST(Simulation, PausedWorld) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testPausedWorld();
}

TEST(Safety, TakeoffAborted) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testTakeoffAborted();
}

TEST(Simulation, WorldResetInFlight) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testWorldResetInFlight();
}

TEST(Safety, CommandsDuringCalibration) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testCommandsDuringCalibration();
}

TEST(Navigation, GyroCalibration) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testGyroCalibration();
}

TEST(Navigation, GyroBiasInFlight) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testGyroBiasInFlight();
}

TEST(Route, FlyRoute) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testRoute();
}

TEST(Route, Validation) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testRouteValidation();
}

TEST(Navigation, NavSearchRecovery) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testNavSearchRecovery();
}

TEST(Navigation, SunHeading) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testSunHeading();
}

TEST(Navigation, HeadingFromGround) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testHeadingFromGround();
}

TEST(Performance, GroundValues) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testGroundValues();
}

TEST(Landing, WhileCruising) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testLandWhileCruising();
}

TEST(Route, Actions) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testRouteActions();
}

TEST(Performance, QuadcopterModel) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testQuadcopterModel();
}

TEST(Navigation, NavReturnFromSand) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testNavReturnFromSand();
}

TEST(Navigation, NavReturnThenSearch) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testNavReturnThenSearch();
}

TEST(Behaviors, LowBatteryReturnHome) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testLowBatteryReturnHome();
}

TEST(Behaviors, LowBatteryCritical) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testLowBatteryCritical();
}

TEST(Behaviors, NavLostLandAtOnce) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testNavLostLandAtOnce();
}

TEST(Navigation, NavSearchFlicker) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testNavSearchFlicker();
}

TEST(Navigation, NavSearchBudget) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testNavSearchBudget();
}

TEST(Navigation, DeadReckoning) {
    MissionTestKit::FlightCtrlTester tester;
    tester.testDeadReckoning();
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
