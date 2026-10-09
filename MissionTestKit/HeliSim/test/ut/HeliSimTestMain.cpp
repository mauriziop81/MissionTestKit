// ======================================================================
// \title  HeliSimTestMain.cpp
// \brief  cpp file for HeliSim component test main function
// ======================================================================

#include "HeliSimTester.hpp"

TEST(Terrain, GoldenValues) {
    MissionTestKit::HeliSimTester tester;
    tester.testTerrainGoldenValues();
}

TEST(Terrain, Properties) {
    MissionTestKit::HeliSimTester tester;
    tester.testTerrainProperties();
}

TEST(Terrain, SeedParameter) {
    MissionTestKit::HeliSimTester tester;
    tester.testSeedParameter();
}

TEST(Terrain, Rocks) {
    MissionTestKit::HeliSimTester tester;
    tester.testRocks();
}

TEST(Atmosphere, DensityAndTemperature) {
    MissionTestKit::HeliSimTester tester;
    tester.testAtmosphere();
}

TEST(Rotor, ThinAirModel) {
    MissionTestKit::HeliSimTester tester;
    tester.testRotorModel();
}

TEST(Rotor, MotorLag) {
    MissionTestKit::HeliSimTester tester;
    tester.testMotorLag();
}

TEST(Rotor, GroundEffect) {
    MissionTestKit::HeliSimTester tester;
    tester.testGroundEffect();
}

TEST(Rotor, CoaxialRotors) {
    MissionTestKit::HeliSimTester tester;
    tester.testCoaxialRotors();
}

TEST(Rotor, Flapping) {
    MissionTestKit::HeliSimTester tester;
    tester.testFlapping();
}

TEST(Sensors, Imu) {
    MissionTestKit::HeliSimTester tester;
    tester.testImu();
}

TEST(Sensors, NavcamOdometry) {
    MissionTestKit::HeliSimTester tester;
    tester.testNavcamOdometry();
}

TEST(Sensors, FeaturelessGround) {
    MissionTestKit::HeliSimTester tester;
    tester.testFeaturelessGround();
}

TEST(Sensors, NavcamWithoutRangefinder) {
    MissionTestKit::HeliSimTester tester;
    tester.testNavcamWithoutRangefinder();
}

TEST(Battery, Drain) {
    MissionTestKit::HeliSimTester tester;
    tester.testBatteryDrain();
}

TEST(Battery, Depleted) {
    MissionTestKit::HeliSimTester tester;
    tester.testBatteryDepleted();
}

TEST(Physics, RestsOnGround) {
    MissionTestKit::HeliSimTester tester;
    tester.testRestsOnGround();
}

TEST(Physics, Liftoff) {
    MissionTestKit::HeliSimTester tester;
    tester.testLiftoff();
}

TEST(Physics, FreeFallCrash) {
    MissionTestKit::HeliSimTester tester;
    tester.testFreeFallCrash();
}

TEST(Physics, GentleTouchdown) {
    MissionTestKit::HeliSimTester tester;
    tester.testGentleTouchdown();
}

TEST(Physics, AttitudeDynamics) {
    MissionTestKit::HeliSimTester tester;
    tester.testAttitudeDynamics();
}

TEST(Physics, HorizontalFlight) {
    MissionTestKit::HeliSimTester tester;
    tester.testHorizontalFlight();
}

TEST(Environment, Wind) {
    MissionTestKit::HeliSimTester tester;
    tester.testWind();
}

TEST(Environment, WindGust) {
    MissionTestKit::HeliSimTester tester;
    tester.testWindGust();
}

TEST(Contact, ObstacleCollision) {
    MissionTestKit::HeliSimTester tester;
    tester.testObstacleCollision();
}

TEST(Contact, TipOver) {
    MissionTestKit::HeliSimTester tester;
    tester.testTipOver();
}

TEST(Sensors, Delay) {
    MissionTestKit::HeliSimTester tester;
    tester.testSensorDelay();
}

TEST(Sensors, Noise) {
    MissionTestKit::HeliSimTester tester;
    tester.testSensorNoise();
}

TEST(Sensors, VehicleSensors) {
    MissionTestKit::HeliSimTester tester;
    tester.testVehicleSensors();
}

TEST(Sensors, ColorCamera) {
    MissionTestKit::HeliSimTester tester;
    tester.testColorCamera();
}

TEST(Energy, MartianDay) {
    MissionTestKit::HeliSimTester tester;
    tester.testMartianDay();
}

TEST(Energy, NightWithoutEnergy) {
    MissionTestKit::HeliSimTester tester;
    tester.testNightWithoutEnergy();
}

TEST(Physics, Quadcopter) {
    MissionTestKit::HeliSimTester tester;
    tester.testQuadcopter();
}

TEST(Sensors, Faults) {
    MissionTestKit::HeliSimTester tester;
    tester.testSensorFaults();
}

TEST(Sensors, DustAndBrownout) {
    MissionTestKit::HeliSimTester tester;
    tester.testDustAndBrownout();
}

TEST(Simulation, InvalidCommands) {
    MissionTestKit::HeliSimTester tester;
    tester.testInvalidCommands();
}

TEST(Simulation, PauseResume) {
    MissionTestKit::HeliSimTester tester;
    tester.testPauseResume();
}

TEST(Simulation, Reset) {
    MissionTestKit::HeliSimTester tester;
    tester.testReset();
}

TEST(Recorder, FlightRecording) {
    // The recorder is enabled by the environment before the component loads its parameters
    ASSERT_EQ(system("rm -rf /tmp/heli-ut-recordings && mkdir -p /tmp/heli-ut-recordings"), 0);
    setenv(MissionTestKit::HeliSim::RECORD_DIR_ENV, "/tmp/heli-ut-recordings", 1);
    {
        MissionTestKit::HeliSimTester tester;
        tester.testFlightRecording();
    }
    unsetenv(MissionTestKit::HeliSim::RECORD_DIR_ENV);
}

TEST(World, EarthAndMoon) {
    MissionTestKit::HeliSimTester tester;
    tester.testOtherWorlds();
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
