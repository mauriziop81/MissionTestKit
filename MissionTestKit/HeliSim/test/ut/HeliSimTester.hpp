// ======================================================================
// \title  HeliSimTester.hpp
// \brief  hpp file for HeliSim component test harness implementation class
// ======================================================================

#ifndef MissionTestKit_HeliSimTester_HPP
#define MissionTestKit_HeliSimTester_HPP

#include "MissionTestKit/HeliSim/HeliSim.hpp"
#include "MissionTestKit/HeliSim/HeliSimGTestBase.hpp"

namespace MissionTestKit {

class HeliSimTester final : public HeliSimGTestBase {
  public:
    // ----------------------------------------------------------------------
    // Constants
    // ----------------------------------------------------------------------

    // Maximum size of histories storing events, telemetry, and port outputs
    static const FwSizeType MAX_HISTORY_SIZE = 20000;

    // Instance ID supplied to the component instance under test
    static const FwEnumStoreType TEST_INSTANCE_ID = 0;

    // Default vehicle mass and inertia, and the thrust needed to hover
    static constexpr F32 MASS = 1.8f;
    static constexpr F32 INERTIA_XY = 0.035f;
    static constexpr F32 HOVER_THRUST = MASS * HeliSim::MARS_GRAVITY;

    // Step used to drive the simulation, like the flight software
    static constexpr F32 STEP = 0.02f;

  public:
    // ----------------------------------------------------------------------
    // Construction and destruction
    // ----------------------------------------------------------------------

    //! Construct object HeliSimTester (calm air: no wind, no turbulence)
    HeliSimTester();

    //! Destroy object HeliSimTester
    ~HeliSimTester();

  public:
    // ----------------------------------------------------------------------
    // Tests: terrain
    // ----------------------------------------------------------------------

    //! Heights match the values computed by the Python twin (tools/terrain.py)
    void testTerrainGoldenValues();

    //! Same seed same terrain, flat pad, rocks away from the pad
    void testTerrainProperties();

    //! TERRAIN_SEED changes the terrain under the vehicle
    void testSeedParameter();

    //! Number and size of the generated rocks; rocks placed on command, kept by a new terrain, removed
    void testRocks();

    // ----------------------------------------------------------------------
    // Tests: atmosphere and rotors
    // ----------------------------------------------------------------------

    //! Ideal gas density and day/night temperature cycle
    void testAtmosphere();

    //! Hover rotor speed, thrust margin and power in the thin Mars air
    void testRotorModel();

    //! The rotor speed, hence the thrust, follows the command with a lag
    void testMotorLag();

    //! Gravity, gas and pressure define the world: Earth and the Moon instead of Mars
    void testOtherWorlds();

    //! Battery drain is the integral of the electrical power
    void testBatteryDrain();

    //! An empty battery stops the rotors
    void testBatteryDepleted();

    // ----------------------------------------------------------------------
    // Tests: vertical physics
    // ----------------------------------------------------------------------

    //! Without enough thrust the vehicle stays on the ground
    void testRestsOnGround();

    //! Thrust above hover lifts the vehicle off
    void testLiftoff();

    //! Falling from altitude without thrust destroys the vehicle
    void testFreeFallCrash();

    //! A slow descent ends with a safe touchdown
    void testGentleTouchdown();

    // ----------------------------------------------------------------------
    // Tests: attitude and horizontal physics
    // ----------------------------------------------------------------------

    //! Body torques rotate the vehicle, limited by the control authority
    void testAttitudeDynamics();

    //! Tilting the thrust accelerates the vehicle horizontally
    void testHorizontalFlight();

    //! Steady wind and turbulence push the vehicle through the rotor drag
    void testWind();

    //! A downdraft pushes the vehicle down
    void testWindGust();

    //! Close to the ground the rotors give more thrust
    void testGroundEffect();

    //! The lower rotor loses thrust in the wake of the upper one
    void testCoaxialRotors();

    //! Air flowing through the rotors tilts the vehicle back (blade flapping)
    void testFlapping();

    // ----------------------------------------------------------------------
    // Tests: terrain contact
    // ----------------------------------------------------------------------

    //! Flying low into a rock destroys the vehicle
    void testObstacleCollision();

    //! A vehicle placed on a steep slope tips over, on flat ground it does not
    void testTipOver();

    // ----------------------------------------------------------------------
    // Tests: sensors
    // ----------------------------------------------------------------------

    //! Measurements are delayed by SENSOR_DELAY
    void testSensorDelay();

    //! Rangefinder noise matches the configured standard deviation
    void testSensorNoise();

    //! Air data and sun sensors exist only on the vehicles that have them (AIR_DATA_SENSOR, SUN_SENSOR)
    void testVehicleSensors();

    //! Quadcopter (ROTOR_COUNT 4): thrust and torques from the four rotors through the motor mixer
    void testQuadcopter();

    //! Color camera: a picture each time the counter of the flight software grows
    void testColorCamera();

    //! A Martian day: solar charging by day, heaters at night, accelerated time (SIM_WAIT)
    void testMartianDay();

    //! An empty battery at dusk: the electronics freeze at night, the vehicle is lost
    void testNightWithoutEnergy();

    //! Gyros with bias (turn-on, temperature) and noise; accelerometers measure the specific force
    void testImu();

    //! The camera pictures give a visual odometry close to the true motion
    void testNavcamOdometry();

    //! Over featureless sand the visual odometry is lost
    void testFeaturelessGround();

    //! Without the rangefinder the odometry goes on, scaled by the zoom of the pictures
    void testNavcamWithoutRangefinder();

    //! Injected faults: noisy and missing data, then back to nominal
    void testSensorFaults();

    //! Dust in the air and rotor brownout blind the navigation camera
    void testDustAndBrownout();

    // ----------------------------------------------------------------------
    // Tests: simulation control
    // ----------------------------------------------------------------------

    //! Out of range simulation commands are rejected
    void testInvalidCommands();

    //! Pause freezes time and measurements, resume continues
    void testPauseResume();

    //! Reset puts the vehicle back on the pad
    void testReset();

    // ----------------------------------------------------------------------
    // Tests: flight recorder
    // ----------------------------------------------------------------------

    //! Activity is recorded at 20 Hz with the simulator events; a reset starts a new recording
    void testFlightRecording();

  private:
    // ----------------------------------------------------------------------
    // Helper functions
    // ----------------------------------------------------------------------

    //! Connect ports
    void connectPorts();

    //! Initialize components
    void initComponents();

    //! Apply a constant thrust and torques for a duration
    MissionTestKit::HeliState fly(F32 thrust, F32 duration, F32 torqueRoll = 0.0f, F32 torquePitch = 0.0f, F32 torqueYaw = 0.0f);

    //! Hold an attitude with a simple PD on the true attitude (test autopilot)
    MissionTestKit::HeliState flyAttitude(F32 thrust, F32 roll, F32 pitch, F32 duration);

    //! Climb at the given thrust until the given true altitude above the pad
    MissionTestKit::HeliState climbTo(F32 altitude, F32 thrust = 1.3f * HOVER_THRUST);

    //! Last value of a telemetry history
    template <typename T>
    static auto last(const T* history) -> decltype(history->at(0).arg) {
        return history->at(static_cast<U32>(history->size() - 1)).arg;
    }

  private:
    // ----------------------------------------------------------------------
    // Member variables
    // ----------------------------------------------------------------------

    //! The component under test
    HeliSim component;

    //! Command sequence number for parameter updates
    U32 m_seq;
};

}  // namespace MissionTestKit

#endif
