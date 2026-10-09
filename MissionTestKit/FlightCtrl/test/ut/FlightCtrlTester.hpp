// ======================================================================
// \title  FlightCtrlTester.hpp
// \brief  hpp file for FlightCtrl component test harness implementation class
// ======================================================================

#ifndef MissionTestKit_FlightCtrlTester_HPP
#define MissionTestKit_FlightCtrlTester_HPP

#include "MissionTestKit/FlightCtrl/FlightCtrl.hpp"
#include "MissionTestKit/FlightCtrl/FlightCtrlGTestBase.hpp"

namespace MissionTestKit {

//! Test harness for the flight software. The tester plays the role of the
//! vehicle: an ideal rigid body (no drag, no lag) over a configurable ground
//! profile, with ideal sensors (gyros, accelerometers, rangefinder, visual
//! odometry at 10 Hz) unless the test degrades them (e.g. gyro biases); battery,
//! disturbances and crash state are under full control of the tests.
class FlightCtrlTester final : public FlightCtrlGTestBase {
  public:
    // ----------------------------------------------------------------------
    // Constants
    // ----------------------------------------------------------------------

    // Maximum size of histories storing events, telemetry, and port outputs
    static const FwSizeType MAX_HISTORY_SIZE = 50000;

    // Instance ID supplied to the component instance under test
    static const FwEnumStoreType TEST_INSTANCE_ID = 0;

    // Queue depth supplied to the component instance under test
    static const FwSizeType TEST_INSTANCE_QUEUE_DEPTH = 10;

    // Mass and inertia of the fake vehicle
    static constexpr F32 MASS = 1.8f;
    static constexpr F32 INERTIA_XY = 0.035f;
    static constexpr F32 INERTIA_Z = 0.045f;
    static constexpr F32 INFLOW_DAMPING = 0.2f;

    // Defaults of the flight software parameters checked by the tests (FlightCtrl.fpp)
    static constexpr F32 ALTITUDE_TOLERANCE = 0.15f;  //!< ALTITUDE_TOLERANCE [m]
    static constexpr F32 POSITION_TOLERANCE = 0.3f;   //!< POSITION_TOLERANCE [m]
    static constexpr F32 MAX_TILT = 0.5f;             //!< MAX_TILT [rad]

  public:
    // ----------------------------------------------------------------------
    // Construction and destruction
    // ----------------------------------------------------------------------

    //! Construct object FlightCtrlTester
    FlightCtrlTester();

    //! Destroy object FlightCtrlTester
    ~FlightCtrlTester();

  public:
    // ----------------------------------------------------------------------
    // Tests: vertical flight
    // ----------------------------------------------------------------------

    //! Takeoff climbs to the target and hovers without overshoot
    void testTakeoffAndHover();

    //! A new target height is reached while flying
    void testGotoAltitude();

    //! Landing ends with a slow touchdown and counts the flight
    void testGentleLanding();

    // ----------------------------------------------------------------------
    // Tests: horizontal flight and attitude
    // ----------------------------------------------------------------------

    //! The vehicle flies to a waypoint keeping its height and stops there
    void testGotoPosition();

    //! The vehicle tilts towards the waypoint within the tilt limit and keeps its heading
    void testAttitudeControl();

    //! A steady horizontal disturbance is compensated by the integral term
    void testWindCompensation();

    //! Over a hill the vehicle climbs to keep its height above the terrain
    void testTerrainFollowing();

    //! RETURN_HOME flies back to the takeoff point and lands there
    void testReturnHome();

    // ----------------------------------------------------------------------
    // Tests: safety
    // ----------------------------------------------------------------------

    //! Heights outside the envelope are rejected
    void testAltitudeLimit();

    //! The height limit follows the MAX_ALTITUDE parameter
    void testMaxAltitudeParameter();

    //! Waypoints outside the geofence are rejected
    void testGeofence();

    //! Horizontal flight is refused below the minimum cruise height
    void testCruiseTooLow();

    //! Flight commands are refused on the ground
    void testCommandsRefusedOnGround();

    //! Takeoff is refused with a low battery
    void testTakeoffRefusedLowBattery();

    //! Takeoff is refused when a navigation sensor has no data
    void testTakeoffRefusedSensor();

    //! Low battery in flight triggers an autonomous landing on the spot
    void testEmergencyLanding();

    //! Vehicle loss is detected and recovery is reported
    void testCrashDetection();

    // ----------------------------------------------------------------------
    // Tests: sensors and simulation control
    // ----------------------------------------------------------------------

    //! Rangefinder lost in flight: emergency landing at low speed
    void testRangefinderLost();

    //! Camera dropouts are tolerated near the ground and fatal higher up
    void testNavcamLost();

    //! The rangefinder slant range is corrected for the vehicle tilt
    void testRangeTiltCorrection();

    //! A frozen world (repeated samples) freezes the decisions of the flight software
    void testPausedWorld();

    //! Rotors unable to lift the vehicle (no air): the takeoff is aborted
    void testTakeoffAborted();

    //! The world is reset while flying: the flight software is back on the pad, rotors idle
    void testWorldResetInFlight();

    //! Before the liftoff only TAKEOFF targets and LAND (cancel) are accepted
    void testCommandsDuringCalibration();

    // ----------------------------------------------------------------------
    // Tests: navigation filter
    // ----------------------------------------------------------------------

    //! Gyro biases are calibrated on the ground and the vehicle hovers level
    void testGyroCalibration();

    //! A gyro bias appearing in flight is estimated through the visual odometry
    void testGyroBiasInFlight();

    //! Without the camera the horizontal estimate drifts but the vehicle lands safely
    void testDeadReckoning();

    // ----------------------------------------------------------------------
    // Tests: routes
    // ----------------------------------------------------------------------

    //! A route of several points, each at its own height, is flown to the end
    void testRoute();

    //! Route points are validated; start conditions, capacity, clearing a route in progress
    void testRouteValidation();

    //! Camera lost on a route: search, features found again, route resumed
    void testNavSearchRecovery();
    //! On the ground the sun sensor aligns the heading
    void testSunHeading();

    //! Without a sun sensor the heading is given from the ground (SET_HEADING), on the ground only
    void testHeadingFromGround();

    //! AUTO_ADAPT 0: the gravity and air density loaded from the ground are used, a mismatch is reported
    void testGroundValues();

    //! Actions at the route points: hold, a full turn, a picture, land
    void testRouteActions();

    //! LAND at cruise speed: stop ahead first, then come down (no flying back, no sideways touchdown)
    void testLandWhileCruising();

    //! ROTOR_COUNT 4: the performance model of a quadcopter (four rotors, no coaxial loss)
    void testQuadcopterModel();

    //! NAV_LOST_ACTION 1: camera lost over a sand field, the vehicle flies back to where it saw the ground
    void testNavReturnFromSand();

    //! NAV_LOST_ACTION 1: still no features back at that point, the search follows
    void testNavReturnThenSearch();

    //! Behavior LOW_BATTERY_ACTION 1: below the reserve the vehicle flies home and lands there
    void testLowBatteryReturnHome();

    //! The same rule below BATTERY_CRITICAL: it lands where it is; LOW_BATTERY_ACTION 0 lands there too
    void testLowBatteryCritical();

    //! Behavior NAV_LOST_ACTION 2: camera lost, landing at once (no search)
    void testNavLostLandAtOnce();
    //! The camera comes and goes: the search does not end on single good frames
    void testNavSearchFlicker();
    //! A new search soon after the last one goes on with the time left
    void testNavSearchBudget();

  private:
    // ----------------------------------------------------------------------
    // Handlers for typed from ports
    // ----------------------------------------------------------------------

    //! Fake vehicle: integrates the commanded thrust and torques
    MissionTestKit::HeliState from_stepOut_handler(FwIndexType portNum,          //!< The port number
                                        F32 thrust,                   //!< Commanded rotor thrust [N]
                                        F32 torqueRoll,               //!< Commanded roll torque [N m]
                                        F32 torquePitch,              //!< Commanded pitch torque [N m]
                                        F32 torqueYaw,                //!< Commanded yaw torque [N m]
                                        F32 dt,                       //!< Time step [s]
                                        const MissionTestKit::FswStatus& status  //!< Flight software state
                                        ) override;

    // ----------------------------------------------------------------------
    // Helper functions
    // ----------------------------------------------------------------------

    //! Connect ports
    void connectPorts();

    //! Initialize components
    void initComponents();

    //! Ground height of the fake world [m]
    F32 groundAt(F32 x) const;

    //! Run the scheduler for a number of 1 s ticks
    void runTicks(U32 ticks);

    //! Run the scheduler until a new AltitudeReached event; returns elapsed ticks
    U32 runUntilHovering(U32 maxTicks);

    //! Run the scheduler until a new WaypointReached event; returns elapsed ticks
    U32 runUntilWaypoint(U32 maxTicks);

    //! Run the scheduler until the vehicle has landed; returns elapsed ticks
    U32 runUntilLanded(U32 maxTicks);

    //! Send a TAKEOFF command and run one tick to dispatch it
    void takeoff(F32 altitude, U32 cmdSeq);

    //! Take off and wait until hovering at the given height
    void takeoffAndHover(F32 altitude);

    //! Last value of the Mode telemetry channel
    FlightMode::T lastMode() const;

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
    FlightCtrl component;

    // Fake vehicle state
    F64 m_time;
    F32 m_x;
    F32 m_y;
    F32 m_z;
    F32 m_vx;
    F32 m_vy;
    F32 m_vz;
    F32 m_roll;
    F32 m_pitch;
    F32 m_yaw;
    F32 m_p;
    F32 m_q;
    F32 m_r;
    F32 m_battery;
    bool m_onGround;
    bool m_crashed;
    // Test controls
    bool m_paused;            //!< Freeze the fake world
    bool m_rangeValid;        //!< Rangefinder data valid
    bool m_navValid;          //!< Visual odometry data valid
    bool m_sunValid;          //!< Sun sensor heading available (on the ground)
    bool m_airData;           //!< The vehicle has air data sensors
    F32 m_sandX;              //!< The camera sees no features east of this position (a sand field) [m]
    F32 m_disturbX;           //!< Constant east disturbance acceleration [m/s^2]
    bool m_hill;              //!< Enables a 4 m hill between x = 10 m and x = 20 m
    F32 m_thrustScale;        //!< Thrust actually produced per commanded thrust (0: no air)
    F32 m_gyroBias[3];        //!< Bias added to the gyros [rad/s]
    U32 m_navSeq;             //!< Visual odometry solutions produced
    U32 m_steps;              //!< Steps since the start (the visual odometry runs every 5 steps)
    MissionTestKit::FswStatus m_status;  //!< Last flight software state received
    // Recorded quantities
    F32 m_maxAltitude;
    F32 m_minAgl;
    F32 m_maxTilt;
    F32 m_maxHeadingError;
    F32 m_touchdownSpeed;
    F32 m_lastThrust;
    MissionTestKit::HeliState m_lastState;
};

}  // namespace MissionTestKit

#endif
