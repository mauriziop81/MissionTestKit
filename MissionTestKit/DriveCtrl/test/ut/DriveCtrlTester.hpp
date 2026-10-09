// ======================================================================
// \title  DriveCtrlTester.hpp
// \brief  hpp file for DriveCtrl component test harness implementation class
// ======================================================================

#ifndef MissionTestKit_DriveCtrlTester_HPP
#define MissionTestKit_DriveCtrlTester_HPP

#include "MissionTestKit/DriveCtrl/DriveCtrl.hpp"
#include "MissionTestKit/DriveCtrl/DriveCtrlGTestBase.hpp"

namespace MissionTestKit {

//! Tests of the drive software against a simple rover model in the tester (skid steering, slip, sensors
//! that can be degraded at will), so that each check is exercised in isolation
class DriveCtrlTester final : public DriveCtrlGTestBase {
  public:
    // Maximum size of histories storing events, telemetry, and port outputs
    static const FwSizeType MAX_HISTORY_SIZE = 20000;

    // Instance ID supplied to the component instance under test
    static const FwEnumStoreType TEST_INSTANCE_ID = 0;

    // Queue depth supplied to the component instance under test
    static const FwSizeType TEST_INSTANCE_QUEUE_DEPTH = 32;

    DriveCtrlTester();
    ~DriveCtrlTester();

  public:
    //! Drive to a point straight ahead: arrives within the tolerance and parks
    void testDriveToPoint();

    //! A point to the side: turn in place first, then drive
    void testTurnThenDrive();

    //! Turn in place to a heading
    void testTurnTo();

    //! A route of points driven one after the other; STOP and ROUTE_CLEAR
    void testRoute();

    //! An obstacle ahead stops the drive; backing up is allowed
    void testObstacleStop();

    //! The slip measured against the visual odometry: moderate, the drive goes on with the right
    //! position; too high, the drive stops
    void testSlip();

    //! Without visual odometry for too long while driving the rover stops
    void testNavigationLost();

    //! Too much tilt stops the drive
    void testTiltStop();

    //! Battery reserve: no drive below it, a drive in progress stops
    void testBatteryReserve();

    //! Gyro bias learned at rest, heading from the sun sensor and from the ground
    void testHeadingSources();

    //! A roll-over: the rover is lost, every drive is refused
    void testLost();

    //! The simulation reset: navigation back at the origin
    void testPowerOn();

    //! Invalid arguments, empty and full routes
    void testInvalidCommands();

  private:
    //! The rover model: wheels in, measurements out
    MissionTestKit::RoverState from_stepOut_handler(FwIndexType portNum,
                                         F32 wheelLeft,
                                         F32 wheelRight,
                                         F32 dt,
                                         const MissionTestKit::RoverStatus& status) override;

    void connectPorts();
    void initComponents();

    //! Run the scheduler for a number of seconds (1 Hz ticks)
    void run(U32 seconds);

    //! Run until the rover parks or stops (at most a number of seconds); true if it did
    bool runUntilStopped(U32 seconds);

    template <typename T>
    static auto last(const T* history) -> decltype(history->at(0).arg) {
        return history->at(static_cast<U32>(history->size() - 1)).arg;
    }

  private:
    DriveCtrl component;
    U32 m_seq;
    // The rover model
    F64 m_time;
    F32 m_x, m_y, m_yaw;
    F32 m_wheels[2];
    F32 m_slip;      //!< Slip of the wheels
    F32 m_pitch;     //!< Pitch [rad]
    F32 m_gyroBias;  //!< [rad/s]
    F32 m_battery;   //!< [%]
    F32 m_drain;     //!< Battery drawn per second of driving [%/s]
    bool m_crashed;
    bool m_voValid;
    bool m_sun;            //!< Sun sensor available (daylight)
    F32 m_rockX, m_rockY;  //!< A rock 0.5 m in radius (far away: none)
    U32 m_voSeq;
    F64 m_nextVo;
    F32 m_vo[3];
    F32 m_voLast[3];
    F32 m_maxSpeed;  //!< Highest wheel speed commanded [m/s]
};

}  // namespace MissionTestKit

#endif
