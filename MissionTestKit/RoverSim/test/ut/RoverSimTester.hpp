// ======================================================================
// \title  RoverSimTester.hpp
// \brief  hpp file for RoverSim component test harness implementation class
// ======================================================================

#ifndef MissionTestKit_RoverSimTester_HPP
#define MissionTestKit_RoverSimTester_HPP

#include "MissionTestKit/RoverSim/RoverSim.hpp"
#include "MissionTestKit/RoverSim/RoverSimGTestBase.hpp"

namespace MissionTestKit {

class RoverSimTester final : public RoverSimGTestBase {
  public:
    // Maximum size of histories storing events, telemetry, and port outputs
    static const FwSizeType MAX_HISTORY_SIZE = 20000;

    // Instance ID supplied to the component instance under test
    static const FwEnumStoreType TEST_INSTANCE_ID = 0;

    // Step used to drive the simulation, like the drive software
    static constexpr F32 STEP = 0.1f;

    //! Construct object RoverSimTester
    RoverSimTester();

    //! Destroy object RoverSimTester
    ~RoverSimTester();

  public:
    //! Both wheels forward: straight drive, a little slip on firm ground, odometry and visual odometry agree
    void testDriveStraight();

    //! Wheels in opposite directions: turn in place, measured by the gyro
    void testTurnInPlace();

    //! On sand the wheels slip, the odometry over-reports and the visual odometry is lost
    void testSandSlip();

    //! A rock higher than the ground clearance is seen by the hazard cameras and blocks the rover
    void testRockBlocks();

    //! A low rock is climbed; beyond the tilt limit the rover rolls over and stops
    void testRollover();

    //! Battery drawn by the drive, recharged by the RTG at rest; empty: the wheels stop
    void testEnergy();

    //! The sun sensor gives the heading at rest in daylight only
    void testSunSensor();

    //! Faults of the visual odometry and of the hazard cameras
    void testSensorFaults();

    //! Pause, reset and invalid commands
    void testSimulationControl();

    //! A drive is recorded in the format of the flight recordings
    void testRecording();

  private:
    //! Connect ports
    void connectPorts();

    //! Initialize components
    void initComponents();

    //! Command the wheels for a duration
    MissionTestKit::RoverState drive(F32 left, F32 right, F32 duration);

    //! Last value of a telemetry history
    template <typename T>
    static auto last(const T* history) -> decltype(history->at(0).arg) {
        return history->at(static_cast<U32>(history->size() - 1)).arg;
    }

  private:
    //! The component under test
    RoverSim component;

    //! Command sequence number for parameter updates
    U32 m_seq;
};

}  // namespace MissionTestKit

#endif
