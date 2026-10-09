// ======================================================================
// \title  AdcsCtrlTester.hpp
// \brief  hpp file for AdcsCtrl component test harness implementation class
// ======================================================================

#ifndef MissionTestKit_AdcsCtrlTester_HPP
#define MissionTestKit_AdcsCtrlTester_HPP

#include "MissionTestKit/AdcsCtrl/AdcsCtrl.hpp"
#include "MissionTestKit/AdcsCtrl/AdcsCtrlGTestBase.hpp"
#include "MissionTestKit/OrbitSim/OrbitSim.hpp"

#include <Fw/Prm/PrmGetPortAc.hpp>

namespace MissionTestKit {

//! Tests of the attitude software in closed loop with the CubeSat simulator (its default parameters: 400 km
//! polar orbit, 4 deg/s out of the deployer). The tester can degrade the measurements on their way back:
//! star tracker lost, low battery, a false rate, a false wheel momentum, the clock of a new power-on
class AdcsCtrlTester final : public AdcsCtrlGTestBase {
  public:
    // Maximum size of histories storing events, telemetry, and port outputs
    static const FwSizeType MAX_HISTORY_SIZE = 20000;

    // Instance ID supplied to the component instance under test
    static const FwEnumStoreType TEST_INSTANCE_ID = 0;

    // Queue depth supplied to the component instance under test
    static const FwSizeType TEST_INSTANCE_QUEUE_DEPTH = 16;

    AdcsCtrlTester();
    ~AdcsCtrlTester();

  public:
    //! Out of the deployer: detumbling, then the panels to the Sun
    void testDetumbleThenSunSafe();

    //! The camera to the nadir: precise pointing with the star tracker, gyro bias estimated
    void testNadirPointing();

    //! The camera to a target on Mars, a picture; refused when not pointing or below the horizon
    void testTargetAndImage();

    //! Momentum dumps on command and by themselves, the attitude held
    void testMomentumDump();

    //! Low battery while pointing the camera: back to the Sun
    void testSafetyBattery();

    //! No star tracker for too long while pointing: back to the Sun
    void testSafetyStarTracker();

    //! A high rate: detumbling again
    void testSafetyRate();

    //! Modes refused, invalid targets
    void testRefusals();

    //! A new power-on of the CubeSat: detumbling, attitude unknown
    void testPowerOn();

  private:
    MissionTestKit::SatState from_stepOut_handler(FwIndexType portNum,
                                       const MissionTestKit::Vec3& wheelTorque,
                                       const MissionTestKit::Vec3& thrusterTorque,
                                       F32 dt,
                                       const MissionTestKit::SatStatus& status) override;

    void connectPorts();
    void initComponents();

    //! Run the scheduler for a number of seconds (1 Hz ticks)
    void run(U32 seconds);

    //! Run until the mode (at most a number of seconds); true if reached
    bool runUntil(MissionTestKit::AdcsMode mode, U32 seconds);

    //! Detumbled and sun pointing, the attitude known
    void toSunSafe();

    //! Then the camera to the nadir, settled
    void toNadir();

    template <typename T>
    static auto last(const T* history) -> decltype(history->at(0).arg) {
        return history->at(static_cast<U32>(history->size() - 1)).arg;
    }

  private:
    AdcsCtrl component;
    OrbitSim m_sim;
    //! Parameters of the simulator in the loop: none stored, it uses its defaults
    Fw::InputPrmGetPort m_simPrmGet;
    static Fw::ParamValid simParam(Fw::PassiveComponentBase* comp,
                                   FwIndexType port,
                                   FwPrmIdType id,
                                   Fw::ParamBuffer& val);
    U32 m_seq;
    // Measurements degraded by the tester
    bool m_starOff;
    F32 m_battery;            //!< Battery read by the software (negative: the true one)
    Space::Vec m_gyroOffset;  //!< Added to the gyros [rad/s]
    F64 m_momentum;           //!< Wheel momentum read on X (negative: the true one) [N m s]
    F64 m_timeShift;          //!< Added to the clock of the measurements [s]
};

}  // namespace MissionTestKit

#endif
