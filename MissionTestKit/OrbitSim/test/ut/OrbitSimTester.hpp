// ======================================================================
// \title  OrbitSimTester.hpp
// \brief  hpp file for OrbitSim component test harness implementation class
// ======================================================================

#ifndef MissionTestKit_OrbitSimTester_HPP
#define MissionTestKit_OrbitSimTester_HPP

#include "MissionTestKit/OrbitSim/OrbitSim.hpp"
#include "MissionTestKit/OrbitSim/OrbitSimGTestBase.hpp"

namespace MissionTestKit {

class OrbitSimTester final : public OrbitSimGTestBase {
  public:
    // Maximum size of histories storing events, telemetry, and port outputs
    static const FwSizeType MAX_HISTORY_SIZE = 50000;

    // Instance ID supplied to the component instance under test
    static const FwEnumStoreType TEST_INSTANCE_ID = 0;

    // Step used to drive the simulation, like the attitude software
    static constexpr F32 STEP = 0.1f;

    //! Construct the tester: the CubeSat at rest (no rotation at the start) unless a test changes it
    OrbitSimTester();
    ~OrbitSimTester();

  public:
    //! A circular orbit at 400 km: its period, its height, its speed
    void testCircularOrbit();

    //! The shadow of Mars: eclipse half an orbit later, no solar power in it
    void testEclipse();

    //! The wheels take the angular momentum of the body: the total is kept
    void testMomentumExchange();

    //! A wheel saturates; the thrusters change the momentum and use propellant until empty
    void testWheelsAndThrusters();

    //! Gyros, star tracker (exclusions, rate limit, fault), sun sensors (eclipse, fault)
    void testSensors();

    //! Pictures: on the surface when the camera looks at Mars, missed otherwise
    void testImages();

    //! Solar panels to the Sun charge the battery; an empty battery stops the wheels
    void testPower();

    //! Pause, reset, tumble and invalid commands
    void testSimulationControl();

  private:
    void connectPorts();
    void initComponents();

    //! Apply torques for a duration of real time
    MissionTestKit::SatState run(F32 duration,
                      const Space::Vec& wheel = Space::Vec{0.0, 0.0, 0.0},
                      const Space::Vec& thruster = Space::Vec{0.0, 0.0, 0.0},
                      bool imaging = false);

    template <typename T>
    static auto last(const T* history) -> decltype(history->at(0).arg) {
        return history->at(static_cast<U32>(history->size() - 1)).arg;
    }

  private:
    OrbitSim component;
    U32 m_seq;
};

}  // namespace MissionTestKit

#endif
