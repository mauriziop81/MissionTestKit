// ======================================================================
// \title  OrbitSim.hpp
// \brief  hpp file for the simulated CubeSat in orbit around Mars
// ======================================================================

#ifndef MissionTestKit_OrbitSim_HPP
#define MissionTestKit_OrbitSim_HPP

#include "MissionTestKit/OrbitSim/OrbitSimComponentAc.hpp"
#include "MissionTestKit/Space/SpaceMath.hpp"

namespace MissionTestKit {

class OrbitSim final : public OrbitSimComponentBase {
  public:
    //! Attitude integration step [s]
    static constexpr F64 ATTITUDE_STEP = 0.02;
    //! Longest step accepted on the port [s] (the attitude software steps 0.1 s)
    static constexpr F64 MAX_STEP = 1.0;
    //! Longest orbit integration step [s]
    static constexpr F64 ORBIT_STEP = 10.0;
    //! Direction of the Sun in the inertial frame
    static constexpr F64 SUN_X = 1.0;
    //! Margin around Mars seen by the star tracker: no solution with Mars this close to its field [deg]
    static constexpr F64 STAR_MARS_MARGIN = 10.0;

    //! True state (tests)
    struct Truth {
        F64 time;        //!< Orbit time [s]
        Space::Vec r;    //!< Inertial position [m]
        Space::Vec v;    //!< Inertial velocity [m/s]
        Space::Quat q;   //!< Attitude, body to inertial
        Space::Vec w;    //!< Body rate [rad/s]
        Space::Vec h;    //!< Wheel momentum [N m s]
        F32 battery;     //!< [%]
        F32 propellant;  //!< [%]
        bool eclipse;    //!< In the shadow of Mars
        F64 offNadir;    //!< Camera from the nadir [deg]
        F64 sunAngle;    //!< Solar panels from the Sun [deg]
        U32 images;      //!< Pictures taken
    };

    explicit OrbitSim(const char* const compName);
    ~OrbitSim();

    //! True state (tests)
    Truth getTruth() const;

  private:
    // Ports
    MissionTestKit::SatState step_handler(FwIndexType portNum,
                               const MissionTestKit::Vec3& wheelTorque,
                               const MissionTestKit::Vec3& thrusterTorque,
                               F32 dt,
                               const MissionTestKit::SatStatus& status) override;

    // Commands
    void SIM_RESET_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
    void SIM_PAUSE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
    void SIM_RESUME_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
    void SIM_SET_BATTERY_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 level) override;
    void SIM_SENSOR_FAULT_cmdHandler(FwOpcodeType opCode,
                                     U32 cmdSeq,
                                     const MissionTestKit::SatSensor& sensor,
                                     bool failed) override;
    void SIM_TUMBLE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 rate) override;

    // Parameters
    void parametersLoaded() override;

    //! Start of the orbit, the rotation of the deployment, batteries and propellant full
    void resetState();

    //! The orbit over dt seconds of orbit time (RK4, J2)
    void propagateOrbit(F64 dt);

    //! The attitude, the wheels and the energy over one step of real time
    void integrateAttitude(const Space::Vec& wheelCmd, const Space::Vec& thrusterCmd, F64 h);

    //! A picture: where the camera looks
    void takeImage();

    //! Sensor measurements of the current state
    MissionTestKit::SatState measure();

    //! Angles of the camera from the nadir and of the panels from the Sun [deg]
    F64 offNadir() const;
    F64 sunAngle() const;

    void writeTelemetry();

    // Noise (xorshift32)
    F64 uniform();
    F64 gaussian();
    Space::Vec gaussianVec(F64 sigma);

    U32 m_rng;
    F64 m_time;
    bool m_paused;
    Space::Vec m_r, m_v;
    Space::Quat m_q;
    Space::Vec m_w;
    Space::Vec m_h;
    Space::Vec m_bias;  //!< Gyro bias of this power-on [rad/s]
    F32 m_battery;
    F32 m_propellant;
    F32 m_power;
    F32 m_solar;
    bool m_eclipse;
    bool m_starFailed;
    bool m_sunFailed;
    bool m_imaging;  //!< The camera request of the previous step (pictures on its rising edge)
    U32 m_images;
    bool m_saturated[3];  //!< Saturation event sent for each wheel
    bool m_propellantEmptySent;
    bool m_batteryEmptySent;
    MissionTestKit::SatState m_measured;
};

}  // namespace MissionTestKit

#endif
