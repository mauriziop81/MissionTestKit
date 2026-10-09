// ======================================================================
// \title  AdcsCtrl.hpp
// \brief  hpp file for the attitude determination and control software of the CubeSat
// ======================================================================

#ifndef MissionTestKit_AdcsCtrl_HPP
#define MissionTestKit_AdcsCtrl_HPP

#include "MissionTestKit/AdcsCtrl/AdcsCtrlComponentAc.hpp"
#include "MissionTestKit/Space/SpaceMath.hpp"

namespace MissionTestKit {

class AdcsCtrl final : public AdcsCtrlComponentBase {
  public:
    //! Control loop iterations per scheduler tick (1 Hz tick -> 10 Hz control)
    static constexpr U32 CONTROL_STEPS_PER_TICK = 10;
    //! Control loop period [s]
    static constexpr F32 CONTROL_PERIOD = 0.1f;
    //! The detumbling is over after this long below DETUMBLE_DONE_RATE [s]
    static constexpr F32 DETUMBLE_CALM_TIME = 10.0f;
    //! Farther than this from its target the camera is turned first, alone; closer, the whole attitude [deg]
    static constexpr F32 CAMERA_FIRST_ANGLE = 10.0f;

    //! Attitude estimate (tests)
    struct Estimate {
        Space::Quat q;      //!< Attitude, body to inertial
        Space::Vec w;       //!< Body rate [rad/s]
        Space::Vec bias;    //!< Gyro bias [rad/s]
        bool valid;         //!< The attitude is known (a star tracker solution since the power-on)
        F64 pointingError;  //!< [deg]
    };

    explicit AdcsCtrl(const char* const compName);
    ~AdcsCtrl();

    //! Attitude estimate (tests)
    Estimate getEstimate() const;

    //! Current mode
    MissionTestKit::AdcsMode getMode() const;

  private:
    // Ports
    void schedIn_handler(FwIndexType portNum, U32 context) override;

    // Commands
    void SET_MODE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, const MissionTestKit::AdcsMode& mode) override;
    void POINT_TARGET_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 latitude, F32 longitude) override;
    void TAKE_IMAGE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
    void DUMP_MOMENTUM_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;

    //! One control step: torques out, measurements in, estimate, decide
    void controlStep();

    //! Attitude from the gyros and the star tracker, gyro bias
    void updateEstimates(F32 dt);

    //! Safety logic and the end of the detumbling
    void updateMode(F32 dt);

    //! Torques of the wheels and of the thrusters for the current mode
    void computeTorques(Space::Vec& wheel, Space::Vec& thruster);

    //! Target attitude of the pointing modes (camera +Z on its target, panels +X towards the Sun)
    bool targetAttitude(Space::Quat& q, Space::Vec& boresight);

    //! The mode can be entered now
    bool canEnter(MissionTestKit::AdcsMode mode) const;

    void setMode(MissionTestKit::AdcsMode mode);
    void safeMode(MissionTestKit::SafeReason reason, MissionTestKit::AdcsMode mode);

    //! The vehicle restarted: detumbling, attitude unknown
    void powerOn();

    //! Largest wheel momentum, share of the highest
    F64 wheelShare() const;

    MissionTestKit::SatStatus status() const;

    void writeTelemetry();

    MissionTestKit::AdcsMode m_mode;
    MissionTestKit::SatState m_state;  //!< Last measurements
    bool m_fresh;
    Space::Quat m_q;    //!< Estimated attitude
    Space::Vec m_w;     //!< Estimated rate
    Space::Vec m_bias;  //!< Estimated gyro bias
    bool m_attValid;
    F32 m_starLost;  //!< Pointing without star tracker for [s]
    F32 m_calm;      //!< Detumbling below the done rate for [s]
    bool m_dumping;
    bool m_targetSet;
    F32 m_targetLat, m_targetLon;
    bool m_targetVisible;
    Space::Quat m_qTargetPrev;  //!< Target attitude of the previous step (rate of the target frame)
    bool m_targetPrevValid;
    F64 m_pointingError;  //!< [deg]
    bool m_imaging;       //!< A picture is requested at the next step
    U32 m_images;
};

}  // namespace MissionTestKit

#endif
