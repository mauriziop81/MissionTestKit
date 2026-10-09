// ======================================================================
// \title  DriveCtrl.hpp
// \brief  hpp file for the Mars rover drive software
// ======================================================================

#ifndef MissionTestKit_DriveCtrl_HPP
#define MissionTestKit_DriveCtrl_HPP

#include "MissionTestKit/DriveCtrl/DriveCtrlComponentAc.hpp"

namespace MissionTestKit {

class DriveCtrl final : public DriveCtrlComponentBase {
  public:
    //! Control loop iterations per scheduler tick (1 Hz tick -> 10 Hz control)
    static constexpr U32 CONTROL_STEPS_PER_TICK = 10;
    //! Control loop period [s]
    static constexpr F32 CONTROL_PERIOD = 0.1f;
    //! Points of a route
    static constexpr U32 MAX_ROUTE_POINTS = 32;
    //! Low-pass filter of the tilt read from the accelerometers (share of the new value per step)
    static constexpr F32 TILT_FILTER = 0.3f;
    //! Shortest wheel travel over which the slip is measured [m]
    static constexpr F32 SLIP_MIN_TRAVEL = 0.05f;

    //! Navigation estimate (tests)
    struct Estimate {
        F32 x;      //!< East [m]
        F32 y;      //!< North [m]
        F32 yaw;    //!< Heading [rad]
        F32 roll;   //!< Roll [rad]
        F32 pitch;  //!< Pitch, nose up positive [rad]
        F32 slip;   //!< Slip of the wheels
        F32 bias;   //!< Gyro bias [rad/s]
    };

    explicit DriveCtrl(const char* const compName);
    ~DriveCtrl();

    //! Navigation estimate (tests)
    Estimate getEstimate() const;

    //! Current drive mode
    MissionTestKit::DriveMode getMode() const;

  private:
    // Ports
    void schedIn_handler(FwIndexType portNum, U32 context) override;

    // Commands
    void DRIVE_TO_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 x, F32 y) override;
    void TURN_TO_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 heading) override;
    void BACK_UP_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 distance) override;
    void STOP_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
    void ROUTE_ADD_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 x, F32 y) override;
    void ROUTE_CLEAR_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
    void ROUTE_START_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
    void SET_HEADING_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 heading) override;

    //! One control step: wheel speeds out, measurements in, estimate, decide
    void controlStep();

    //! Navigation: odometry, gyro, visual odometry, sun sensor, tilt
    void updateEstimates(F32 dt);

    //! Mode logic: turning, driving, the safety checks
    void updateMode(F32 dt);

    //! Wheel speeds for the current mode
    void wheelSpeeds(F32& left, F32& right);

    //! Start driving to a point (turning first if needed)
    void startDrive(F32 x, F32 y);

    //! A drive command can start: not lost, battery above the reserve (otherwise refuses it)
    bool canMove(FwOpcodeType opCode, U32 cmdSeq);

    //! Park where the rover is
    void park();

    //! Stop for a hazard
    void hazardStop(MissionTestKit::HazardKind kind, F32 value);

    //! A drive reached its target: next route point or park
    void targetReached();

    //! The vehicle restarted: navigation back at the origin
    void powerOn();

    //! State sent to the simulator with each step (flight recorder)
    MissionTestKit::RoverStatus status() const;

    void writeTelemetry();

    struct RoutePoint {
        F32 x;
        F32 y;
    };

    MissionTestKit::DriveMode m_mode;
    MissionTestKit::RoverState m_state;  //!< Last measurements
    bool m_fresh;             //!< The last step returned new measurements
    // Navigation
    F32 m_x, m_y, m_yaw;
    F32 m_roll, m_pitch;
    F32 m_bias;
    F32 m_slip;
    F32 m_wheel[2];  //!< Wheel odometry at the previous step [m]
    F32 m_odometer;
    bool m_voRef;  //!< A valid visual odometry solution to measure the next one against
    U32 m_voSeq;
    F32 m_vo[3];        //!< Visual odometry solution of the reference
    F32 m_voAnchor[3];  //!< Estimate at the reference
    F32 m_voWheels;     //!< Wheel travel since the reference [m]
    F32 m_voLostTime;   //!< Driving without visual odometry for [s]
    F32 m_stillTime;    //!< Parked with the wheels idle for [s]
    // Guidance
    F32 m_targetX, m_targetY;
    F32 m_targetYaw;
    bool m_driveAfterTurn;  //!< The turn in place is part of a drive
    bool m_backing;         //!< Backing up
    F32 m_backDistance;     //!< Distance still to back up [m]
    F32 m_wheelCmd[2];      //!< Last wheel speeds [m/s]
    MissionTestKit::HazardKind m_lastHazard;
    U32 m_driveCount;
    // Route
    RoutePoint m_route[MAX_ROUTE_POINTS];
    U32 m_routeLength;
    U32 m_routeIndex;  //!< Point being driven to (from 1; 0: no route in progress)
};

}  // namespace MissionTestKit

#endif
