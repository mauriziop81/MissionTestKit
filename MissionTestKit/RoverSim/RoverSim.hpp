// ======================================================================
// \title  RoverSim.hpp
// \brief  hpp file for the simulated Mars rover
// ======================================================================

#ifndef MissionTestKit_RoverSim_HPP
#define MissionTestKit_RoverSim_HPP

#include "MissionTestKit/RoverSim/RoverSimComponentAc.hpp"
#include "MissionTestKit/Terrain/Terrain.hpp"

#include <Os/File.hpp>

namespace MissionTestKit {

class RoverSim final : public RoverSimComponentBase {
  public:
    //! Internal integration step [s]
    static constexpr F32 INTEGRATION_STEP = 0.05f;
    //! Longest step accepted on the port [s] (the drive software steps 0.1 s)
    static constexpr F32 MAX_STEP = 1.0f;
    //! Sampling period of the flight recorder [s]
    static constexpr F64 RECORD_PERIOD = 0.2;
    //! The rover cannot go beyond this distance from the origin [m] (extent of the terrain map)
    static constexpr F32 MAP_LIMIT = 100.0f;
    //! Hazard range reported when nothing is ahead [m]
    static constexpr F32 NO_HAZARD = 99.0f;
    //! Limits of the rocks placed with SIM_PLACE_ROCK [m]
    static constexpr F32 MIN_ROCK_RADIUS = 0.3f;
    static constexpr F32 MAX_ROCK_RADIUS = 10.0f;
    static constexpr F32 MIN_ROCK_HEIGHT = 0.1f;
    static constexpr F32 MAX_ROCK_HEIGHT = 8.0f;
    //! Directory of the flight recordings (environment variable shared with the helicopter simulator)
    static constexpr const char* RECORD_DIR_ENV = "FLIGHTTESTKIT_RECORD_DIR";

    //! True state of the rover (tests)
    struct Truth {
        F64 time;      //!< Simulation time [s]
        F32 x;         //!< East [m]
        F32 y;         //!< North [m]
        F32 z;         //!< Height of the ground under the rover [m]
        F32 yaw;       //!< Heading, counterclockwise from east [rad]
        F32 roll;      //!< Roll, right side up positive [rad]
        F32 pitch;     //!< Pitch, nose up positive [rad]
        F32 speed;     //!< Speed over the ground [m/s] (signed: forward positive)
        F32 slip;      //!< Slip of the wheels
        bool onSand;   //!< On sand
        bool blocked;  //!< Blocked by a rock
        bool crashed;  //!< Rolled over
        F32 battery;   //!< Battery [%]
    };

    explicit RoverSim(const char* const compName);
    ~RoverSim();

    //! True state (tests)
    Truth getTruth() const;

    //! Terrain of the simulation (read only)
    const Terrain& getTerrain() const;

    //! Path of the current recording ("" if none)
    const char* getRecordingPath() const;

  private:
    // Ports
    MissionTestKit::RoverState step_handler(FwIndexType portNum,
                                 F32 wheelLeft,
                                 F32 wheelRight,
                                 F32 dt,
                                 const MissionTestKit::RoverStatus& status) override;

    // Commands
    void SIM_RESET_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
    void SIM_PAUSE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
    void SIM_RESUME_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
    void SIM_SET_BATTERY_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 level) override;
    void SIM_SENSOR_FAULT_cmdHandler(FwOpcodeType opCode,
                                     U32 cmdSeq,
                                     const MissionTestKit::RoverSensor& sensor,
                                     bool failed) override;
    void SIM_PLACE_ROCK_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 x, F32 y, F32 radius, F32 height) override;
    void SIM_CLEAR_ROCKS_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;

    // Parameters
    void parametersLoaded() override;
    void parameterUpdated(FwPrmIdType id) override;

    //! Back at the origin, battery full, a new power-on (time back to zero)
    void resetState();

    //! Terrain from the parameters (seed, sand, rocks)
    void regenerateTerrain();

    //! One integration step under the commanded wheel speeds
    void integrate(F32 wheelLeft, F32 wheelRight, F32 h);

    //! Attitude of the rover on the terrain at its position and heading
    void settleOnTerrain();

    //! Height of the rock under a point higher than the ground clearance (0: none)
    F32 blockingRock(F32 x, F32 y) const;

    //! Distance to the nearest hazard ahead within the field of the hazard cameras [m]
    F32 hazardAhead() const;

    //! The rover is on sand (smooth ground)
    bool onSand() const;

    //! Local solar time [h]
    F32 solarHour();

    //! Sensor measurements of the current state
    MissionTestKit::RoverState measure();

    //! Telemetry
    void writeTelemetry();
    void writeTerrainTelemetry();

    // Noise
    F32 uniform();
    F32 gaussian();

    // Flight recorder
    bool openRecording();
    void restartRecording();
    void recordFrame();
    void recordEvent(const char* name, const char* severity, const char* text);
    template <typename Line>
    void recordWrite(const Line& line);

    Terrain m_terrain;
    U32 m_rng;                   //!< Noise generator state (xorshift32)
    bool m_terrainChanged;       //!< A terrain parameter changed: new terrain at the next step
    F64 m_time;                  //!< Simulation time [s]
    bool m_paused;               //!< World frozen
    F32 m_x, m_y, m_z;           //!< Position [m]
    F32 m_yaw, m_roll, m_pitch;  //!< Attitude [rad]
    F32 m_speed;                 //!< Speed over the ground [m/s]
    F32 m_turnRate;              //!< Turn rate [rad/s]
    F32 m_slip;                  //!< Slip of the wheels
    bool m_blocked;              //!< Blocked by a rock
    bool m_blockedSent;          //!< Blocked event sent for this block
    bool m_crashed;              //!< Rolled over
    F32 m_battery;               //!< Battery [%]
    F32 m_power;                 //!< Electrical power [W]
    F32 m_wheel[2];              //!< Odometry of the left and right wheels [m]
    F32 m_gyroBias;              //!< Gyro bias of this power-on [rad/s]
    bool m_voFailed;             //!< Visual odometry failed (fault)
    bool m_hazcamFailed;         //!< Hazard cameras failed (fault)
    F64 m_nextVo;                //!< Time of the next visual odometry solution [s]
    U32 m_voSeq;                 //!< Visual odometry solution counter
    bool m_voValid;              //!< Last solution valid
    F32 m_vo[3];                 //!< Visual odometry pose: east, north, heading (drifts)
    F32 m_voLast[3];             //!< True pose at the last solution
    MissionTestKit::RoverState m_measured;  //!< Last measurements
    MissionTestKit::RoverStatus m_status;   //!< Last drive software state (recorder)
    // Flight recorder
    Os::File m_recordFile;
    char m_recordPath[256];
    bool m_recordFailed;
    U32 m_recordCount;
    F64 m_nextRecord;
    F64 m_lastMotion;  //!< Last time the rover moved (the recording stops a while after)
};

}  // namespace MissionTestKit

#endif
