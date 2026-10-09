// ======================================================================
// \title  HeliSim.hpp
// \brief  hpp file for the simulated helicopter world
// ======================================================================

#ifndef MissionTestKit_HeliSim_HPP
#define MissionTestKit_HeliSim_HPP

#include "MissionTestKit/HeliSim/HeliSimComponentAc.hpp"
#include "MissionTestKit/Terrain/Terrain.hpp"
#include "MissionTestKit/Vision/NavCamera.hpp"

#include <Os/File.hpp>

namespace MissionTestKit {

class HeliSim final : public HeliSimComponentBase {
  public:
    //! Mars surface gravity [m/s^2] (default of the GRAVITY parameter)
    static constexpr F32 MARS_GRAVITY = 3.721f;
    //! Specific gas constant of the Mars atmosphere (CO2) [J/(kg K)] (default of GAS_CONSTANT)
    static constexpr F32 GAS_CONSTANT_CO2 = 188.9f;
    //! Sine of the lowest sun elevation at which the sun sensor gives a heading (5 deg)
    static constexpr F32 SUN_SENSOR_MIN_ELEVATION = 0.0872f;
    //! Internal integration step [s]
    static constexpr F32 INTEGRATION_STEP = 0.005f;
    //! Time step of SIM_WAIT (slow processes of the day only) [s]
    static constexpr F32 WAIT_STEP = 10.0f;
    //! Longest step accepted on the port [s] (the flight software steps 0.02 s)
    static constexpr F32 MAX_STEP = 1.0f;
    //! At most this many steps in a SIM_WAIT (48 hours of a day 100 times as long as the Moon's, in WAIT_STEP)
    static constexpr U32 MAX_WAIT_STEPS = 1000000;
    //! At most this many color camera pictures in one step
    static constexpr U32 MAX_PHOTOS_PER_STEP = 8;
    //! The vehicle cannot be moved beyond this distance from the pad [m] (extent of the generated terrain map)
    static constexpr F32 MAP_LIMIT = 100.0f;
    //! Limits of the rocks placed with SIM_PLACE_ROCK [m]
    static constexpr F32 MIN_ROCK_RADIUS = 0.3f;
    static constexpr F32 MAX_ROCK_RADIUS = 10.0f;
    static constexpr F32 MIN_ROCK_HEIGHT = 0.1f;
    static constexpr F32 MAX_ROCK_HEIGHT = 8.0f;
    //! A placed rock must leave this much room around the vehicle [m]
    static constexpr F32 ROCK_VEHICLE_CLEARANCE = 1.0f;
    //! Number of past true states kept to model the sensor latency
    static constexpr U32 HISTORY_SIZE = 128;
    //! Sampling period of the flight recorder [s]
    static constexpr F64 RECORD_PERIOD = 0.05;
    //! Period of the navigation camera pictures stored in the flight recorder [s]
    static constexpr F64 IMAGE_RECORD_PERIOD = 1.0;
    //! Environment variable naming the directory of the flight recordings (unset: no recording)
    static constexpr const char* RECORD_DIR_ENV = "FLIGHTTESTKIT_RECORD_DIR";
    //! Environment variable forcing the name of the next recording (used by the Monte Carlo runner)
    static constexpr const char* RECORD_NAME_ENV = "FLIGHTTESTKIT_RECORD_NAME";
    //! Environment variable: "0" leaves the camera pictures out of the recordings (smaller Monte Carlo campaigns)
    static constexpr const char* RECORD_IMAGES_ENV = "FLIGHTTESTKIT_RECORD_IMAGES";

    //! Atmosphere at the vehicle
    struct Air {
        F32 solarHour;    //!< Local solar time [h]
        F32 temperature;  //!< Air temperature [K]
        F32 density;      //!< Air density [kg/m^3]
    };

    //! Construct a HeliSim
    explicit HeliSim(const char* const compName  //!< The component name
    );

    //! Destroy a HeliSim
    ~HeliSim();

    //! Terrain of the simulation (read only)
    const Terrain& getTerrain() const;

    //! Navigation camera (read only)
    const NavCamera& getNavCamera() const;

    //! Atmosphere at the current simulation time
    Air air();

    //! Path of the current flight recording (empty if none)
    const char* getRecordingPath() const;

    //! Close the current flight recording (the next activity opens a new one)
    void closeRecording();

    //! Rotor thrust [N] of all the rotors produced out of ground effect at a rotor speed [rad/s] in the given air
    F32 rotorThrust(F32 omega, F32 density);

    //! True for a quadcopter (ROTOR_COUNT 4: four rotors on arms, attitude by differential thrust), false
    //! for a coaxial helicopter (ROTOR_COUNT 2: two rotors on one mast, attitude by the swashplates)
    bool quadcopter();

    //! Total disk area of the rotors [m^2]
    F32 rotorArea();

    //! Electrical power [W] drawn to produce a thrust (out of ground effect) at a rotor speed
    F32 rotorPower(F32 thrust, F32 omega, F32 density);
    //! Ground effect thrust factor at a height of the landing gear above the terrain
    F32 groundEffect(F32 agl);

    //! True state of the vehicle (Monte Carlo metrics)
    struct Truth {
        F64 time;
        F32 x, y, z, agl, vx, vy, vz;
        F32 roll, pitch, yaw;  //!< [rad]
        F32 battery;
        bool onGround, crashed;
    };

    //! Current true state
    Truth getTruth() const;

    //! Unit vector towards the sun (east, north, up) at a local solar time
    static void sunDirection(F32 solarHour, F32 direction[3]);

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for typed input ports
    // ----------------------------------------------------------------------

    //! Handler implementation for step
    MissionTestKit::HeliState step_handler(FwIndexType portNum,          //!< The port number
                                F32 thrust,                   //!< Commanded rotor thrust [N]
                                F32 torqueRoll,               //!< Commanded roll torque [N m]
                                F32 torquePitch,              //!< Commanded pitch torque [N m]
                                F32 torqueYaw,                //!< Commanded yaw torque [N m]
                                F32 dt,                       //!< Time step [s]
                                const MissionTestKit::FswStatus& status  //!< Flight software state (recorder only)
                                ) override;

    // ----------------------------------------------------------------------
    // Handler implementations for commands
    // ----------------------------------------------------------------------

    //! Handler implementation for command SIM_RESET
    void SIM_RESET_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                              U32 cmdSeq            //!< The command sequence number
                              ) override;

    //! Handler implementation for command SIM_PAUSE
    void SIM_PAUSE_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                              U32 cmdSeq            //!< The command sequence number
                              ) override;

    //! Handler implementation for command SIM_RESUME
    void SIM_RESUME_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                               U32 cmdSeq            //!< The command sequence number
                               ) override;

    //! Handler implementation for command SIM_SET_BATTERY
    void SIM_SET_BATTERY_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                    U32 cmdSeq,           //!< The command sequence number
                                    F32 level             //!< Battery level [%]
                                    ) override;

    //! Handler implementation for command SIM_WAIT
    void SIM_WAIT_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                             U32 cmdSeq,           //!< The command sequence number
                             F32 hours             //!< Time to let go by [h]
                             ) override;

    //! Handler implementation for command SIM_WIND_GUST
    void SIM_WIND_GUST_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                  U32 cmdSeq,           //!< The command sequence number
                                  F32 accel,            //!< Gust acceleration [m/s^2]
                                  F32 duration          //!< Gust duration [s]
                                  ) override;

    //! Handler implementation for command SIM_SENSOR_FAULT
    void SIM_SENSOR_FAULT_cmdHandler(FwOpcodeType opCode,           //!< The opcode
                                     U32 cmdSeq,                    //!< The command sequence number
                                     const MissionTestKit::SensorId& sensor,   //!< Sensor to degrade
                                     const MissionTestKit::SensorFault& fault  //!< Fault to apply
                                     ) override;

    //! Handler implementation for command SIM_SET_POSITION
    void SIM_SET_POSITION_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                     U32 cmdSeq,           //!< The command sequence number
                                     F32 x,                //!< East position [m]
                                     F32 y                 //!< North position [m]
                                     ) override;

    //! Handler implementation for command SIM_PLACE_ROCK
    void SIM_PLACE_ROCK_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                   U32 cmdSeq,           //!< The command sequence number
                                   F32 x,                //!< East position of the center [m]
                                   F32 y,                //!< North position of the center [m]
                                   F32 radius,           //!< Base radius [m]
                                   F32 height            //!< Height above the ground [m]
                                   ) override;

    //! Handler implementation for command SIM_CLEAR_ROCKS
    void SIM_CLEAR_ROCKS_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                    U32 cmdSeq            //!< The command sequence number
                                    ) override;

    // ----------------------------------------------------------------------
    // Parameter hooks
    // ----------------------------------------------------------------------

    //! Called after the parameters are loaded at startup
    void parametersLoaded() override;

    //! Called when a parameter is updated by command
    void parameterUpdated(FwPrmIdType id) override;

  private:
    //! True state at one integration step, used to delay the sensors
    struct Sample {
        F64 time;
        F32 x, y, vx, vy, vz;
        F32 agl;
        F32 roll, pitch, yaw;
        F32 p, q, r;
        F32 force[3];  //!< Specific force in the body frame [m/s^2]
    };

    //! Put the vehicle back on the pad with a full battery
    void resetState();

    //! Draw the sensor errors of a new session (biases) and restart the noise generator
    void restartSensors();

    //! Regenerate the terrain from TERRAIN_SEED
    void regenerateTerrain();

    //! Integrate the dynamics over a single internal step
    void integrate(F32 thrustCmd, F32 torqueRoll, F32 torquePitch, F32 torqueYaw, F32 h);

    //! Rigid body motion in flight over a single internal step
    void flightDynamics(const Air& air, F32 h);

    //! Handle a contact with the ground
    void touchdown(F64 groundHeight);

    //! Destroy the vehicle
    void crash(CrashReason::T reason, F32 value, F32 limit);

    //! Level the vehicle and stop it (on the ground)
    void holdOnGround();

    //! Terrain height below the vehicle [m]
    F32 groundBelow() const;

    //! Rotation matrix body -> world of the current attitude (row major)
    void rotation(F32 matrix[9]) const;

    //! Store the current true state in the latency buffer
    void recordSample();

    //! Build the delayed, noisy measurements returned to the flight software
    MissionTestKit::HeliState measure();

    //! Take a navigation camera picture and update the visual odometry
    void runNavCamera(const Sample& sample, MissionTestKit::HeliState& state);

    //! Total gyro bias, including the temperature effect [rad/s]
    F32 gyroBias(U32 axis, F32 imuTemperature);

    //! Write all telemetry channels
    void writeTelemetry();

    //! Write the channels that describe the terrain (seed, sand, rocks)
    void writeTerrainTelemetry();

    //! Surface gravity of the simulated world [m/s^2]
    F32 gravity();

    //! Wind velocity (steady + turbulence) in the world frame [m/s]
    void windVector(F32& wx, F32& wy, F32& wz);

    //! Steady wind as set by WIND_SPEED and WIND_DIRECTION, east and north [m/s]
    void windSetting(F32& wx, F32& wy);

    // ----------------------------------------------------------------------
    // Flight recorder: one JSON Lines file per simulation session, opened at the
    // first activity (rotors spinning or vehicle airborne). Line 1 is the header,
    // then one JSON array per frame, one JSON object per simulator event and,
    // once per second, the navigation camera picture.
    // ----------------------------------------------------------------------

    //! Close the current recording; the next activity opens a new one
    void restartRecording();

    //! Open the recording file if a directory is configured
    bool openRecording();

    //! Record a frame if the vehicle is active and a period has elapsed
    void recordFrame();

    //! Record the last navigation camera picture
    void recordImage();

    //! Record a simulator event (text already formatted)
    void recordEvent(const char* name, const char* severity, const char* text);

    //! The color camera takes a picture: event and recording with the true pose of the vehicle
    void takePhoto();

    //! The day of the vehicle over h seconds: solar charging, heaters, temperature of the electronics (a
    //! vehicle too cold is lost); the rotor power is drawn by the caller
    void updateEnergy(const Air& air, F32 h);

    //! Sunlight reaching a horizontal panel at the bottom of the dusty atmosphere [W/m^2]
    F32 sunlightOnGround(const Air& air);

    //! Record a placed rock (RockPlaced event line)
    void recordRock(F32 x, F32 y, F32 radius, F32 height);

    //! The vehicle is doing something worth recording (in the air, rotors turning or commanded)
    bool recordingActive() const;

    //! Write a complete line to the recording (dropped if it overflowed its buffer)
    template <typename Line>
    void recordWrite(const Line& line);

    //! Uniform random number in (0, 1]
    F32 uniform();

    //! Standard normal random number
    F32 gaussian();

    Terrain m_terrain;               //!< Procedural terrain
    NavCamera m_navcam;              //!< Navigation camera and visual odometry
    F64 m_time;                      //!< Simulation time [s]
    F32 m_x;                         //!< East position [m]
    F32 m_y;                         //!< North position [m]
    F32 m_z;                         //!< Altitude above the pad datum [m]
    F32 m_vx;                        //!< East speed [m/s]
    F32 m_vy;                        //!< North speed [m/s]
    F32 m_vz;                        //!< Vertical speed, positive up [m/s]
    F32 m_roll;                      //!< Roll angle [rad]
    F32 m_pitch;                     //!< Pitch angle [rad]
    F32 m_yaw;                       //!< Heading, counterclockwise from east [rad]
    F32 m_p;                         //!< Body roll rate [rad/s]
    F32 m_q;                         //!< Body pitch rate [rad/s]
    F32 m_r;                         //!< Body yaw rate [rad/s]
    F32 m_omega;                     //!< Rotor speed [rad/s]
    F32 m_thrust;                    //!< Thrust produced, ground effect included [N]
    F32 m_groundEffect;              //!< Current ground effect factor
    F32 m_torque[3];                 //!< Torques applied by the servos (or the motors of a quadcopter) [N m]
    F32 m_motorOmega[4] = {};        //!< Quadcopter: speed of each rotor (front, left, back, right) [rad/s]
    F32 m_flapTorque[2];             //!< Roll and pitch torques from the rotor flapping [N m]
    F32 m_force[3];                  //!< Specific force in the body frame [m/s^2]
    F32 m_power;                     //!< Electrical power [W]
    F32 m_battery;                   //!< Battery state of charge [%]
    F32 m_solarPower = 0.0f;         //!< Power from the solar panel [W]
    F32 m_heaterPower = 0.0f;        //!< Power of the heaters [W]
    F32 m_elecTemp = 0.0f;           //!< Temperature of the electronics and of the battery [degC]
    F32 m_gustAccel;                 //!< Active gust acceleration [m/s^2]
    F32 m_gustRemaining;             //!< Remaining gust duration [s]
    F32 m_turbulence[3];             //!< Turbulent wind components [m/s]
    F32 m_wind[2];                   //!< Steady wind now, east and north [m/s] (follows the setting)
    bool m_windKnown;                //!< m_wind holds the wind (false: starts from the setting)
    F32 m_gyroBias[3];               //!< Gyro bias at 20 degC (turn-on value plus random walk) [rad/s]
    F32 m_accelBias[3];              //!< Accelerometer bias [m/s^2]
    bool m_onGround;                 //!< Vehicle resting on the ground
    bool m_contact;                  //!< Landing gear touched the ground during the current step (contact switch)
    bool m_crashed;                  //!< Vehicle destroyed
    bool m_depletedSent;             //!< BatteryDepleted event already emitted
    bool m_paused;                   //!< Simulation frozen
    SensorFault m_rangeFault;        //!< Fault injected into the rangefinder
    SensorFault m_navFault;          //!< Fault injected into the navigation camera
    bool m_navVisible;               //!< Visual odometry valid (last reported)
    F64 m_nextNav;                   //!< Simulation time of the next camera picture [s]
    U32 m_navSeq;                    //!< Camera pictures taken
    U32 m_rng;                       //!< Noise generator state (xorshift32)
    Sample m_history[HISTORY_SIZE];  //!< Past true states (circular buffer)
    U32 m_historyHead;               //!< Next slot of the circular buffer
    U32 m_historyCount;              //!< Valid entries in the circular buffer
    MissionTestKit::HeliState m_measured;       //!< Last measurements sent to the flight software
    MissionTestKit::FswStatus m_fsw;            //!< Last flight software state received (recorder, color camera trigger)
    U32 m_photos = 0;                //!< Pictures taken by the color camera since the power-on
    volatile bool m_seedChanged;     //!< TERRAIN_SEED updated, apply on the next step
    F32 m_command[4];                //!< Last commanded thrust [N] and torques [N m]
    Os::File m_recordFile;           //!< Current recording file (F Prime OS file)
    bool m_recordImages;             //!< Camera pictures are stored in the recording
    bool m_recordFailed;             //!< The recording could not be opened in this session
    F64 m_nextRecord;                //!< Simulation time of the next recorded frame [s]
    F64 m_nextImage;                 //!< Simulation time of the next recorded camera picture [s]
    U32 m_recordCount;               //!< Recordings opened since startup
    char m_recordPath[512];          //!< Path of the current recording
};

}  // namespace MissionTestKit

#endif
