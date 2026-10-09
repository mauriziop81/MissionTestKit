// ======================================================================
// \title  FlightCtrl.hpp
// \brief  hpp file for the Mars helicopter flight software
// ======================================================================

#ifndef MissionTestKit_FlightCtrl_HPP
#define MissionTestKit_FlightCtrl_HPP

#include "MissionTestKit/FlightCtrl/FlightCtrlComponentAc.hpp"
#include "MissionTestKit/FlightCtrl/StateEstimator.hpp"

namespace MissionTestKit {

class FlightCtrl final : public FlightCtrlComponentBase {
  public:
    //! Mars surface gravity [m/s^2] (default of the GRAVITY parameter)
    static constexpr F32 MARS_GRAVITY = 3.721f;
    //! Control loop iterations per scheduler tick (1 Hz tick -> 50 Hz control)
    static constexpr U32 CONTROL_STEPS_PER_TICK = 50;
    //! Control loop period [s]
    static constexpr F32 CONTROL_PERIOD = 0.02f;
    //! Largest number of points of a route (sizes the route table)
    static constexpr U32 MAX_ROUTE_POINTS = 16;
    //! Time the camera must track without a break to end a search [s] (a camera that flickers is not trusted)
    static constexpr F32 NAV_STABLE_TIME = 2.0f;
    //! A search started within this time from the end of the last one goes on with the same time limit [s]
    static constexpr F32 SEARCH_BUDGET_RESET =
        15.0f;  // Tolerances, limits and tuning of the controller are F Prime parameters (see FlightCtrl.fpp)
    //! A measured value differing from the one loaded from the ground by more than this share raises a warning
    static constexpr F32 MISMATCH_SHARE = 0.05f;
    //! A landing starts its descent once the horizontal speed is below this [m/s]
    static constexpr F32 STOP_BEFORE_LANDING_SPEED = 0.4f;

    //! Construct a FlightCtrl
    explicit FlightCtrl(const char* const compName  //!< The component name
    );

    //! Destroy a FlightCtrl
    ~FlightCtrl();

    //! Run one iteration of the control loop (also used by the Monte Carlo runner)
    void controlStep();

  private:
    // ----------------------------------------------------------------------
    // Handler implementations for typed input ports
    // ----------------------------------------------------------------------

    //! Handler implementation for schedIn
    void schedIn_handler(FwIndexType portNum,  //!< The port number
                         U32 context           //!< The call order
                         ) override;

    // ----------------------------------------------------------------------
    // Handler implementations for commands
    // ----------------------------------------------------------------------

    //! Handler implementation for command TAKEOFF
    void TAKEOFF_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                            U32 cmdSeq,           //!< The command sequence number
                            F32 altitude          //!< Target height [m]
                            ) override;

    //! Handler implementation for command GOTO_ALTITUDE
    void GOTO_ALTITUDE_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                  U32 cmdSeq,           //!< The command sequence number
                                  F32 altitude          //!< Target height [m]
                                  ) override;

    //! Handler implementation for command GOTO_POSITION
    void GOTO_POSITION_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                  U32 cmdSeq,           //!< The command sequence number
                                  F32 x,                //!< East position [m]
                                  F32 y                 //!< North position [m]
                                  ) override;

    //! Handler implementation for command RETURN_HOME
    void RETURN_HOME_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                U32 cmdSeq            //!< The command sequence number
                                ) override;

    //! Handler implementation for command LAND
    void LAND_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                         U32 cmdSeq            //!< The command sequence number
                         ) override;

    //! Handler implementation for command ROUTE_ADD
    void ROUTE_ADD_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                              U32 cmdSeq,           //!< The command sequence number
                              F32 x,                //!< East position [m]
                              F32 y,                //!< North position [m]
                              F32 altitude          //!< Height above the terrain [m]
                              ) override;

    //! Handler implementation for command ROUTE_CLEAR
    void ROUTE_CLEAR_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                U32 cmdSeq            //!< The command sequence number
                                ) override;

    //! Handler implementation for command ROUTE_START
    void ROUTE_START_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                U32 cmdSeq            //!< The command sequence number
                                ) override;

    //! Handler implementation for command ROUTE_POINT_ACTION
    void ROUTE_POINT_ACTION_cmdHandler(FwOpcodeType opCode,             //!< The opcode
                                       U32 cmdSeq,                      //!< The command sequence number
                                       const MissionTestKit::RouteAction& action,  //!< The action
                                       F32 value                        //!< Seconds or degrees
                                       ) override;

    //! Handler implementation for command TAKE_PHOTO
    void TAKE_PHOTO_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                               U32 cmdSeq            //!< The command sequence number
                               ) override;

    //! Handler implementation for command SET_HEADING
    void SET_HEADING_cmdHandler(FwOpcodeType opCode,  //!< The opcode
                                U32 cmdSeq,           //!< The command sequence number
                                F32 heading           //!< Heading, counterclockwise from east [deg]
                                ) override;

    //! Performance of the vehicle in the current world, from the vehicle model, the gravity measured on the
    //! pad and the air density of the air data sensors (no value is set per world)
    struct Performance {
        F32 gravity;           //!< Gravity [m/s^2]
        F32 density;           //!< Air density [kg/m^3]
        F32 hoverTipSpeed;     //!< Rotor tip speed at the hover thrust [m/s] (0: no air)
        F32 thrustMargin;      //!< Largest thrust over the weight (0: no air)
        F32 inflowSpeed;       //!< Rotor induced speed in hover [m/s] (0: no air)
        F32 maxAirspeed;       //!< Largest air speed at which the attitude can be held [m/s] (0: no limit)
        F32 maxTiltAccel;      //!< Largest horizontal acceleration commanded [m/s^2]
        F32 blindThrustRatio;  //!< Thrust of a landing without the rangefinder, over the hover thrust
    };

    //! Current performance
    const Performance& performance() const;

  private:
    //! A point of the route
    struct RoutePoint {
        F32 x;                       //!< East position [m]
        F32 y;                       //!< North position [m]
        F32 altitude;                //!< Height above the terrain on the way to the point [m]
        MissionTestKit::RouteAction::T action;  //!< What to do there
        F32 value;                   //!< HOLD: seconds; LOOK_AROUND: radians
    };

    //! Fly to a point of the route
    void startRouteLeg(U32 index);

    //! A point of the route reached: its action, or on to the next point
    void routePointReached();

    //! On to the next point of the route, or the end of the route
    void nextRoutePoint();

    //! Progress of the action at the point reached (hover, turn, picture); done: next point
    void updateRouteAction(F32 dt);

    //! Ask the color camera for a picture
    void takePhoto();

    //! Stop the route in progress, if any (operator command, emergency)
    void abandonRoute();

    //! Camera lost: climb and fly a figure-eight to find ground features again
    void startNavSearch();

    //! Ground features found again: resume what the vehicle was doing
    void finishNavSearch();

    //! Camera lost (NAV_LOST_ACTION 1): fly back to the last point where the camera saw the ground
    void startNavReturn();

    //! Ground features found again on the way back: hover there
    void finishNavReturn();

    //! True when the measured gravity and air density set the performance model (AUTO_ADAPT)
    bool autoAdapt();

    //! Update the navigation filter and the sensor health after a new measurement
    void updateEstimates(F32 dt);

    //! Gravity of the world: measured on the pad, GRAVITY until then [m/s^2]
    F32 gravity();

    //! Update the performance in the current world (gravity, air density)
    void updatePerformance();

    //! Compute the rotor thrust for the current mode and state
    F32 computeThrust();

    //! Compute the horizontal acceleration for the current mode and state
    void computeTilt(F32& accelX, F32& accelY, F32 dt);

    //! Attitude controller: from the desired acceleration to the body torques
    void computeTorques(F32 accelX, F32 accelY, F32 dt, F32& torqueRoll, F32& torquePitch, F32& torqueYaw);

    //! Update the flight mode after a new state has been measured
    void updateMode(F32 dt);

    //! Declare lost sensors and land when flying without them
    bool checkSensors();

    //! Change mode, emitting an event on transitions
    void setMode(FlightMode::T mode);

    //! True when the vehicle is flying under height control
    bool isAltitudeHold() const;

    //! True when the vehicle is in the air under control
    bool isFlying() const;

    //! True while a takeoff waits on the pad for the end of the IMU calibration
    bool isAligning() const;

    //! New power-on of the vehicle (world reset): on the pad, navigation and flight state cleared
    void powerOn();

    //! True when the visual odometry can be used for navigation
    bool navUsable();

    //! Validate a requested height against the flight envelope
    bool checkAltitude(F32 altitude);

    //! Validate the start of a horizontal flight, emitting events on failure
    bool checkCruise(F32 x, F32 y, Fw::CmdResponse& response);

    //! Horizontal distance from the vehicle to a point [m]
    F32 distanceTo(F32 x, F32 y) const;

    //! Where the vehicle can stop from its current speed (ahead of it when moving)
    void stopPoint(F32& x, F32& y) const;

    //! Start a horizontal flight to a point
    void startCruise(F32 x, F32 y, bool landAtTarget);

    //! State sent to the simulator for its flight recorder
    MissionTestKit::FswStatus status() const;

    //! Write all telemetry channels
    void writeTelemetry();

    FlightMode m_mode;       //!< Current flight mode
    MissionTestKit::HeliState m_state;  //!< Last sensor measurements
    StateEstimator m_nav;    //!< Navigation filter
    bool m_fresh;            //!< The last step returned a new measurement (false while the world is paused)
    F32 m_agl;               //!< Estimated height above the terrain [m]
    F32 m_rangeAge;          //!< Time since the last valid rangefinder sample [s]
    F32 m_navAge;            //!< Time since the last valid visual odometry sample [s]
    bool m_rangeLost;        //!< Rangefinder declared lost
    bool m_navLost;          //!< Visual odometry declared lost
    F32 m_target;            //!< Target height above the terrain [m]
    F32 m_targetX;           //!< Target (or hold) east position [m]
    F32 m_targetY;           //!< Target (or hold) north position [m]
    F32 m_homeX;             //!< Takeoff east position [m]
    F32 m_homeY;             //!< Takeoff north position [m]
    F32 m_heading;           //!< Heading held in flight [rad]
    bool m_landAtTarget;     //!< Land when the target position is reached
    F32 m_integX;            //!< Integral of the east speed error (wind compensation) [m/s^2]
    F32 m_integY;            //!< Integral of the north speed error (wind compensation) [m/s^2]
    F32 m_attInt[3];         //!< Attitude integrators (roll, pitch, yaw) [N m]
    F32 m_rollCmd;           //!< Last commanded roll [rad]
    F32 m_pitchCmd;          //!< Last commanded pitch [rad]
    F32 m_thrust;            //!< Last commanded thrust [N]
    F32 m_flightTime;        //!< Current flight duration [s]
    F32 m_maxAltitude;       //!< Current flight maximum height [m]
    F32 m_flightDistance;    //!< Current flight horizontal distance [m]
    U32 m_flightCount;       //!< Completed flights
    // Route
    RoutePoint m_route[MAX_ROUTE_POINTS];  //!< Points of the route
    U32 m_routeLength;                     //!< Points in the route
    U32 m_routeIndex;                      //!< Point being flown to
    bool m_routeActive;                    //!< The route is being flown
    // Search for ground features after the loss of the navigation camera
    bool m_searching;           //!< Search in progress
    F32 m_searchTime;           //!< Time spent searching [s]
    F32 m_searchSavedTarget;    //!< Target height before the search [m]
    bool m_searchResumeCruise;  //!< The vehicle was flying to a point when the camera was lost
    F32 m_searchResumeX;        //!< Point it was flying to: east [m]
    F32 m_searchResumeY;        //!< Point it was flying to: north [m]
    bool m_searchResumeLand;    //!< It had to land at that point (return home)
    F32 m_navStable;            //!< Time the camera has been tracking without a break [s]
    F32 m_lastSearchEnd;        //!< Flight time at the end of the last successful search [s]
    F32 m_airDensity;           //!< Air density from the air data, filtered [kg/m^3] (negative: none)
    Performance m_perf;         //!< Performance in the current world
    // Flight back to the last point where the camera saw the ground (NAV_LOST_ACTION 1)
    bool m_goodKnown;   //!< A point where the camera saw the ground well is known (this flight)
    F32 m_goodX;        //!< That point: east [m]
    F32 m_goodY;        //!< That point: north [m]
    bool m_returning;   //!< Flight back in progress
    bool m_returnDone;  //!< The flight back was tried for this loss of the camera: search instead
    F32 m_returnTime;   //!< Time spent flying back [s]
    F32 m_returnLimit;  //!< Time allowed to fly back [s]
    // Action at a point of the route
    bool m_actionActive;      //!< An action is in progress at the point reached
    F32 m_actionTime;         //!< Time since its start [s]
    F32 m_actionTurned;       //!< LOOK_AROUND: angle turned so far [rad]
    bool m_photoTaken;        //!< PHOTO: the picture of this action is taken
    U32 m_photos;             //!< Pictures requested from the color camera (sent to the camera with the status)
    bool m_lowBatteryReturn;  //!< Flying home below the battery reserve (LOW_BATTERY_ACTION 1)
};

}  // namespace MissionTestKit

#endif
