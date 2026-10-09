module MissionTestKit {

  # The attitude modes (MissionTestKit.AdcsMode) are defined with the vehicle interface in Ports/SatPorts.fpp

  @ Why the attitude software went to the safe mode by itself
  enum SafeReason {
    BATTERY @< The battery is below the reserve
    STAR_TRACKER_LOST @< No star tracker solution for too long while pointing the camera
    RATE_HIGH @< Rotating too fast: detumbling first
    DETUMBLED @< The rotation is damped: panels to the Sun
  }

  @ Attitude determination and control software of the CubeSat: attitude from the gyros corrected by the
  @ star tracker (gyro bias estimated), or from the sun sensors in safe mode; reaction wheel control
  @ (quaternion feedback with the rate of the target frame), detumbling, momentum dumps with the cold gas
  @ thrusters; pointing modes (Sun, nadir, a target on Mars), pictures only when the pointing is good
  @ enough; and the safety logic that falls back to the Sun (low battery, star tracker lost, high rates).
  queued component AdcsCtrl {

    # ----------------------------------------------------------------------
    # General ports
    # ----------------------------------------------------------------------

    @ Rate group input: runs the control loop
    sync input port schedIn: Svc.Sched

    @ Vehicle interface: applies the torques, returns the sensor measurements
    output port stepOut: MissionTestKit.SatStep

    # ----------------------------------------------------------------------
    # Special ports
    # ----------------------------------------------------------------------

    @ Time get port
    time get port timeCaller

    @ Port for getting parameter values
    param get port prmGetOut

    @ Port for setting parameter values
    param set port prmSetOut

    import Fw.Command
    import Fw.Event
    import Fw.Channel

    # ----------------------------------------------------------------------
    # Commands
    # ----------------------------------------------------------------------

    @ Change the attitude mode (NADIR and TARGET need the star tracker; TARGET needs a target first)
    async command SET_MODE(
                            mode: MissionTestKit.AdcsMode @< The mode
                          )

    @ Point the camera at a point of Mars (mode TARGET)
    async command POINT_TARGET(
                                latitude: F32 @< Latitude [deg], -90 to 90
                                longitude: F32 @< East longitude [deg], -180 to 360
                              )

    @ Take a picture (in NADIR or TARGET, with the camera on its target within IMAGE_POINTING_LIMIT)
    async command TAKE_IMAGE

    @ Dump the momentum of the wheels with the thrusters now
    async command DUMP_MOMENTUM

    # ----------------------------------------------------------------------
    # Parameters: control
    # ----------------------------------------------------------------------

    @ Bandwidth of the attitude control [rad/s]
    param BANDWIDTH: F32 default 0.15

    @ Damping of the attitude control
    param DAMPING: F32 default 0.9

    @ Highest rate of a slew [deg/s] (the attitude error is limited so that the control never asks more:
    @ below DETUMBLE_START_RATE, and slow enough for the star tracker to find the stars again soon)
    param MAX_SLEW_RATE: F32 default 0.8

    @ Detumbling: torque per rate [N m per rad/s]
    param DETUMBLE_GAIN: F32 default 0.02

    @ Rate below which the detumbling is over (held for 10 s) [deg/s]
    param DETUMBLE_DONE_RATE: F32 default 0.2

    @ Rate above which the software detumbles by itself [deg/s]
    param DETUMBLE_START_RATE: F32 default 3.0

    @ Moment of inertia about X known by the software [kg m^2]
    param INERTIA_X: F32 default 0.035

    @ Moment of inertia about Y [kg m^2]
    param INERTIA_Y: F32 default 0.035

    @ Moment of inertia about Z [kg m^2]
    param INERTIA_Z: F32 default 0.008

    @ Highest torque of a reaction wheel [N m]
    param WHEEL_MAX_TORQUE: F32 default 0.002

    @ Highest momentum of a reaction wheel [N m s]
    param WHEEL_MAX_MOMENTUM: F32 default 0.01

    @ A dump starts by itself above this share of the highest wheel momentum
    param DUMP_START: F32 default 0.8

    @ A dump ends below this share
    param DUMP_STOP: F32 default 0.1

    @ Torque of the thrusters for the dumps [N m]
    param THRUSTER_TORQUE: F32 default 0.001

    # ----------------------------------------------------------------------
    # Parameters: estimation and safety
    # ----------------------------------------------------------------------

    @ Correction of the attitude by each star tracker solution (share)
    param STAR_GAIN: F32 default 0.2

    @ Correction of the gyro bias by the star tracker [1/s]
    param BIAS_GAIN: F32 default 0.05

    @ Battery reserve: below it the software goes to the safe mode (Sun) [%]
    param BATTERY_RESERVE: F32 default 30.0

    @ Without star tracker for longer than this while pointing the camera: safe mode [s] (a slew lasts a few
    @ minutes and Mars may cross the field of the star tracker meanwhile: the gyros keep the attitude)
    param STAR_LOST_LIMIT: F32 default 300.0

    @ A picture needs the camera within this angle of its target [deg]
    param IMAGE_POINTING_LIMIT: F32 default 1.0

    # ----------------------------------------------------------------------
    # Telemetry
    # ----------------------------------------------------------------------

    @ Attitude mode
    telemetry Mode: MissionTestKit.AdcsMode

    @ Estimated pointing error (camera to its target, or panels to the Sun) [deg]
    telemetry PointingError: F32 format "{.3f}"

    @ Estimated body rate [deg/s]
    telemetry EstRate: F32 format "{.3f}"

    @ Estimated gyro bias [deg/s]
    telemetry GyroBias: F32 format "{.4f}"

    @ Largest wheel momentum, share of the highest [%]
    telemetry WheelMomentum: F32 format "{.0f}"

    @ Momentum dump in progress
    telemetry Dumping: bool

    @ Star tracker solution available
    telemetry StarValid: bool

    @ Sun sensor available
    telemetry SunValid: bool

    @ Target latitude [deg]
    telemetry TargetLatitude: F32 format "{.2f}"

    @ Target east longitude [deg]
    telemetry TargetLongitude: F32 format "{.2f}"

    @ The target is above the horizon
    telemetry TargetVisible: bool

    @ Pictures requested
    telemetry ImageCount: U32

    @ Battery state of charge [%]
    telemetry Battery: F32 format "{.1f}"

    @ Propellant left [%]
    telemetry Propellant: F32 format "{.1f}"

    # ----------------------------------------------------------------------
    # Events
    # ----------------------------------------------------------------------

    @ Mode changed
    event ModeChanged(
                       previous: MissionTestKit.AdcsMode @< Previous mode
                       mode: MissionTestKit.AdcsMode @< New mode
                     ) \
      severity activity high \
      format "Attitude mode {} -> {}"

    @ The software went to a safer mode by itself
    event SafeMode(
                    reason: MissionTestKit.SafeReason @< Why
                    mode: MissionTestKit.AdcsMode @< The new mode
                  ) \
      severity warning high \
      format "Attitude safety: {} -> mode {}"

    @ SET_MODE refused
    event ModeRefused(
                       mode: MissionTestKit.AdcsMode @< The mode asked
                     ) \
      severity warning low \
      format "Mode {} refused: no star tracker solution, no target, or detumbling"

    @ Target set
    event TargetSet(
                     latitude: F32 @< Latitude [deg]
                     longitude: F32 @< East longitude [deg]
                   ) \
      severity activity high \
      format "Camera target: {.2f} N, {.2f} E"

    @ Picture requested
    event ImageRequested(
                          error: F32 @< Pointing error [deg]
                        ) \
      severity activity high \
      format "Picture requested ({.3f} deg from the target)"

    @ Picture refused
    event ImageRefused(
                        error: F32 @< Pointing error [deg]
                      ) \
      severity warning low \
      format "Picture refused: the camera is {.2f} deg from its target, or not pointing, or the target is below the horizon"

    @ Momentum dump started
    event DumpStarted(
                       momentum: F32 @< Largest wheel momentum [% of the highest]
                     ) \
      severity activity high \
      format "Momentum dump started: wheels at {.0f}%"

    @ Momentum dump over
    event DumpDone(
                    momentum: F32 @< Largest wheel momentum [% of the highest]
                  ) \
      severity activity high \
      format "Momentum dump over: wheels at {.0f}%"

    @ Invalid command argument
    event InvalidArgument(
                           value: F32 @< The value refused
                         ) \
      severity warning low \
      format "Attitude command refused: invalid argument {.2f}"

    @ The vehicle restarted (simulation reset)
    event PowerOn \
      severity activity high \
      format "CubeSat power-on: detumbling"

  }

}
