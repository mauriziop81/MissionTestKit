module MissionTestKit {

  # The drive modes (MissionTestKit.DriveMode) and the hazard kinds (MissionTestKit.HazardKind) are defined with the vehicle
  # interface in Ports/RoverPorts.fpp

  @ Drive software of the Mars rover: position and heading from the wheel odometry, the gyro, the
  @ visual odometry and the sun sensor (gyro bias learned at rest, slip measured against the visual
  @ odometry), turn in place and drive to a point with skid steering, routes of points, and the safety
  @ checks of a real rover: obstacles seen by the hazard cameras, slip, tilt, battery reserve, navigation
  @ lost. A stop for a hazard waits for the ground.
  queued component DriveCtrl {

    # ----------------------------------------------------------------------
    # General ports
    # ----------------------------------------------------------------------

    @ Rate group input: runs the control loop
    sync input port schedIn: Svc.Sched

    @ Vehicle interface: applies the wheel speeds, returns the sensor measurements
    output port stepOut: MissionTestKit.RoverStep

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

    @ Drive to a point: turn in place towards it if needed, then drive correcting the heading
    async command DRIVE_TO(
                            x: F32 @< East position [m]
                            y: F32 @< North position [m]
                          )

    @ Turn in place to a heading
    async command TURN_TO(
                           heading: F32 @< Heading, counterclockwise from east [deg]
                         )

    @ Drive straight backwards (away from an obstacle: the hazard cameras look forward only)
    async command BACK_UP(
                           distance: F32 @< Distance [m], 0.1 to 10
                         )

    @ Stop now and park (a route in progress stops too)
    async command STOP

    @ Append a point to the route (the route is driven with ROUTE_START)
    async command ROUTE_ADD(
                             x: F32 @< East position [m]
                             y: F32 @< North position [m]
                           )

    @ Delete the route (a route in progress stops: the rover parks where it is)
    async command ROUTE_CLEAR

    @ Drive the route, point after point, then park at the last point
    async command ROUTE_START

    @ Give the rover its heading, measured on the ground (images of the surroundings, orbiter)
    async command SET_HEADING(
                               heading: F32 @< Heading, counterclockwise from east [deg]
                             )

    # ----------------------------------------------------------------------
    # Parameters: driving
    # ----------------------------------------------------------------------

    @ Driving speed [m/s]
    param DRIVE_SPEED: F32 default 0.15

    @ Turn rate in place [deg/s]
    param TURN_RATE: F32 default 6.0

    @ Heading correction: turn rate per radian of heading error [1/s]
    param HEADING_GAIN: F32 default 1.0

    @ Heading error beyond which the rover stops and turns in place instead of steering while driving [deg]
    param TURN_IN_PLACE_ANGLE: F32 default 20.0

    @ Distance from the target at which a drive ends [m]
    param POSITION_TOLERANCE: F32 default 0.2

    @ Heading error at which a turn ends [deg]
    param HEADING_TOLERANCE: F32 default 1.0

    @ Distance between the left and the right wheels [m] (skid steering)
    param TRACK_WIDTH: F32 default 2.2

    # ----------------------------------------------------------------------
    # Parameters: safety
    # ----------------------------------------------------------------------

    @ An obstacle closer than this ahead stops the drive [m]
    param HAZARD_DISTANCE: F32 default 1.0

    @ Measured slip above this stops the drive (0..1)
    param SLIP_LIMIT: F32 default 0.6

    @ Tilt above this stops the drive [deg]
    param TILT_LIMIT: F32 default 25.0

    @ Battery reserve: no drive below it, a drive in progress stops [%]
    param BATTERY_RESERVE: F32 default 20.0

    @ Without visual odometry for longer than this while driving the rover stops [s]
    param VO_LOST_LIMIT: F32 default 10.0

    # ----------------------------------------------------------------------
    # Parameters: navigation
    # ----------------------------------------------------------------------

    @ Weight of the motion measured by the visual odometry against the one of the wheels (0: wheels only,
    @ 1: visual odometry only; below 1 a share of the wheel errors, slip included, adds up)
    param VO_GAIN: F32 default 1.0

    @ Heading correction from the sun sensor at rest [1/s]
    param SUN_GAIN: F32 default 0.5

    @ Gyro bias learning at rest [1/s]
    param BIAS_GAIN: F32 default 0.2

    @ East position of the rover at the power-on, known by the ground (landing site) [m]
    param START_X: F32 default 0.0

    @ North position of the rover at the power-on [m]
    param START_Y: F32 default 0.0

    # ----------------------------------------------------------------------
    # Telemetry
    # ----------------------------------------------------------------------

    @ Drive mode
    telemetry Mode: MissionTestKit.DriveMode

    @ Estimated east position [m]
    telemetry EstX: F32 format "{.2f}"

    @ Estimated north position [m]
    telemetry EstY: F32 format "{.2f}"

    @ Estimated heading, counterclockwise from east [deg]
    telemetry EstYaw: F32 format "{.1f}"

    @ Estimated roll from the accelerometers [deg]
    telemetry EstRoll: F32 format "{.1f}"

    @ Estimated pitch from the accelerometers, nose up positive [deg]
    telemetry EstPitch: F32 format "{.1f}"

    @ Estimated slip of the wheels (0: none, 1: no motion)
    telemetry EstSlip: F32 format "{.2f}"

    @ Estimated gyro bias [deg/s]
    telemetry GyroBias: F32 format "{.4f}"

    @ Visual odometry available
    telemetry VoValid: bool

    @ Distance to the nearest hazard ahead [m] (large: none)
    telemetry HazardRange: F32 format "{.2f}"

    @ Battery state of charge [%]
    telemetry Battery: F32 format "{.1f}"

    @ Target east position [m]
    telemetry TargetX: F32 format "{.2f}"

    @ Target north position [m]
    telemetry TargetY: F32 format "{.2f}"

    @ Distance still to drive [m]
    telemetry DistanceToGo: F32 format "{.2f}"

    @ Distance driven since the power-on (wheel odometry) [m]
    telemetry Odometer: F32 format "{.2f}"

    @ Number of drives completed since the power-on
    telemetry DriveCount: U32

    @ Points in the route
    telemetry RouteLength: U32

    @ Index of the route point being driven to (0: none)
    telemetry RouteIndex: U32

    @ Last hazard that stopped the rover
    telemetry LastHazard: MissionTestKit.HazardKind

    # ----------------------------------------------------------------------
    # Events
    # ----------------------------------------------------------------------

    @ Drive to a point started
    event DriveStarted(
                        x: F32 @< East position [m]
                        y: F32 @< North position [m]
                        distance: F32 @< Distance [m]
                      ) \
      severity activity high \
      format "Driving to ({.1f}, {.1f}): {.1f} m"

    @ Turn in place started
    event TurnStarted(
                       heading: F32 @< Target heading [deg]
                     ) \
      severity activity high \
      format "Turning in place to {.1f} deg"

    @ Back-up started
    event BackUpStarted(
                         distance: F32 @< Distance [m]
                       ) \
      severity activity high \
      format "Backing up {.1f} m"

    @ Target reached, the rover parks
    event Arrived(
                   x: F32 @< Estimated east position [m]
                   y: F32 @< Estimated north position [m]
                 ) \
      severity activity high \
      format "Arrived at ({.2f}, {.2f}): parked"

    @ Turn done
    event TurnDone(
                    heading: F32 @< Estimated heading [deg]
                  ) \
      severity activity high \
      format "Turn done: heading {.1f} deg"

    @ Stopped by command
    event Stopped \
      severity activity high \
      format "Stopped by command: parked"

    @ A safety check stopped the rover: it waits for the ground
    event HazardStop(
                      kind: MissionTestKit.HazardKind @< The hazard
                      value: F32 @< Measured value (distance [m], slip, tilt [deg], battery [%], seconds)
                    ) \
      severity warning high \
      format "HAZARD STOP: {} ({.2f}): waiting for the ground"

    @ A drive command refused
    event DriveRefused(
                        kind: MissionTestKit.HazardKind @< Why
                        value: F32 @< Measured value
                      ) \
      severity warning low \
      format "Drive refused: {} ({.2f})"

    @ The rover rolled over: lost, every drive command is refused
    event VehicleLost \
      severity warning high \
      format "ROVER LOST: rolled over"

    @ Command refused: the rover is lost
    event RoverLost \
      severity warning low \
      format "Command refused: the rover is lost"

    @ Invalid command argument
    event InvalidArgument(
                           value: F32 @< The value refused
                         ) \
      severity warning low \
      format "Drive command refused: invalid argument {.2f}"

    @ Point added to the route
    event RoutePointAdded(
                           index: U32 @< Point number (from 1)
                           x: F32 @< East position [m]
                           y: F32 @< North position [m]
                         ) \
      severity activity low \
      format "Route point {} added: ({.1f}, {.1f})"

    @ Route full
    event RouteFull(
                     maximum: U32 @< Maximum number of points
                   ) \
      severity warning low \
      format "Route full: at most {} points"

    @ ROUTE_START refused: no points
    event RouteEmpty \
      severity warning low \
      format "Route start refused: the route has no points"

    @ Route cleared
    event RouteCleared \
      severity activity high \
      format "Route cleared"

    @ Route started
    event RouteStarted(
                        points: U32 @< Number of points
                      ) \
      severity activity high \
      format "Route started: {} points"

    @ Route point reached
    event RoutePointReached(
                             index: U32 @< Point number (from 1)
                           ) \
      severity activity high \
      format "Route point {} reached"

    @ Route completed
    event RouteDone \
      severity activity high \
      format "Route completed: parked at the last point"

    @ Heading given by the ground
    event HeadingSet(
                      previous: F32 @< Heading estimated before [deg]
                      heading: F32 @< New heading [deg]
                    ) \
      severity activity high \
      format "Heading set from the ground: {.1f} -> {.1f} deg"

    @ The vehicle restarted (simulation reset): the navigation restarts at the origin
    event PowerOn \
      severity activity high \
      format "Rover power-on: navigation at the origin, parked"

  }

}
