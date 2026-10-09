module MissionTestKit {

  # The flight modes (MissionTestKit.FlightMode) are defined with the vehicle interface in Ports/HeliPorts.fpp

  @ Flight software of the Mars helicopter: navigation filter (IMU, rangefinder and
  @ visual odometry, gyro bias estimation), flight mode logic, terrain-following height
  @ controller, waypoint navigation with wind compensation, attitude controller with
  @ integral action (roll, pitch, heading), sensor fault detection and safety checks
  queued component FlightCtrl {

    # ----------------------------------------------------------------------
    # General ports
    # ----------------------------------------------------------------------

    @ Rate group input: runs the control loop
    sync input port schedIn: Svc.Sched

    @ Vehicle interface: applies rotor thrust and body torques, returns the sensor measurements
    output port stepOut: MissionTestKit.HeliStep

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

    @ Take off and climb to the given height above the terrain
    async command TAKEOFF(
                           altitude: F32 @< Target height above the terrain [m]
                         )

    @ Change the target height above the terrain while flying
    async command GOTO_ALTITUDE(
                                 altitude: F32 @< Target height above the terrain [m]
                               )

    @ Fly to a position keeping the target height above the terrain
    async command GOTO_POSITION(
                                 x: F32 @< East position [m]
                                 y: F32 @< North position [m]
                               )

    @ Fly back to the takeoff point and land there
    async command RETURN_HOME

    @ Land at the current position
    async command LAND

    @ Append a point to the route (the route is flown with ROUTE_START)
    async command ROUTE_ADD(
                             x: F32 @< East position [m]
                             y: F32 @< North position [m]
                             altitude: F32 @< Height above the terrain on the way to this point [m]
                           )

    @ Delete the route (a route in progress stops: the vehicle hovers where it is)
    async command ROUTE_CLEAR

    @ Fly the route, point after point, then hover at the last point
    async command ROUTE_START

    @ What to do at the last point added to the route, before flying on (planned on the ground, like the
    @ flights of Ingenuity): hover, turn in place, take a picture, land there
    async command ROUTE_POINT_ACTION(
                                      kind: MissionTestKit.RouteAction @< The action
                                      value: F32 @< HOLD: seconds; LOOK_AROUND: degrees (0 = a full turn); else unused
                                    )

    @ Take a picture with the color camera now (on the ground or in flight)
    async command TAKE_PHOTO

    @ Heading given by the ground team before a flight, on the ground only (vehicles without a sun sensor,
    @ like Ingenuity: the team computed it from the pictures and the position of the sun)
    async command SET_HEADING(
                               heading: F32 @< Heading, counterclockwise from east [deg]
                             )

    # ----------------------------------------------------------------------
    # Parameters
    # ----------------------------------------------------------------------

    @ Maximum allowed height above the terrain [m] (Ingenuity record: 24 m)
    param MAX_ALTITUDE: F32 default 24.0

    @ Maximum climb rate [m/s]
    param CLIMB_RATE: F32 default 1.5

    @ Maximum descent rate [m/s]
    param DESCENT_RATE: F32 default 1.0

    @ Descent rate during the final landing approach [m/s]
    param LANDING_SPEED: F32 default 0.5

    @ Height below which the final landing approach starts [m]
    param FLARE_ALTITUDE: F32 default 2.0

    @ Battery level that triggers an emergency landing [%]
    param BATTERY_RESERVE: F32 default 25.0

    @ Behavior below the battery reserve in flight: 0 = land here; 1 = fly back home and land there (above
    @ BATTERY_CRITICAL only: below it the vehicle lands wherever it is)
    param LOW_BATTERY_ACTION: U8 default 0

    @ Battery level below which the vehicle always lands at once, even on its way home [%]
    param BATTERY_CRITICAL: F32 default 12.0

    @ Vehicle mass used by the controller [kg]
    param VEHICLE_MASS: F32 default 1.8

    @ Height loop gain [1/s]
    param ALT_GAIN: F32 default 0.8

    @ Vertical speed loop gain [1/s]
    param VEL_GAIN: F32 default 3.0

    @ Horizontal cruise speed [m/s]
    param CRUISE_SPEED: F32 default 2.0

    @ Position loop gain [1/s]
    param POS_GAIN: F32 default 0.6

    @ Horizontal speed loop gain [1/s]
    param HVEL_GAIN: F32 default 1.5

    @ Half size of the square flight area centered on the pad [m]
    param GEOFENCE: F32 default 90.0

    @ Minimum height above the terrain to start a horizontal flight [m]
    param MIN_CRUISE_AGL: F32 default 3.0

    @ Integral gain of the horizontal speed loop, compensates the wind [1/s^2]
    param HVEL_INT_GAIN: F32 default 0.3

    @ Roll and pitch angle gain [1/s^2]
    param ATT_GAIN: F32 default 16.0

    @ Roll and pitch rate gain [1/s]
    param RATE_GAIN: F32 default 7.2

    @ Heading angle gain [1/s^2]
    param YAW_GAIN: F32 default 4.0

    @ Heading rate gain [1/s]
    param YAW_RATE_GAIN: F32 default 4.0

    @ Roll and pitch inertia used by the controller [kg m^2]
    param VEHICLE_INERTIA_XY: F32 default 0.035

    @ Yaw inertia used by the controller [kg m^2]
    param VEHICLE_INERTIA_Z: F32 default 0.045

    @ The rangefinder without valid data for longer than this is declared lost [s]
    param SENSOR_TIMEOUT: F32 default 0.5

    @ The visual odometry without a valid solution for longer than this is declared lost [s];
    @ shorter gaps are bridged by the navigation filter (IMU dead reckoning)
    param NAV_TIMEOUT: F32 default 3.0

    @ Descent rate of an emergency landing without the camera, down to the flare height [m/s]
    @ (the horizontal drift of the dead reckoning grows with time)
    param BLIND_DESCENT_RATE: F32 default 1.5

    @ Descent speed of a landing without the rangefinder [m/s]: the thrust is fixed below the hover thrust
    @ (the descent does not depend on the drifting vertical speed estimate), at the value that gives this
    @ speed in the air of the world (rotor inflow damping, see the performance model)
    param BLIND_DESCENT_SPEED: F32 default 0.9

    @ Below this height a navigation camera dropout is expected (rotor dust) and tolerated [m]
    param NAV_MIN_AGL: F32 default 2.0

    @ Surface gravity used until the accelerometers have measured it on the pad [m/s^2] (Mars 3.721).
    @ The world does not need to be told: at rest the accelerometers measure its gravity
    param GRAVITY: F32 default 3.721

    @ Air density loaded from the ground for the performance model [kg/m^3] (Jezero at the mean temperature:
    @ 720 Pa, 220 K). Used when AUTO_ADAPT is 0 or the vehicle has no air data sensors
    param AIR_DENSITY: F32 default 0.0173

    @ 1: the gravity measured on the pad and the air density of the air data sensors set the performance
    @ model (the vehicle adapts by itself). 0: the GRAVITY and AIR_DENSITY loaded from the ground are used,
    @ as on Ingenuity, whose team updated them for the season; the measured values only raise a warning
    @ at the takeoff when they differ (ParameterMismatch)
    param AUTO_ADAPT: U8 default 1

    # ----------------------------------------------------------------------
    # Vehicle model (the same vehicle as the simulator's): with the gravity measured on the pad and the
    # air density of the air data sensors it gives the performance in any world (hover rotor speed,
    # thrust margin, largest wind, tilt and blind landing thrust)
    # ----------------------------------------------------------------------

    @ Radius of each rotor [m]
    param ROTOR_RADIUS: F32 default 0.605

    @ Rotors: 2 = coaxial pair (the lower rotor loses COAXIAL_LOSS in the wake of the upper one), 4 = quadcopter
    param ROTOR_COUNT: U8 default 2

    @ Thrust coefficient: T = C_T * rho * A * (Omega R)^2, A the total disk area of the two rotors
    param THRUST_COEFF: F32 default 0.0085

    @ Thrust lost by the lower rotor in the wake of the upper one
    param COAXIAL_LOSS: F32 default 0.15

    @ Highest rotor speed [rpm]
    param MAX_ROTOR_RPM: F32 default 2800.0

    @ Rotor H-force from blade flapping: horizontal force = k * T * v / (Omega R)
    param ROTOR_DRAG_COEFF: F32 default 1.0

    @ Height of the rotor hubs above the center of mass [m] (the H-force there pitches the vehicle)
    param FLAP_MOMENT_ARM: F32 default 0.3

    @ The takeoff is aborted if the vehicle is still on the ground after this time [s]
    param TAKEOFF_TIMEOUT: F32 default 8.0

    @ Integral gain of the attitude controller (removes steady torques: rotor flapping, imbalance) [1/s^3]
    param ATT_INT_GAIN: F32 default 6.0

    @ Navigation filter: visual odometry velocity correction per solution [0..1]
    param NAV_VEL_GAIN: F32 default 0.15

    @ Navigation filter: visual odometry position correction per solution [0..1]
    param NAV_POS_GAIN: F32 default 0.2

    @ Navigation filter: tilt correction per solution from the velocity error [rad per (m/s / g)]
    param NAV_TILT_GAIN: F32 default 0.06

    @ Navigation filter: gyro bias correction per solution from the tilt error [1/s]
    param NAV_BIAS_GAIN: F32 default 0.001

    @ Navigation filter: heading correction per solution [0..1]
    param NAV_HEADING_GAIN: F32 default 0.1

    @ Navigation filter: rangefinder height correction per control step [0..1]
    param NAV_HEIGHT_GAIN: F32 default 0.08

    @ Navigation filter: rangefinder vertical speed correction [1/s^2]
    param NAV_CLIMB_GAIN: F32 default 7.5

    @ Height of the rangefinder above the bottom of the landing gear [m]: the slant range is measured
    @ from there, so the tilt correction applies to the range plus this height
    param RANGEFINDER_HEIGHT: F32 default 0.235

    @ Navigation filter: time constant of the leveling and of the gyro bias calibration on the ground [s];
    @ the takeoff waits 3 time constants (95% convergence)
    param NAV_CALIBRATION_TIME: F32 default 1.5

    @ Navigation filter: gain of the vertical accelerometer bias estimate from the rangefinder [1/s^3]
    param NAV_ACCEL_BIAS_GAIN: F32 default 0.5

    @ Largest tilt the attitude controller may command [rad]
    param MAX_TILT: F32 default 0.5

    @ Largest thrust reduction below the hover thrust, as a fraction of it: with idle rotors there is no
    @ attitude control authority (matters at low gravity)
    param MIN_THRUST_DROP: F32 default 0.7

    @ Maximum control torque of the vehicle per newton of thrust [N m/N] (the cyclic tilts the thrust)
    param CONTROL_TORQUE_ARM: F32 default 0.06

    @ Limit of each attitude integrator, as a share of the control torque at the hover thrust: the
    @ integrators hold the steady torques (rotor flapping in the wind grows with the thrust, so does the
    @ limit, on any world). 0.375 = 0.15 N m on Mars
    param MAX_INTEGRAL_SHARE: F32 default 0.375

    @ Height below which a landing is in its final approach: tilt limited to what the wind needs [m]
    param FINAL_APPROACH_HEIGHT: F32 default 1.5

    @ Tilt allowed in the final approach above the one the wind needs [rad]
    param FINAL_APPROACH_TILT: F32 default 0.05

    @ Height error under which the target height is considered reached [m]
    param ALTITUDE_TOLERANCE: F32 default 0.15

    @ Vertical speed under which the vehicle is considered steady [m/s]
    param SPEED_TOLERANCE: F32 default 0.15

    @ Distance under which a waypoint is considered reached [m]
    param POSITION_TOLERANCE: F32 default 0.3

    @ Horizontal speed under which the vehicle is considered stopped at a waypoint [m/s]
    param HSPEED_TOLERANCE: F32 default 0.2

    @ Navigation camera lost while flying: time spent searching for ground features before an emergency
    @ landing [s] (0: no search, land at once). Without the camera the velocity estimate drifts by about
    @ 0.07 m/s every second (accelerometer errors): a long search ends with a landing sliding sideways
    param NAV_SEARCH_TIME: F32 default 8.0

    @ Height change during the search [m]: negative = lower, where the camera resolves the small details of
    @ the ground (never below MIN_CRUISE_AGL); positive = higher, a wider view
    param NAV_SEARCH_CLIMB: F32 default -1.5

    @ Size of the figure-eight flown during the search (dead reckoning) [m]
    param NAV_SEARCH_RADIUS: F32 default 3.0

    @ Period of the figure-eight flown during the search [s] (slow: gentle accelerations keep the dead
    @ reckoning accurate)
    param NAV_SEARCH_PERIOD: F32 default 20.0

    @ Final descent rate of a landing without the navigation camera [m/s]: slower, the vehicle touches
    @ down level even if it cannot see where it lands; not too slow, the sideways drift grows with time
    param BLIND_LANDING_SPEED: F32 default 0.4

    @ Navigation camera lost while flying: 0 = search for ground features where the vehicle is, then land;
    @ 1 = first fly back (dead reckoning) to the last point where the camera saw the ground well, and
    @ hover there as soon as it sees it again (e.g. out of a sand field); the search follows if it does not;
    @ 2 = land at once, where the vehicle is (no search)
    param NAV_LOST_ACTION: U8 default 0

    @ Speed of the flight back to the last point where the camera saw the ground [m/s] (slow: gentle
    @ accelerations keep the dead reckoning accurate)
    param NAV_RETURN_SPEED: F32 default 1.0

    @ Farthest flight back without the camera [m]: farther away the dead reckoning is too inaccurate, the
    @ vehicle searches where it is instead
    param NAV_RETURN_MAX_DISTANCE: F32 default 20.0

    @ The flight back goes this far beyond the last point where the camera saw the ground [m]: that point is
    @ at the edge of the poor ground, where the camera comes and goes
    param NAV_RETURN_MARGIN: F32 default 2.0

    @ Turn rate of the LOOK_AROUND action of a route point [deg/s]
    param LOOK_AROUND_RATE: F32 default 30.0

    @ PHOTO action of a route point: steady hover before the picture [s] (no motion blur)
    param PHOTO_SETTLE_TIME: F32 default 1.5

    # ----------------------------------------------------------------------
    # Telemetry
    # ----------------------------------------------------------------------

    @ Current flight mode
    telemetry Mode: MissionTestKit.FlightMode

    @ Target height above the terrain [m]
    telemetry TargetAltitude: F32 format "{.2f}"

    @ Estimated height above the terrain (rangefinder and accelerometers) [m]
    telemetry MeasuredAgl: F32 format "{.2f}"

    @ Estimated east position [m]
    telemetry PositionX: F32 format "{.2f}"

    @ Estimated north position [m]
    telemetry PositionY: F32 format "{.2f}"

    @ Target east position [m]
    telemetry TargetX: F32 format "{.2f}"

    @ Target north position [m]
    telemetry TargetY: F32 format "{.2f}"

    @ Horizontal distance to the target position [m]
    telemetry DistanceToTarget: F32 format "{.2f}"

    @ Thrust commanded to the rotors [N]
    telemetry ThrustCmd: F32 format "{.2f}"

    @ Duration of the current or last flight [s]
    telemetry FlightTime: F32 format "{.1f}"

    @ Maximum height above the terrain of the current or last flight [m]
    telemetry FlightMaxAltitude: F32 format "{.2f}"

    @ Horizontal distance flown in the current or last flight [m]
    telemetry FlightDistance: F32 format "{.1f}"

    @ Number of completed flights
    telemetry FlightCount: U32

    @ Estimated roll angle [deg]
    telemetry Roll: F32 format "{.2f}"

    @ Estimated pitch angle [deg]
    telemetry Pitch: F32 format "{.2f}"

    @ Estimated heading, counterclockwise from east [deg]
    telemetry Heading: F32 format "{.2f}"

    @ Roll angle commanded by the attitude controller [deg]
    telemetry RollCmd: F32 format "{.2f}"

    @ Pitch angle commanded by the attitude controller [deg]
    telemetry PitchCmd: F32 format "{.2f}"

    @ Horizontal acceleration held by the integral term to fight the wind [m/s^2]
    telemetry WindCompensation: F32 format "{.3f}"

    # Performance in the current world (gravity measured on the pad, air density from the air data)

    @ Gravity measured by the accelerometers on the pad [m/s^2] (GRAVITY until measured)
    telemetry MeasuredGravity: F32 format "{.3f}"

    @ Air density used by the performance model [kg/m^3]: from the air data sensors (AUTO_ADAPT 1 and a
    @ vehicle that has them) or the AIR_DENSITY loaded from the ground
    telemetry AirDensity: F32 format "{.4f}"

    @ Rotor speed needed to hover [rpm] (0: no air)
    telemetry HoverRpm: F32 format "{.0f}"

    @ Largest thrust over the weight (thrust margin; 0: no air)
    telemetry ThrustMargin: F32 format "{.2f}"

    @ Largest air speed at which the attitude can be held [m/s] (blade flapping torque against the control
    @ torque; 0: no limit, no air)
    telemetry MaxAirspeed: F32 format "{.1f}"

    @ Largest horizontal acceleration the controller commands (tilt and thrust margin) [m/s^2]
    telemetry MaxTiltAccel: F32 format "{.2f}"

    @ Thrust of a landing without the rangefinder, over the hover thrust
    telemetry BlindThrustRatio: F32 format "{.3f}"

    @ Rangefinder data valid
    telemetry RangeValid: bool

    @ Visual odometry data valid
    telemetry NavValid: bool

    @ Ground features tracked by the visual odometry
    telemetry NavFeatures: U32

    @ Estimated vertical speed [m/s]
    telemetry VerticalSpeed: F32 format "{.2f}"

    @ Estimated roll gyro bias [deg/s]
    telemetry GyroBiasX: F32 format "{.4f}"

    @ Estimated pitch gyro bias [deg/s]
    telemetry GyroBiasY: F32 format "{.4f}"

    @ Estimated yaw gyro bias [deg/s]
    telemetry GyroBiasZ: F32 format "{.4f}"

    @ Points of the route
    telemetry RouteLength: U32

    @ Point of the route being flown to (1 = first, 0 = no route in progress)
    telemetry RouteIndex: U32

    @ Searching for ground features after the loss of the navigation camera
    telemetry NavSearching: bool

    @ Flying back to the last point where the camera saw the ground (NAV_LOST_ACTION 1)
    telemetry NavReturning: bool

    @ Action in progress at a point of the route (NONE: none)
    telemetry RouteActionNow: MissionTestKit.RouteAction

    @ Pictures taken with the color camera since the power-on
    telemetry PhotoCount: U32

    # ----------------------------------------------------------------------
    # Events
    # ----------------------------------------------------------------------

    @ Flight mode changed
    event ModeChanged(
                       previous: MissionTestKit.FlightMode @< Previous mode
                       current: MissionTestKit.FlightMode @< New mode
                     ) \
      severity activity low \
      format "Flight mode {} -> {}"

    @ Takeoff started
    event TakeoffStarted(
                          target: F32 @< Target height [m]
                        ) \
      severity activity high \
      format "Takeoff: climbing to {.2f} m above the terrain"

    @ New target height accepted
    event NewTargetAltitude(
                             target: F32 @< Target height [m]
                           ) \
      severity activity high \
      format "New target height {.2f} m"

    @ Target height reached, now hovering
    event AltitudeReached(
                           altitude: F32 @< Measured height [m]
                         ) \
      severity activity high \
      format "Target reached, hovering at {.2f} m above the terrain"

    @ Waypoint accepted
    event WaypointAccepted(
                            x: F32 @< East position [m]
                            y: F32 @< North position [m]
                            distance: F32 @< Distance from the current position [m]
                          ) \
      severity activity high \
      format "Flying to ({.1f}, {.1f}), {.1f} m away"

    @ Waypoint reached, now hovering
    event WaypointReached(
                           x: F32 @< East position [m]
                           y: F32 @< North position [m]
                         ) \
      severity activity high \
      format "Waypoint ({.1f}, {.1f}) reached"

    @ Returning to the takeoff point
    event ReturningHome(
                         x: F32 @< Home east position [m]
                         y: F32 @< Home north position [m]
                       ) \
      severity activity high \
      format "Returning home to ({.1f}, {.1f})"

    @ Landing started
    event LandingStarted(
                          altitude: F32 @< Height at the start of the landing [m]
                        ) \
      severity activity high \
      format "Landing from {.2f} m"

    @ Flight completed
    event Landed(
                  flightTime: F32 @< Flight duration [s]
                  maxAltitude: F32 @< Maximum height reached [m]
                  distance: F32 @< Horizontal distance flown [m]
                ) \
      severity activity high \
      format "Landed: flight time {.1f} s, max height {.2f} m, distance {.1f} m"

    @ Requested height outside the allowed envelope
    event AltitudeOutOfRange(
                              requested: F32 @< Requested height [m]
                              limit: F32 @< Maximum allowed height [m]
                            ) \
      severity warning low \
      format "Height {.2f} m rejected: allowed range is (0, {.2f}] m"

    @ Requested position outside the geofence
    event GeofenceViolation(
                             x: F32 @< Requested east position [m]
                             y: F32 @< Requested north position [m]
                             limit: F32 @< Geofence half size [m]
                           ) \
      severity warning low \
      format "Position ({.1f}, {.1f}) rejected: outside the geofence of +/-{.1f} m"

    @ Horizontal flight refused because the vehicle flies too low
    event CruiseAltitudeTooLow(
                                target: F32 @< Current target height [m]
                                minimum: F32 @< Minimum cruise height [m]
                              ) \
      severity warning low \
      format "Horizontal flight refused: target height {.2f} m below the minimum {.2f} m"

    @ Command not allowed in the current flight mode
    event CommandRefused(
                          mode: MissionTestKit.FlightMode @< Current flight mode
                        ) \
      severity warning low \
      format "Command refused in mode {}"

    @ Takeoff refused because the battery is too low
    event TakeoffRefusedBattery(
                                 battery: F32 @< Battery level [%]
                                 reserve: F32 @< Required reserve [%]
                               ) \
      severity warning low \
      format "Takeoff refused: battery {.1f}% below reserve {.1f}%"

    @ Battery reserve reached in flight: autonomous landing
    event EmergencyLanding(
                            battery: F32 @< Battery level [%]
                            reserve: F32 @< Battery reserve [%]
                          ) \
      severity warning high \
      format "EMERGENCY LANDING: battery {.1f}% below reserve {.1f}%"

    @ Battery below the reserve with LOW_BATTERY_ACTION 1: the vehicle flies home to land there
    event LowBatteryReturnHome(
                                battery: F32 @< Battery level [%]
                                reserve: F32 @< Battery reserve [%]
                                distance: F32 @< Distance to home [m]
                              ) \
      severity warning high \
      format "LOW BATTERY: {.1f}% below reserve {.1f}%, flying home ({.0f} m) to land there"

    @ Takeoff refused because a navigation sensor has no valid data
    event TakeoffRefusedSensor(
                                sensor: MissionTestKit.SensorId @< Sensor without valid data
                              ) \
      severity warning low \
      format "Takeoff refused: sensor {} has no valid data"

    @ A sensor stopped providing valid data in flight
    event SensorLost(
                      sensor: MissionTestKit.SensorId @< Lost sensor
                    ) \
      severity warning high \
      format "Sensor {} lost"

    @ A lost sensor provides valid data again
    event SensorRecovered(
                           sensor: MissionTestKit.SensorId @< Recovered sensor
                         ) \
      severity activity high \
      format "Sensor {} recovered"

    @ Sensor lost in flight: autonomous landing
    event SensorEmergencyLanding(
                                  sensor: MissionTestKit.SensorId @< Lost sensor
                                ) \
      severity warning high \
      format "EMERGENCY LANDING: sensor {} lost"

    @ The rotors could not lift the vehicle: takeoff aborted, rotors stopped
    event TakeoffAborted(
                          elapsed: F32 @< Time spent trying to lift off [s]
                        ) \
      severity warning high \
      format "Takeoff aborted: still on the ground after {.1f} s (not enough thrust)"

    @ Vehicle lost
    event VehicleLost \
      severity warning high \
      format "Vehicle lost: destructive contact with the terrain"

    @ Vehicle available again after a simulation reset
    event VehicleRecovered \
      severity activity high \
      format "Vehicle recovered and ready on the ground"

    @ Point appended to the route
    event RoutePointAdded(
                           index: U32 @< Position in the route (1 = first)
                           x: F32 @< East position [m]
                           y: F32 @< North position [m]
                           altitude: F32 @< Height above the terrain [m]
                         ) \
      severity activity high \
      format "Route point {}: ({.1f}, {.1f}) at {.1f} m"

    @ The route cannot take more points
    event RouteFull(
                     capacity: U32 @< Maximum number of points
                   ) \
      severity warning low \
      format "Route full: at most {} points"

    @ Route deleted
    event RouteCleared \
      severity activity high \
      format "Route deleted"

    @ Route started
    event RouteStarted(
                        points: U32 @< Points of the route
                      ) \
      severity activity high \
      format "Flying the route: {} points"

    @ Flying to the next point of the route
    event RouteLegStarted(
                           index: U32 @< Position in the route (1 = first)
                           x: F32 @< East position [m]
                           y: F32 @< North position [m]
                           altitude: F32 @< Height above the terrain [m]
                         ) \
      severity activity high \
      format "Route point {}: flying to ({.1f}, {.1f}) at {.1f} m"

    @ Last point of the route reached, now hovering
    event RouteCompleted(
                          points: U32 @< Points of the route
                        ) \
      severity activity high \
      format "Route completed: {} points"

    @ Route interrupted (operator command, emergency)
    event RouteAbandoned(
                          index: U32 @< Point being flown to
                        ) \
      severity warning low \
      format "Route abandoned on the way to point {}"

    @ ROUTE_START refused: no points
    event RouteEmpty \
      severity warning low \
      format "Route start refused: the route has no points"

    @ Navigation camera lost in flight: the vehicle climbs and flies a small figure-eight to find ground features
    event NavSearchStarted(
                            altitude: F32 @< Height of the search [m]
                          ) \
      severity warning low \
      format "Navigation camera lost: searching for ground features at {.1f} m"

    @ Ground features found again: the flight resumes
    event NavSearchSucceeded(
                              elapsed: F32 @< Duration of the search [s]
                            ) \
      severity activity high \
      format "Ground features found again after {.1f} s: flight resumed"

    @ No ground features found: emergency landing
    event NavSearchFailed(
                           elapsed: F32 @< Duration of the search [s]
                         ) \
      severity warning high \
      format "No ground features found in {.1f} s"

    @ Navigation camera lost in flight: the vehicle flies back to the last point where it saw the ground
    event NavReturnStarted(
                            distance: F32 @< Distance to that point [m]
                          ) \
      severity warning low \
      format "Navigation camera lost: flying back {.1f} m to the last point where the ground was visible"

    @ Ground features found again on the way back: the vehicle hovers there, the route is abandoned
    event NavReturnSucceeded(
                              elapsed: F32 @< Duration of the flight back [s]
                            ) \
      severity activity high \
      format "Ground visible again after {.1f} s on the way back: hovering, waiting for a command"

    @ Back at the last good point (or out of time) without ground features: the search follows
    event NavReturnFailed(
                           elapsed: F32 @< Duration of the flight back [s]
                         ) \
      severity warning low \
      format "No ground features after {.1f} s on the way back: searching where the vehicle is"

    @ Action planned at a point of the route
    event RouteActionSet(
                          index: U32 @< Point of the route (1 = first)
                          kind: MissionTestKit.RouteAction @< The action
                          value: F32 @< Its value (seconds or degrees)
                        ) \
      severity activity high \
      format "Route point {}: action {} ({.1f})"

    @ ROUTE_POINT_ACTION refused (no point yet, route in flight, value out of range)
    event RouteActionRefused(
                              kind: MissionTestKit.RouteAction @< The action
                              value: F32 @< Its value
                            ) \
      severity warning low \
      format "Route action {} ({.1f}) refused: add a point first, not while the route is flown, hold up to 120 s"

    @ The vehicle reached a point of the route and starts its action
    event RouteActionStarted(
                              index: U32 @< Point of the route (1 = first)
                              kind: MissionTestKit.RouteAction @< The action
                            ) \
      severity activity high \
      format "Route point {}: {} started"

    @ The action of a point of the route is done: on to the next point
    event RouteActionDone(
                           index: U32 @< Point of the route (1 = first)
                           kind: MissionTestKit.RouteAction @< The action
                         ) \
      severity activity high \
      format "Route point {}: {} done"

    @ A picture requested from the color camera
    event PhotoRequested(
                          count: U32 @< Pictures since the power-on
                        ) \
      severity activity high \
      format "Color camera: picture {} requested"

    @ Heading given by the ground team
    event HeadingSet(
                      heading: F32 @< Heading, counterclockwise from east [deg]
                    ) \
      severity activity high \
      format "Heading set from the ground: {.1f} deg"

    @ A value measured on board differs from the one loaded from the ground (AUTO_ADAPT 0): the
    @ performance model uses the loaded one
    event ParameterMismatch(
                             quantity: string size 20 @< What differs
                             measured: F32 @< Value measured on board
                             loaded: F32 @< Value loaded from the ground
                           ) \
      severity warning low \
      format "Measured {} {.4f} differs from the value loaded from the ground {.4f}: update the parameters"

  }

}
