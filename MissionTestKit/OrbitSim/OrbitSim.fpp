module MissionTestKit {

  @ Simulated 3U CubeSat in orbit around Mars: orbit with the oblateness of Mars (J2), Mars turning under
  @ it, the shadow of Mars, rigid body attitude with three reaction wheels and cold gas thrusters for the
  @ momentum dumps, gravity gradient and solar pressure torques, solar panels and battery, and the sensors
  @ of the attitude software (gyros, star tracker, coarse sun sensors, orbit from the ground) with noise,
  @ bias and faults. The camera looks along the body axis +Z, the solar panels face +X, the star tracker
  @ looks along -Y. The orbit can be accelerated (TIME_WARP): the attitude is always simulated in real time.
  passive component OrbitSim {

    # ----------------------------------------------------------------------
    # General ports
    # ----------------------------------------------------------------------

    @ Vehicle interface: torques in, sensor measurements out
    guarded input port step: MissionTestKit.SatStep

    # ----------------------------------------------------------------------
    # Special ports
    # ----------------------------------------------------------------------

    time get port timeCaller

    param get port prmGetOut

    param set port prmSetOut

    import Fw.Command
    import Fw.Event
    import Fw.Channel

    # ----------------------------------------------------------------------
    # Commands (simulation control and fault injection)
    # ----------------------------------------------------------------------

    @ Back to the start of the orbit, battery full, propellant full, the rotation of the deployment
    guarded command SIM_RESET

    @ Freeze the simulated world
    guarded command SIM_PAUSE

    @ Resume the simulated world after SIM_PAUSE
    guarded command SIM_RESUME

    @ Force the battery state of charge (fault injection)
    guarded command SIM_SET_BATTERY(
                                     level: F32 @< Battery level [%], 0 to 100
                                   )

    @ Fail or repair a sensor (fault injection)
    guarded command SIM_SENSOR_FAULT(
                                      sensor: MissionTestKit.SatSensor @< The sensor
                                      failed: bool @< True: no measurement; false: back to normal
                                    )

    @ Spin the CubeSat (a collision with debris, a thruster stuck for a moment)
    guarded command SIM_TUMBLE(
                                rate: F32 @< Rate about a skewed axis [deg/s], 0 to 30
                              )

    # ----------------------------------------------------------------------
    # Parameters: orbit
    # ----------------------------------------------------------------------

    @ Height of the circular orbit at the start [km]
    param ORBIT_ALTITUDE: F32 default 400.0

    @ Inclination of the orbit [deg] (93: a polar orbit, over the whole planet)
    param INCLINATION: F32 default 93.0

    @ Longitude of the ascending node from the direction of the Sun [deg] (0: the Sun lies in the orbit
    @ plane, the orbit crosses the shadow of Mars each revolution; 90: a dawn-dusk orbit, always in sunlight)
    param ASCENDING_NODE: F32 default 0.0

    @ Position along the orbit at the start [deg from the ascending node]
    param START_ANOMALY: F32 default 0.0

    @ The orbit runs this many times faster than real time (the attitude stays real time)
    param TIME_WARP: F32 default 1.0

    # ----------------------------------------------------------------------
    # Parameters: vehicle (3U CubeSat)
    # ----------------------------------------------------------------------

    @ Moment of inertia about the body axis X [kg m^2]
    param INERTIA_X: F32 default 0.035

    @ Moment of inertia about the body axis Y [kg m^2]
    param INERTIA_Y: F32 default 0.035

    @ Moment of inertia about the body axis Z (the long axis) [kg m^2]
    param INERTIA_Z: F32 default 0.008

    @ Highest torque of a reaction wheel [N m]
    param WHEEL_MAX_TORQUE: F32 default 0.002

    @ Highest angular momentum of a reaction wheel [N m s] (above it the wheel is saturated)
    param WHEEL_MAX_MOMENTUM: F32 default 0.01

    @ Highest torque of the cold gas thrusters [N m]
    param THRUSTER_TORQUE: F32 default 0.001

    @ Propellant used per unit of angular impulse [% per N m s]
    param PROPELLANT_PER_IMPULSE: F32 default 20.0

    @ Solar pressure torque in sunlight, about the body axis Y [N m]
    param DISTURBANCE_TORQUE: F32 default 0.000002

    @ Rotation at the deployment and after a reset [deg/s]
    param START_RATE: F32 default 4.0

    # ----------------------------------------------------------------------
    # Parameters: power
    # ----------------------------------------------------------------------

    @ Area of the solar panels (deployed, facing +X) [m^2]
    param SOLAR_PANEL_AREA: F32 default 0.09

    @ Efficiency of the solar cells
    param SOLAR_EFFICIENCY: F32 default 0.28

    @ Sunlight at Mars [W/m^2]
    param SOLAR_FLUX: F32 default 590.0

    @ Power of the avionics, always on [W]
    param AVIONICS_POWER: F32 default 4.0

    @ Power of the wheels at the highest torque [W]
    param WHEEL_POWER: F32 default 2.0

    @ Battery energy [Wh]
    param BATTERY_CAPACITY: F32 default 40.0

    # ----------------------------------------------------------------------
    # Parameters: sensors
    # ----------------------------------------------------------------------

    @ Gyro bias at the power-on (standard deviation) [deg/s]
    param GYRO_BIAS: F32 default 0.02

    @ Gyro noise per sample [deg/s]
    param GYRO_NOISE: F32 default 0.005

    @ Star tracker noise [deg]
    param STAR_NOISE: F32 default 0.01

    @ No star tracker solution with the Sun closer than this to its boresight [deg]
    param STAR_SUN_EXCLUSION: F32 default 35.0

    @ No star tracker solution above this rate [deg/s]
    param STAR_MAX_RATE: F32 default 1.0

    @ Sun sensor noise [deg]
    param SUN_SENSOR_NOISE: F32 default 1.0

    @ Error of the orbit known from the ground [m]
    param EPHEMERIS_NOISE: F32 default 50.0

    @ Seed of the sensor noise and of the biases
    param NOISE_SEED: U32 default 7

    # ----------------------------------------------------------------------
    # Telemetry
    # ----------------------------------------------------------------------

    @ Simulation time (orbit time) [s]
    telemetry SimTime: F64 format "{.1f}"

    @ Height above the surface [km]
    telemetry Altitude: F32 format "{.1f}"

    @ Latitude under the CubeSat [deg]
    telemetry Latitude: F32 format "{.2f}"

    @ East longitude under the CubeSat [deg]
    telemetry Longitude: F32 format "{.2f}"

    @ Orbital speed [km/s]
    telemetry Speed: F32 format "{.3f}"

    @ Inertial position X (towards the Sun) [km]
    telemetry PosX: F32 format "{.1f}"

    @ Inertial position Y [km]
    telemetry PosY: F32 format "{.1f}"

    @ Inertial position Z (spin axis of Mars) [km]
    telemetry PosZ: F32 format "{.1f}"

    @ True attitude, quaternion w
    telemetry QuatW: F32 format "{.4f}"

    @ True attitude, quaternion x
    telemetry QuatX: F32 format "{.4f}"

    @ True attitude, quaternion y
    telemetry QuatY: F32 format "{.4f}"

    @ True attitude, quaternion z
    telemetry QuatZ: F32 format "{.4f}"

    @ True body rate [deg/s]
    telemetry BodyRate: F32 format "{.3f}"

    @ Angle of the camera (+Z) from the nadir [deg]
    telemetry OffNadir: F32 format "{.2f}"

    @ Angle of the solar panels (+X) from the Sun [deg]
    telemetry SunAngle: F32 format "{.1f}"

    @ In the shadow of Mars
    telemetry InEclipse: bool

    @ Power of the solar panels [W]
    telemetry SolarPower: F32 format "{.1f}"

    @ Power drawn [W]
    telemetry Power: F32 format "{.1f}"

    @ Battery state of charge [%]
    telemetry Battery: F32 format "{.1f}"

    @ Largest wheel momentum, share of the highest [%]
    telemetry WheelMomentum: F32 format "{.0f}"

    @ Propellant left [%]
    telemetry Propellant: F32 format "{.1f}"

    @ Pictures taken
    telemetry ImageCount: U32

    @ The world is frozen
    telemetry Paused: bool

    # ----------------------------------------------------------------------
    # Events
    # ----------------------------------------------------------------------

    @ Simulation reset
    event SimReset \
      severity activity high \
      format "CubeSat simulation reset: start of the orbit, battery and propellant full"

    @ World frozen
    event SimPaused \
      severity activity high \
      format "CubeSat world frozen"

    @ World resumed
    event SimResumed \
      severity activity high \
      format "CubeSat world resumed"

    @ Battery forced
    event BatteryForced(
                         level: F32 @< Battery level [%]
                       ) \
      severity activity high \
      format "CubeSat battery forced to {.1f}%"

    @ Sensor fault injected or repaired
    event SensorFaultSet(
                          sensor: MissionTestKit.SatSensor @< The sensor
                          failed: bool @< Failed or repaired
                        ) \
      severity warning low \
      format "CubeSat sensor {}: failed {}"

    @ Spun by command
    event Tumbled(
                   rate: F32 @< Rate [deg/s]
                 ) \
      severity warning low \
      format "CubeSat spun at {.1f} deg/s"

    @ Into the shadow of Mars
    event EclipseEntered \
      severity activity low \
      format "Eclipse: in the shadow of Mars"

    @ Out of the shadow of Mars
    event EclipseExited \
      severity activity low \
      format "Eclipse over: in sunlight"

    @ A picture of the surface
    event ImageTaken(
                      latitude: F32 @< Latitude of the center of the picture [deg]
                      longitude: F32 @< East longitude [deg]
                      offNadir: F32 @< Angle of the camera from the nadir [deg]
                    ) \
      severity activity high \
      format "Picture of Mars centered at {.2f} N, {.2f} E ({.1f} deg off nadir)"

    @ A picture taken with the camera not looking at Mars
    event ImageMissed \
      severity warning low \
      format "Picture taken with the camera not looking at Mars: black sky"

    @ A reaction wheel reached its highest momentum
    event WheelSaturated(
                          axis: U8 @< Axis 0 (X), 1 (Y), 2 (Z)
                        ) \
      severity warning low \
      format "Reaction wheel {} saturated: no more torque in that direction"

    @ The propellant is used up
    event PropellantEmpty \
      severity warning high \
      format "CubeSat propellant used up: no more momentum dumps"

    @ The battery is empty
    event BatteryEmpty \
      severity warning high \
      format "CubeSat battery empty: wheels and camera off"

    @ Invalid command argument
    event InvalidArgument(
                           value: F32 @< The value refused
                         ) \
      severity warning low \
      format "CubeSat simulation: invalid argument {.2f}"

  }

}
