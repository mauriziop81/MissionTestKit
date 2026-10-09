module MissionTestKit {

  @ Sensors of the rover that can fail on command
  enum RoverSensor {
    VISUAL_ODOMETRY @< The navigation cameras used for the visual odometry
    HAZCAM @< The hazard cameras in front
  }

  @ Simulated Mars rover (Curiosity-like, simplified): six wheels with skid steering on the procedural
  @ terrain shared with the helicopter (Terrain/), slip and digging in on sand and slopes, rocks that
  @ block the wheels, roll-over beyond the tilt limit, the RTG and the battery, and the sensors of the drive
  @ software (wheel odometry, gyro, accelerometers, visual odometry, hazard cameras, sun sensor), with
  @ noise, bias and faults. Records each drive in the format of the flight recordings.
  passive component RoverSim {

    # ----------------------------------------------------------------------
    # General ports
    # ----------------------------------------------------------------------

    @ Vehicle interface: wheel speeds in, sensor measurements out
    guarded input port step: MissionTestKit.RoverStep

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

    @ Put the rover back at the origin, battery full, a new power-on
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
                                      sensor: MissionTestKit.RoverSensor @< The sensor
                                      failed: bool @< True: no measurement; false: back to normal
                                    )

    @ Place a dome-shaped rock on the terrain (kept until SIM_CLEAR_ROCKS, also across resets)
    guarded command SIM_PLACE_ROCK(
                                    x: F32 @< East position [m]
                                    y: F32 @< North position [m]
                                    radius: F32 @< Base radius [m]
                                    height: F32 @< Height [m]
                                  )

    @ Remove the rocks placed with SIM_PLACE_ROCK
    guarded command SIM_CLEAR_ROCKS

    # ----------------------------------------------------------------------
    # Parameters: vehicle (Curiosity-like)
    # ----------------------------------------------------------------------

    @ Distance between the left and the right wheels [m] (Curiosity: about 2.2 m)
    param TRACK_WIDTH: F32 default 2.2

    @ Length of the rover between the front and the rear wheels [m]
    param WHEELBASE: F32 default 2.0

    @ Highest wheel speed [m/s] (Curiosity: 0.04 m/s; faster here to keep drives and tests short)
    param MAX_WHEEL_SPEED: F32 default 0.15

    @ Ground clearance [m]: a rock higher than this under the front (or the rear) blocks the rover
    param GROUND_CLEARANCE: F32 default 0.6

    @ Tilt beyond which the rover rolls over [deg]
    param ROLLOVER_TILT: F32 default 35.0

    @ Power of the avionics, always on [W]
    param AVIONICS_POWER: F32 default 70.0

    @ Power of the wheel motors at the highest speed on flat ground [W]; climbing costs more
    param DRIVE_POWER: F32 default 150.0

    @ Power of the radioisotope generator, day and night [W] (Curiosity: about 110 W)
    param RTG_POWER: F32 default 110.0

    @ Battery energy [Wh]
    param BATTERY_CAPACITY: F32 default 1600.0

    @ East position of the rover at the reset [m] (its landing site; beside the helicopter pad when they
    @ travel together)
    param START_X: F32 default 0.0

    @ North position of the rover at the reset [m]
    param START_Y: F32 default 0.0

    # ----------------------------------------------------------------------
    # Parameters: wheels on the ground
    # ----------------------------------------------------------------------

    @ Slip of the wheels on firm ground (share of their turn lost)
    param SLIP_FIRM: F32 default 0.03

    @ Slip of the wheels on sand
    param SLIP_SAND: F32 default 0.3

    @ Extra slip per degree of uphill slope
    param SLIP_PER_DEG: F32 default 0.02

    @ On sand, uphill steeper than this the wheels dig in: they turn without moving the rover [deg]
    param SINK_SLOPE: F32 default 12.0

    # ----------------------------------------------------------------------
    # Parameters: sensors
    # ----------------------------------------------------------------------

    @ Gyro bias at the power-on (standard deviation) [rad/s]
    param GYRO_BIAS: F32 default 0.0005

    @ Gyro noise per sample [rad/s]
    param GYRO_NOISE: F32 default 0.0005

    @ Accelerometer noise per sample [m/s^2]
    param ACCEL_NOISE: F32 default 0.01

    @ Wheel odometry noise, relative to the distance turned
    param ODOMETRY_NOISE: F32 default 0.01

    @ Period of the visual odometry solutions [s]
    param VO_PERIOD: F32 default 1.0

    @ Visual odometry error per meter driven [m]
    param VO_NOISE: F32 default 0.01

    @ Ground texture below which the visual odometry finds too few features (smooth sand)
    param VO_MIN_TEXTURE: F32 default 0.12

    @ Range of the hazard cameras [m]
    param HAZCAM_RANGE: F32 default 4.0

    @ Half field of view of the hazard cameras [deg]
    param HAZCAM_HALF_FOV: F32 default 35.0

    @ Rocks lower than this are not hazards (the wheels climb them) [m]
    param HAZARD_ROCK_HEIGHT: F32 default 0.25

    @ Sun sensor: standard deviation of the heading at rest [deg]
    param SUN_SENSOR_NOISE: F32 default 1.0

    @ Seed of the sensor noise and of the biases
    param NOISE_SEED: U32 default 11

    # ----------------------------------------------------------------------
    # Parameters: world (the same terrain as the helicopter for the same values)
    # ----------------------------------------------------------------------

    @ Seed of the procedural terrain
    param TERRAIN_SEED: U32 default 1

    @ Share of the terrain covered by smooth sand
    param TERRAIN_SAND: F32 default 0.03

    @ Number of generated rocks (negative: the number of the seed)
    param TERRAIN_ROCKS: I32 default -1

    @ Scale of the generated rocks
    param TERRAIN_ROCK_SIZE: F32 default 1.0

    @ Surface gravity [m/s^2]
    param GRAVITY: F32 default 3.721

    @ Local solar time at the start [h]
    param START_SOLAR_HOUR: F32 default 12.0

    @ Length of the day [s] (Mars: 88775)
    param DAY_LENGTH: F32 default 88775.0

    @ Dust opacity: above 2 the sun is too dim for the sun sensor
    param DUST_OPACITY: F32 default 0.5

    # ----------------------------------------------------------------------
    # Telemetry
    # ----------------------------------------------------------------------

    @ Simulation time [s]
    telemetry SimTime: F64 format "{.2f}"

    @ True east position [m]
    telemetry PosX: F32 format "{.2f}"

    @ True north position [m]
    telemetry PosY: F32 format "{.2f}"

    @ Height of the ground under the rover [m]
    telemetry Altitude: F32 format "{.2f}"

    @ True heading, counterclockwise from east [deg]
    telemetry Yaw: F32 format "{.1f}"

    @ True roll, right side up positive [deg]
    telemetry Roll: F32 format "{.1f}"

    @ True pitch, nose up positive [deg]
    telemetry Pitch: F32 format "{.1f}"

    @ Speed over the ground [m/s]
    telemetry GroundSpeed: F32 format "{.3f}"

    @ True slip of the wheels (0: none, 1: no motion)
    telemetry Slip: F32 format "{.2f}"

    @ The rover is on sand
    telemetry OnSand: bool

    @ Electrical power drawn [W]
    telemetry Power: F32 format "{.0f}"

    @ Battery state of charge [%]
    telemetry Battery: F32 format "{.1f}"

    @ Distance to the nearest hazard ahead [m] (large: none)
    telemetry HazardRange: F32 format "{.2f}"

    @ Local solar time [h]
    telemetry SolarTime: F32 format "{.2f}"

    @ The world is frozen
    telemetry Paused: bool

    @ The rover rolled over
    telemetry Crashed: bool

    @ Terrain seed in use
    telemetry TerrainSeed: U32

    @ Share of sand of the terrain in use
    telemetry TerrainSand: F32 format "{.2f}"

    @ Generated rocks setting in use
    telemetry TerrainRocks: I32

    @ Rock scale in use
    telemetry TerrainRockSize: F32 format "{.2f}"

    @ Rocks placed by command
    telemetry PlacedRocks: U32

    # ----------------------------------------------------------------------
    # Events
    # ----------------------------------------------------------------------

    @ Simulation reset
    event SimReset \
      severity activity high \
      format "Rover simulation reset: rover at the origin, battery full"

    @ World frozen
    event SimPaused \
      severity activity high \
      format "Rover world frozen"

    @ World resumed
    event SimResumed \
      severity activity high \
      format "Rover world resumed"

    @ Terrain generated
    event TerrainGenerated(
                            seed: U32 @< Terrain seed
                            rocks: U32 @< Number of rocks
                          ) \
      severity activity low \
      format "Rover terrain generated: seed {}, {} rocks"

    @ A rock higher than the ground clearance blocks the rover
    event Blocked(
                   height: F32 @< Height of the rock [m]
                 ) \
      severity warning low \
      format "Rover blocked by a rock {.2f} m high: the wheels spin"

    @ The rover rolled over
    event Rollover(
                    tilt: F32 @< Tilt [deg]
                  ) \
      severity warning high \
      format "ROLL-OVER at {.1f} deg: rover lost"

    @ Battery forced
    event BatteryForced(
                         level: F32 @< Battery level [%]
                       ) \
      severity activity high \
      format "Rover battery forced to {.1f}%"

    @ Sensor fault injected or repaired
    event SensorFaultSet(
                          sensor: MissionTestKit.RoverSensor @< The sensor
                          failed: bool @< Failed or repaired
                        ) \
      severity warning low \
      format "Rover sensor {}: failed {}"

    @ Rock placed
    event RockPlaced(
                      x: F32 @< East position [m]
                      y: F32 @< North position [m]
                      radius: F32 @< Base radius [m]
                      height: F32 @< Height [m]
                    ) \
      severity activity high \
      format "Rock placed at ({.1f}, {.1f}): radius {.1f} m, height {.1f} m"

    @ Placed rocks removed
    event RocksCleared \
      severity activity high \
      format "Placed rocks removed"

    @ Invalid command argument
    event InvalidArgument(
                           value: F32 @< The value refused
                         ) \
      severity warning low \
      format "Rover simulation: invalid argument {.2f}"

  }

}
