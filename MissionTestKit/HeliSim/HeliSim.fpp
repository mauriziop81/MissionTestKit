module MissionTestKit {

  @ Cause of the loss of the vehicle
  enum CrashReason {
    HARD_LANDING @< Vertical touchdown speed above the structural limit
    OBSTACLE_COLLISION @< Terrain or rock hit while moving horizontally
    TIP_OVER @< Touchdown on a slope (plus vehicle tilt) steeper than the landing gear allows
    FROZEN @< The electronics got colder than they survive (no energy left for the heaters at night)
  }

  @ Fault injected into a sensor
  enum SensorFault {
    NOMINAL @< Sensor works normally
    NOISY @< Noise ten times larger than nominal
    DROPOUT @< No measurement: the sensor reports invalid data
  }

  @ Simulated world for the Mars helicopter.
  @ Rigid body with 6 degrees of freedom (position and attitude) under Mars gravity,
  @ coaxial rotors in the thin CO2 atmosphere (thrust, power and drag depend on the
  @ air density), rotor speed and actuator lag, steady wind with turbulence,
  @ day/night temperature cycle, dust, and sensors with noise, delay and faults,
  @ over a procedural terrain generated from a seed.
  @ The model is a plausible approximation: it is not validated against flight data.
  passive component HeliSim {

    # ----------------------------------------------------------------------
    # General ports
    # ----------------------------------------------------------------------

    @ Advance the simulation by one step and return the measured state
    guarded input port step: MissionTestKit.HeliStep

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
    # Commands (simulation control and fault injection)
    # ----------------------------------------------------------------------

    @ Reset the simulation: vehicle on the landing pad, battery full, no gust, sensors
    @ nominal, clock and noise generator restarted, terrain regenerated from TERRAIN_SEED
    guarded command SIM_RESET

    @ Freeze the simulated world: time stops and the sensors repeat the last sample
    guarded command SIM_PAUSE

    @ Resume the simulated world after SIM_PAUSE
    guarded command SIM_RESUME

    @ Force the battery state of charge (fault injection)
    guarded command SIM_SET_BATTERY(
                                     level: F32 @< Battery level [%], 0 to 100
                                   )

    @ Let time go by on the ground, fast (rotors stopped): the Sun, the temperature, the solar charging
    @ and the heaters go on as they would, e.g. a night and the next morning in a few seconds
    guarded command SIM_WAIT(
                              hours: F32 @< Time to let go by [h of local time: 1/24 of the day of the world], 0 to 48
                            )

    @ Apply a vertical wind gust (fault injection). Negative values are downdrafts.
    guarded command SIM_WIND_GUST(
                                   accel: F32 @< Vertical acceleration caused by the gust [m/s^2]
                                   duration: F32 @< Gust duration [s]
                                 )

    @ Inject a sensor fault (or restore the sensor with NOMINAL)
    guarded command SIM_SENSOR_FAULT(
                                      sensor: MissionTestKit.SensorId @< Sensor to degrade
                                      fault: MissionTestKit.SensorFault @< Fault to apply
                                    )

    @ Move the vehicle horizontally keeping its height above the terrain (test setup)
    guarded command SIM_SET_POSITION(
                                      x: F32 @< East position [m]
                                      y: F32 @< North position [m]
                                    )

    @ Place a dome-shaped rock on the terrain (kept until SIM_CLEAR_ROCKS, also across SIM_RESET and new
    @ terrains). Refused outside the map, under the vehicle, with a radius outside [0.3, 10] m or a height
    @ outside [0.1, 8] m, or when 16 rocks are already placed
    guarded command SIM_PLACE_ROCK(
                                    x: F32 @< East position of the center [m]
                                    y: F32 @< North position of the center [m]
                                    radius: F32 @< Base radius [m]
                                    height: F32 @< Height above the ground [m]
                                  )

    @ Remove the rocks placed with SIM_PLACE_ROCK
    guarded command SIM_CLEAR_ROCKS

    # ----------------------------------------------------------------------
    # Parameters: vehicle (defaults close to Ingenuity)
    # ----------------------------------------------------------------------

    @ Vehicle mass [kg] (Ingenuity: 1.8 kg)
    param MASS: F32 default 1.8

    @ Moment of inertia about the roll and pitch axes [kg m^2]
    param INERTIA_XY: F32 default 0.035

    @ Moment of inertia about the yaw axis [kg m^2]
    param INERTIA_Z: F32 default 0.045

    @ Radius of each of the two coaxial rotors [m] (Ingenuity: 0.605 m)
    param ROTOR_RADIUS: F32 default 0.605

    @ Thrust coefficient: T = C_T * rho * A * (Omega R)^2, with A the total disk area
    param THRUST_COEFF: F32 default 0.0085

    @ Maximum rotor speed [rpm] (Ingenuity: about 2800 rpm)
    param MAX_ROTOR_RPM: F32 default 2800.0

    @ Time constant of the rotor speed response [s]
    param MOTOR_TIME_CONSTANT: F32 default 0.05

    @ Time constant of the swashplate servos (torque response) [s]
    param ACTUATOR_TIME_CONSTANT: F32 default 0.04

    @ Maximum control torque per newton of thrust [N m/N] (the cyclic tilts the thrust: the torque is
    @ proportional to it, on any world). 0.06 = 0.4 N m at the hover thrust on Mars
    param CONTROL_TORQUE_ARM: F32 default 0.06

    @ Rotor H-force from blade flapping: horizontal force = k * T * v / (Omega R), v the air speed in the rotor plane
    @ (flap-back angle of the disk about 2 mu (4/3 theta + lambda), i.e. k about 1 for Ingenuity's collective)
    param ROTOR_DRAG_COEFF: F32 default 1.0

    @ Height of the rotor hubs above the center of mass [m]: the H-force acting there pitches the vehicle
    param FLAP_MOMENT_ARM: F32 default 0.3

    @ Thrust lost by the lower rotor working in the wake of the upper one (coaxial interference)
    param COAXIAL_LOSS: F32 default 0.15

    @ Extra induced power of the coaxial pair over two isolated rotors
    param COAXIAL_POWER_FACTOR: F32 default 1.16

    @ Residual yaw torque per newton of thrust from the imperfect torque balance of the rotors [N m/N]
    param YAW_IMBALANCE: F32 default 0.003

    @ Rotors: 2 = coaxial helicopter (two rotors on one mast, attitude by the swashplates, Ingenuity);
    @ 4 = quadcopter (four rotors on arms, attitude by differential thrust, no swashplate; a motor mixer shares
    @ the commanded thrust and torques among the rotors). ROTOR_RADIUS is then the radius of each of the four
    param ROTOR_COUNT: U8 default 2

    @ Quadcopter: distance of each rotor from the center [m] (roll and pitch torque per newton of difference)
    param ROTOR_ARM: F32 default 0.75

    @ Quadcopter: reaction torque of a rotor per newton of its thrust [N m/N] (yaw by speeding up one pair)
    param ROTOR_TORQUE_COEFF: F32 default 0.03

    @ Ground effect (1 = Cheeseman-Bennett model, 0 = off): more thrust close to the ground
    param GROUND_EFFECT: F32 default 1.0

    @ Height of the rotors above the landing gear [m] (ground effect)
    param ROTOR_HEIGHT: F32 default 0.63

    @ Fuselage drag area Cd * A [m^2]
    param BODY_DRAG_AREA: F32 default 0.1

    @ Induced power factor (1 = ideal momentum theory)
    param INDUCED_POWER_FACTOR: F32 default 1.15

    @ Profile power coefficient sigma * Cd0 / 8 (low Reynolds number blades)
    param PROFILE_POWER_COEFF: F32 default 0.00225

    @ Avionics power while the rotors spin [W]
    param AVIONICS_POWER: F32 default 20.0

    @ Usable battery energy [Wh] (Ingenuity: 6 Li-ion cells, about 35-40 Wh)
    param BATTERY_CAPACITY: F32 default 35.0

    @ Solar panel area [m^2] (Ingenuity: about 680 cm^2, on top of the rotors); 0: no panel
    param SOLAR_PANEL_AREA: F32 default 0.068

    @ Solar panel efficiency (sunlight to battery)
    param SOLAR_PANEL_EFFICIENCY: F32 default 0.24

    @ Sunlight at the top of the atmosphere [W/m^2] (Mars: about 590; the dust dims it on the way down)
    param SOLAR_FLUX: F32 default 590.0

    @ Heat capacity of the warm box of the electronics and of the battery [J/K] (with THERMAL_CONDUCTANCE:
    @ without heaters it follows the air in about 7 hours)
    param THERMAL_CAPACITY: F32 default 800.0

    @ Heat lost by the warm box per kelvin of difference with the air [W/K] (the insulation)
    param THERMAL_CONDUCTANCE: F32 default 0.03

    @ Power of the heaters, switched on below HEATER_SETPOINT while the battery has energy [W]
    param HEATER_POWER: F32 default 4.0

    @ The heaters keep the electronics above this temperature [degC]
    param HEATER_SETPOINT: F32 default -15.0

    @ Colder than this the electronics and the battery are damaged: the vehicle is lost [degC]
    param ELECTRONICS_MIN_TEMP: F32 default -40.0

    @ Touchdown speed above which the landing gear fails [m/s]
    param CRASH_SPEED: F32 default 2.0

    @ Steepest slope plus tilt the landing gear tolerates [deg]
    param MAX_SLOPE: F32 default 15.0

    @ Horizontal speed above which a ground contact is a collision [m/s]
    param MAX_CONTACT_SPEED: F32 default 1.0

    @ Height of the navigation camera and of the rangefinder above the bottom of the landing gear [m]
    param SENSOR_HEIGHT: F32 default 0.235

    # ----------------------------------------------------------------------
    # Parameters: environment (defaults: Mars, Jezero crater). They can be changed from the
    # ground (e.g. a thinner or a hotter air): the physics is computed from them
    # ----------------------------------------------------------------------

    @ Surface gravity [m/s^2] (Mars 3.721)
    param GRAVITY: F32 default 3.721

    @ Specific gas constant of the atmosphere [J/(kg K)] (CO2 188.9)
    param GAS_CONSTANT: F32 default 188.9

    @ Length of the solar day [s] (Mars 88775)
    param DAY_LENGTH: F32 default 88775.0

    @ Seed of the procedural terrain (same seed, same terrain)
    param TERRAIN_SEED: U32 default 1

    @ Share of the terrain covered by smooth sand [0..1]: 0 none, 0.03 default (a few patches), 1 all.
    @ The navigation camera finds no features on smooth sand
    param TERRAIN_SAND: F32 default 0.03

    @ Number of rocks generated from the seed: -1 as the seed says (10 to 16), otherwise 0 to 40.
    @ The first rocks are the same for every number
    param TERRAIN_ROCKS: I32 default -1

    @ Size factor of the generated rocks (radius and height) [0.2..3]
    param TERRAIN_ROCK_SIZE: F32 default 1.0

    @ Surface pressure [Pa] (Jezero: about 700-750 Pa; 0 means no atmosphere)
    param SURFACE_PRESSURE: F32 default 720.0

    @ Mean air temperature over a sol [K]
    param TEMP_MEAN: F32 default 220.0

    @ Amplitude of the day/night temperature cycle [K] (peak at 15:00 local time)
    param TEMP_AMPLITUDE: F32 default 30.0

    @ Local solar time at the start of the simulation [h]
    param START_SOLAR_HOUR: F32 default 12.0

    @ Mean horizontal wind speed [m/s]
    param WIND_SPEED: F32 default 2.0

    @ Direction the wind blows towards, clockwise from north [deg]
    param WIND_DIRECTION: F32 default 60.0

    @ Time constant of a change of the steady wind [s]: a new WIND_SPEED / WIND_DIRECTION is reached
    @ gradually, as a real wind changes (gusts are separate, SIM_WIND_GUST)
    param WIND_CHANGE_TIME: F32 default 3.0

    @ Standard deviation of the horizontal turbulence [m/s] (vertical: half)
    param TURBULENCE: F32 default 0.5

    @ Correlation time of the turbulence [s]
    param TURBULENCE_TIME: F32 default 2.0

    @ Atmospheric dust optical depth (clear sky 0.3-0.8, dust storm above 3)
    param DUST_OPACITY: F32 default 0.5

    @ Below this height the rotor downwash raises dust and blinds the navigation camera [m]
    param BROWNOUT_HEIGHT: F32 default 1.0

    # ----------------------------------------------------------------------
    # Parameters: sensors
    # ----------------------------------------------------------------------

    @ Latency of all sensor measurements [s]
    param SENSOR_DELAY: F32 default 0.02

    @ Rangefinder noise standard deviation [m] (grows with dust)
    param RANGE_NOISE: F32 default 0.02

    @ Rangefinder maximum range [m]
    param MAX_RANGE: F32 default 40.0

    @ The vehicle has air data sensors (pressure, temperature) giving the air density: 1 yes, 0 no
    @ (Ingenuity had none; config/vehicles.json sets it per vehicle)
    param AIR_DATA_SENSOR: U8 default 1

    @ The vehicle has a sun sensor giving the absolute heading on the ground: 1 yes, 0 no
    @ (Ingenuity had none; config/vehicles.json sets it per vehicle)
    param SUN_SENSOR: U8 default 1

    @ Sun sensor: standard deviation of the heading it gives on the ground [deg]
    param SUN_SENSOR_NOISE: F32 default 1.0

    @ Sun sensor: dust opacity above which the sun is too dim for a heading
    param SUN_SENSOR_MAX_DUST: F32 default 2.0

    @ Gyro noise standard deviation per sample [rad/s]
    param IMU_NOISE: F32 default 0.002

    @ Standard deviation of the gyro bias at power on [rad/s] (0.003 rad/s = 0.17 deg/s)
    param GYRO_BIAS: F32 default 0.003

    @ Gyro bias random walk [rad/s/sqrt(s)]
    param GYRO_BIAS_WALK: F32 default 0.00002

    @ Gyro bias change per kelvin of IMU temperature away from 20 degC [rad/s/K]
    param GYRO_TEMP_COEFF: F32 default 0.00003

    @ Accelerometer noise standard deviation per sample [m/s^2]
    param ACCEL_NOISE: F32 default 0.02

    @ Standard deviation of the accelerometer bias at power on [m/s^2]
    param ACCEL_BIAS: F32 default 0.03

    @ The heated avionics keep the IMU this much warmer than the air [K]
    param IMU_HEATING: F32 default 30.0

    @ Navigation camera frame period [s] (visual odometry rate)
    param NAV_PERIOD: F32 default 0.1

    @ Navigation camera sensor noise [gray levels, 0-255]
    param NAVCAM_NOISE: F32 default 2.0

    @ Minimum number of tracked features for a valid visual odometry solution
    param NAV_MIN_FEATURES: U32 default 6

    @ Minimum corner response for a ground feature [gray levels^2 per pixel]
    param NAV_FEATURE_THRESHOLD: F32 default 12.0

    @ Seed of the sensor noise and turbulence generator (applied at SIM_RESET)
    param NOISE_SEED: U32 default 7

    # ----------------------------------------------------------------------
    # Telemetry: true vehicle state
    # ----------------------------------------------------------------------

    @ Simulation time [s]
    telemetry SimTime: F64 format "{.2f}"

    @ Simulation frozen by SIM_PAUSE
    telemetry Paused: bool

    @ True east position [m]
    telemetry PosX: F32 format "{.2f}"

    @ True north position [m]
    telemetry PosY: F32 format "{.2f}"

    @ True altitude above the landing pad datum [m]
    telemetry Altitude: F32 format "{.2f}"

    @ True height above the terrain [m]
    telemetry Agl: F32 format "{.2f}"

    @ Terrain height below the vehicle [m]
    telemetry TerrainHeight: F32 format "{.3f}"

    @ True vertical speed, positive up [m/s]
    telemetry VerticalSpeed: F32 format "{.2f}"

    @ True horizontal speed [m/s]
    telemetry GroundSpeed: F32 format "{.2f}"

    @ True roll angle [deg]
    telemetry Roll: F32 format "{.2f}"

    @ True pitch angle [deg]
    telemetry Pitch: F32 format "{.2f}"

    @ True heading, counterclockwise from east [deg]
    telemetry Yaw: F32 format "{.2f}"

    @ Power from the solar panel [W]
    telemetry SolarPower: F32 format "{.2f}"

    @ Power of the heaters [W] (0: off)
    telemetry HeaterPower: F32 format "{.1f}"

    @ Temperature of the electronics and of the battery [degC]
    telemetry ElectronicsTemp: F32 format "{.1f}"

    @ Battery state of charge [%]
    telemetry Battery: F32 format "{.1f}" \
      low {
        yellow 30
        orange 20
        red 10
      }

    @ Electrical power drawn from the battery [W]
    telemetry Power: F32 format "{.1f}"

    @ Rotor speed [rpm]
    telemetry RotorSpeed: F32 format "{.0f}"

    @ Rotor thrust actually produced [N]
    telemetry Thrust: F32 format "{.2f}"

    @ Maximum thrust available at the current air density [N]
    telemetry MaxThrust: F32 format "{.2f}"

    # ----------------------------------------------------------------------
    # Telemetry: environment
    # ----------------------------------------------------------------------

    @ Surface gravity of the simulated world [m/s^2]
    telemetry Gravity: F32 update on change format "{.3f}"

    @ Local solar time [h]
    telemetry SolarTime: F32 format "{.2f}"

    @ Air temperature [degC]
    telemetry AirTemperature: F32 format "{.1f}"

    @ Air density [kg/m^3] (Jezero: about 0.016)
    telemetry AirDensity: F32 format "{.4f}"

    @ Horizontal wind speed including turbulence [m/s]
    telemetry WindSpeed: F32 format "{.2f}"

    @ Direction the wind blows towards, clockwise from north [deg]
    telemetry WindDirection: F32 format "{.0f}"
    @ Current vertical gust acceleration [m/s^2]
    telemetry Gust: F32 format "{.2f}"

    @ Dust optical depth
    telemetry DustOpacity: F32 format "{.2f}"

    # ----------------------------------------------------------------------
    # Telemetry: sensors
    # ----------------------------------------------------------------------

    @ Rangefinder slant range sent to the flight software [m]
    telemetry MeasuredRange: F32 format "{.2f}"

    @ Rangefinder measurement valid
    telemetry RangeValid: bool

    @ Visual odometry solution valid
    telemetry NavValid: bool

    @ Fault injected into the rangefinder
    telemetry RangefinderFault: MissionTestKit.SensorFault

    @ Fault injected into the navigation camera
    telemetry NavcamFault: MissionTestKit.SensorFault

    @ Ground features tracked by the visual odometry in the last image
    telemetry NavFeatures: U32

    @ Thrust increase from the ground effect (1 = none)
    telemetry GroundEffect: F32 format "{.3f}"

    @ IMU temperature [degC]
    telemetry ImuTemperature: F32 format "{.1f}"

    @ True roll gyro bias [deg/s]
    telemetry GyroBiasX: F32 format "{.4f}"

    @ True pitch gyro bias [deg/s]
    telemetry GyroBiasY: F32 format "{.4f}"

    @ True yaw gyro bias [deg/s]
    telemetry GyroBiasZ: F32 format "{.4f}"

    @ Speed at the last touchdown [m/s]
    telemetry LastTouchdownSpeed: F32 update on change format "{.2f}"

    @ Seed of the current terrain
    telemetry TerrainSeed: U32

    @ Amount of smooth sand of the current terrain [0..1]
    telemetry TerrainSand: F32 format "{.2f}"

    @ Number of rocks generated from the seed setting of the current terrain (-1: from the seed)
    telemetry TerrainRocks: I32

    @ Size factor of the generated rocks of the current terrain
    telemetry TerrainRockSize: F32 format "{.2f}"

    @ Number of rocks placed with SIM_PLACE_ROCK
    telemetry PlacedRocks: U32

    # ----------------------------------------------------------------------
    # Events
    # ----------------------------------------------------------------------

    @ The color camera took a picture (requested by the flight software): the recording keeps the true
    @ pose of that moment, from which the dashboard renders the picture
    event PhotoTaken(
                      count: U32 @< Pictures since the power-on
                      x: F32 @< East position [m]
                      y: F32 @< North position [m]
                      agl: F32 @< Height above the terrain [m]
                      heading: F32 @< Heading, counterclockwise from east [deg]
                    ) \
      severity activity high \
      format "Color camera: picture {} at ({.1f}, {.1f}), {.1f} m above the ground, heading {.0f} deg"

    @ Vehicle left the ground
    event Liftoff \
      severity activity high \
      format "Liftoff detected"

    @ Vehicle touched the ground within the structural limits
    event Touchdown(
                     speed: F32 @< Touchdown speed [m/s]
                     slope: F32 @< Terrain slope [deg]
                   ) \
      severity activity high \
      format "Touchdown at {.2f} m/s on a {.1f} deg slope"

    @ Vehicle destroyed by a contact with the terrain
    event Crash(
                 reason: MissionTestKit.CrashReason @< Cause of the crash
                 value: F32 @< Measured value (speed [m/s] or slope [deg])
                 limit: F32 @< Allowed limit
               ) \
      severity warning high \
      format "CRASH ({}): {.2f} exceeds limit {.2f}"

    @ Battery is depleted, rotors stop
    event BatteryDepleted \
      severity warning high \
      format "Battery depleted: rotors stopped"

    @ SIM_WAIT done: the time went by
    event WaitDone(
                    hours: F32 @< Time gone by [h]
                    solarHour: F32 @< Local time now [h]
                    battery: F32 @< Battery now [%]
                    minTemp: F32 @< Coldest electronics meanwhile [degC]
                  ) \
      severity activity high \
      format "{.1f} h went by: local time {.2f} h, battery {.1f}%, electronics at least {.1f} degC"

    @ SIM_WAIT refused: only on the ground with the rotors stopped, up to 48 h
    event WaitRefused(
                       hours: F32 @< Time asked [h]
                     ) \
      severity warning low \
      format "Wait of {.1f} h refused: only on the ground with the rotors stopped, up to 48 h"

    @ The electronics froze: no energy left for the heaters
    event ElectronicsFrozen(
                             temperature: F32 @< Temperature of the electronics [degC]
                           ) \
      severity warning high \
      format "Electronics frozen at {.1f} degC: vehicle lost"

    @ Simulation has been reset
    event SimReset \
      severity activity high \
      format "Simulation reset: vehicle on the pad, battery 100%"

    @ Simulation frozen
    event SimPaused(
                     simTime: F64 @< Simulation time [s]
                   ) \
      severity activity high \
      format "Simulation paused at t = {.2f} s"

    @ Simulation resumed
    event SimResumed(
                      simTime: F64 @< Simulation time [s]
                    ) \
      severity activity high \
      format "Simulation resumed at t = {.2f} s"

    @ Terrain generated
    event TerrainGenerated(
                            seed: U32 @< Terrain seed
                            rocks: U32 @< Number of rocks
                          ) \
      severity activity high \
      format "Terrain generated from seed {} with {} rocks"

    @ Battery level forced by command
    event BatteryForced(
                         level: F32 @< New battery level [%]
                       ) \
      severity activity high \
      format "Battery level forced to {.1f}%"

    @ Wind gust started
    event GustStarted(
                       accel: F32 @< Gust acceleration [m/s^2]
                       duration: F32 @< Gust duration [s]
                     ) \
      severity activity high \
      format "Wind gust {.2f} m/s^2 for {.1f} s"

    @ Sensor fault injected or removed
    event SensorFaultInjected(
                               sensor: MissionTestKit.SensorId @< Sensor
                               fault: MissionTestKit.SensorFault @< Applied fault
                             ) \
      severity warning low \
      format "Sensor {} now {}"

    @ The visual odometry lost or regained the ground (featureless terrain, dust, brownout, night)
    event NavcamVisibility(
                            visible: bool @< Enough ground features tracked
                            features: U32 @< Features tracked in the last image
                            opacity: F32 @< Dust optical depth
                          ) \
      severity activity low \
      format "Navigation camera ground visibility {} ({} features tracked, dust opacity {.2f})"

    @ Vehicle moved by command
    event PositionForced(
                          x: F32 @< East position [m]
                          y: F32 @< North position [m]
                        ) \
      severity activity high \
      format "Vehicle moved to ({.2f}, {.2f})"

    @ Rock placed by command
    event RockPlaced(
                      x: F32 @< East position of the center [m]
                      y: F32 @< North position of the center [m]
                      radius: F32 @< Base radius [m]
                      height: F32 @< Height [m]
                    ) \
      severity activity high \
      format "Rock placed at ({.1f}, {.1f}): radius {.1f} m, height {.1f} m"

    @ Placed rocks removed
    event RocksCleared(
                        count: U32 @< Number of rocks removed
                      ) \
      severity activity high \
      format "{} placed rocks removed"

    @ Command argument out of range
    event SimInvalidArgument(
                              value: F32 @< Rejected value
                            ) \
      severity warning low \
      format "Simulation command rejected: invalid value {.2f}"

  }

}
