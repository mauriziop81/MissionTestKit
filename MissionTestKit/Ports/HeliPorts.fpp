module MissionTestKit {

  @ Onboard navigation sensors that can fail
  enum SensorId {
    RANGEFINDER @< Downward laser rangefinder (height above the terrain)
    NAVCAM @< Downward navigation camera (visual odometry: position, speed and heading)
  }

  @ Flight mode of the Mars helicopter
  enum FlightMode {
    LANDED @< On the ground, rotors idle
    CLIMBING @< Climbing towards the target height
    HOVERING @< Holding position and height
    DESCENDING @< Descending towards the target height
    CRUISING @< Flying towards a waypoint following the terrain
    LANDING @< Commanded landing in progress
    EMERGENCY_LANDING @< Autonomous landing triggered by a safety check
    CRASHED @< Vehicle lost
  }

  @ What the vehicle does when it reaches a point of the route, before flying to the next one
  enum RouteAction {
    NONE @< Nothing: on to the next point at once
    HOLD @< Hover there for a number of seconds
    LOOK_AROUND @< Turn in place by an angle (360 deg: a full turn, the cameras sweep the ground)
    PHOTO @< Hover steady and take a picture with the color camera
    LAND @< Land there: the route ends at this point
  }

  @ Raw measurements of the onboard sensors: noisy, delayed, biased, possibly invalid.
  @ The flight software must estimate the vehicle state from them.
  struct HeliState {
    sampleTime: F64 format "{.3f}" @< Simulation time at which the sensors were sampled [s]
    gyroX: F32 format "{.5f}" @< Body roll rate from the gyros, with bias and noise [rad/s]
    gyroY: F32 format "{.5f}" @< Body pitch rate from the gyros, with bias and noise [rad/s]
    gyroZ: F32 format "{.5f}" @< Body yaw rate from the gyros, with bias and noise [rad/s]
    accelX: F32 format "{.4f}" @< Specific force along the body forward axis [m/s^2]
    accelY: F32 format "{.4f}" @< Specific force along the body left axis [m/s^2]
    accelZ: F32 format "{.4f}" @< Specific force along the body up axis [m/s^2]
    imuTemperature: F32 format "{.1f}" @< Temperature of the IMU [degC]
    airDensity: F32 format "{.5f}" @< Air density from the air data sensors (pressure, temperature; known gas) [kg/m^3]
    airDensityValid: bool @< The vehicle has air data sensors (Ingenuity had none: airDensity is then 0)
    range: F32 format "{.3f}" @< Slant range measured by the laser rangefinder along the body axis [m]
    rangeValid: bool @< Rangefinder measurement available
    navSeq: U32 @< Visual odometry solution counter (changes when a new solution is available)
    navValid: bool @< Visual odometry solution available (enough ground features tracked)
    navFeatures: U32 @< Ground features tracked by the visual odometry in the last image
    x: F32 format "{.3f}" @< East position from visual odometry [m]
    y: F32 format "{.3f}" @< North position from visual odometry [m]
    vx: F32 format "{.3f}" @< East speed from visual odometry [m/s]
    vy: F32 format "{.3f}" @< North speed from visual odometry [m/s]
    navYaw: F32 format "{.4f}" @< Heading from visual odometry, counterclockwise from east [rad]
    sunHeading: F32 format "{.4f}" @< Absolute heading from the sun sensor, counterclockwise from east [rad]
    sunHeadingValid: bool @< Sun sensor heading available (on the ground, in daylight, thin dust)
    battery: F32 format "{.1f}" @< Battery state of charge [%]
    onGround: bool @< Landing gear contact switches closed
    crashed: bool @< True after a destructive contact with the terrain
  }

  @ State of the flight software, sent with each step so that the simulator flight recorder
  @ can store it next to the true state. It has no effect on the physics; it also carries the
  @ trigger of the color camera (photos), a payload device of the simulated vehicle.
  struct FswStatus {
    photos: U32 @< Pictures requested from the color camera (a counter: one picture each time it grows)
    mode: MissionTestKit.FlightMode @< Current flight mode
    roll: F32 @< Estimated roll [rad]
    pitch: F32 @< Estimated pitch [rad]
    yaw: F32 @< Estimated heading [rad]
    x: F32 @< Estimated east position [m]
    y: F32 @< Estimated north position [m]
    agl: F32 @< Estimated height above the terrain [m]
    vz: F32 @< Estimated vertical speed [m/s]
    gyroBiasX: F32 @< Estimated roll gyro bias [rad/s]
    gyroBiasY: F32 @< Estimated pitch gyro bias [rad/s]
    gyroBiasZ: F32 @< Estimated yaw gyro bias [rad/s]
  }

  @ Advance the simulated world by dt seconds while applying the commanded collective
  @ thrust and body torques (cyclic and differential collective), and return the
  @ resulting sensor measurements
  port HeliStep(
                 thrust: F32 @< Commanded total rotor thrust [N]
                 torqueRoll: F32 @< Commanded body roll torque [N m]
                 torquePitch: F32 @< Commanded body pitch torque [N m]
                 torqueYaw: F32 @< Commanded body yaw torque [N m]
                 dt: F32 @< Time step [s]
                 status: MissionTestKit.FswStatus @< Flight software state, for the flight recorder only
               ) -> MissionTestKit.HeliState

}
