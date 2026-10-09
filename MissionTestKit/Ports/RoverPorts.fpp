module MissionTestKit {

  @ Drive mode of the Mars rover
  enum DriveMode {
    PARKED @< Stopped, wheels idle, waiting for a command
    TURNING @< Turning in place towards a heading
    DRIVING @< Driving towards a point
    HAZARD_STOP @< Stopped by a safety check (obstacle, slip, tilt): waiting for a command
    LOST @< Vehicle lost (rolled over)
  }

  @ Why the drive software stopped the rover
  enum HazardKind {
    OBSTACLE @< The hazard cameras see a rock or a step too close ahead
    SLIP @< The wheels turn but the rover does not move as much (sand, slope): it may dig in
    TILT @< The rover leans more than allowed
    BATTERY @< The battery is below the reserve
    NAVIGATION @< No visual odometry for too long while driving: the position is no longer trusted
  }

  @ Raw measurements of the sensors of the rover: noisy, biased, possibly invalid. The drive software
  @ estimates its position and heading from them.
  struct RoverState {
    sampleTime: F64 format "{.3f}" @< Simulation time of the measurements [s]
    gyroZ: F32 format "{.5f}" @< Yaw rate from the gyro, with bias and noise [rad/s]
    accelX: F32 format "{.4f}" @< Specific force along the body forward axis [m/s^2] (the tilt shows in it)
    accelY: F32 format "{.4f}" @< Specific force along the body left axis [m/s^2]
    accelZ: F32 format "{.4f}" @< Specific force along the body up axis [m/s^2]
    wheelLeft: F32 format "{.4f}" @< Distance turned by the left wheels since the power-on [m] (wheel odometry: slip included)
    wheelRight: F32 format "{.4f}" @< Distance turned by the right wheels since the power-on [m]
    voSeq: U32 @< Visual odometry solution counter (changes when a new solution is available)
    voValid: bool @< Visual odometry solution available (enough texture in the navigation camera pictures)
    voX: F32 format "{.3f}" @< East position from visual odometry [m]
    voY: F32 format "{.3f}" @< North position from visual odometry [m]
    voYaw: F32 format "{.4f}" @< Heading from visual odometry, counterclockwise from east [rad]
    hazardRange: F32 format "{.2f}" @< Distance to the nearest hazard ahead seen by the hazard cameras [m] (large: none)
    sunHeading: F32 format "{.4f}" @< Absolute heading from the sun sensor, counterclockwise from east [rad]
    sunHeadingValid: bool @< Sun sensor heading available (stopped, in daylight, thin dust)
    battery: F32 format "{.1f}" @< Battery state of charge [%]
    crashed: bool @< True after a roll-over
  }

  @ State of the drive software, sent with each step for the flight recorder of the simulator (no effect
  @ on the physics)
  struct RoverStatus {
    mode: MissionTestKit.DriveMode @< Current drive mode
    x: F32 @< Estimated east position [m]
    y: F32 @< Estimated north position [m]
    yaw: F32 @< Estimated heading [rad]
    slip: F32 @< Estimated slip of the wheels (0: none, 1: they turn without moving the rover)
  }

  @ Advance the simulated world by dt seconds with the commanded speeds of the left and right wheels
  @ (skid steering: equal speeds drive straight, opposite speeds turn in place), and return the
  @ resulting sensor measurements
  port RoverStep(
                  wheelLeft: F32 @< Commanded speed of the left wheels [m/s]
                  wheelRight: F32 @< Commanded speed of the right wheels [m/s]
                  dt: F32 @< Time step [s]
                  status: MissionTestKit.RoverStatus @< Drive software state, for the flight recorder only
                ) -> MissionTestKit.RoverState

}
