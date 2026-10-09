module MissionTestKit {

  @ A vector of three components (body or inertial frame)
  array Vec3 = [3] F32

  @ A quaternion [w, x, y, z]: rotates the body frame into the inertial frame
  array Quat4 = [4] F32

  @ Attitude mode of the CubeSat
  enum AdcsMode {
    DETUMBLE @< Damping the rotation (after the deployment, or a rate too high)
    SUN_SAFE @< Solar panels to the Sun: the safe mode, with the sun sensor and the gyros only
    NADIR @< Camera to the center of Mars
    TARGET @< Camera to a point of the surface of Mars
  }

  @ Sensors of the CubeSat that can fail on command
  enum SatSensor {
    STAR_TRACKER @< The star tracker (precise attitude)
    SUN_SENSOR @< The coarse sun sensors
  }

  @ Raw measurements of the sensors of the CubeSat (noisy, biased, possibly invalid). The attitude software
  @ estimates its attitude from them.
  struct SatState {
    sampleTime: F64 format "{.3f}" @< Simulation time of the measurements [s]
    gyro: MissionTestKit.Vec3 @< Body rate from the gyros, with bias and noise [rad/s]
    starValid: bool @< Star tracker solution available (no Sun in its field, rate low enough)
    starQuat: MissionTestKit.Quat4 @< Attitude from the star tracker
    sunValid: bool @< Sun vector available (in sunlight)
    sunBody: MissionTestKit.Vec3 @< Direction of the Sun in the body frame (unit)
    position: MissionTestKit.Vec3 @< Inertial position known from the ground (tracking by the Deep Space Network) [m]
    velocity: MissionTestKit.Vec3 @< Inertial velocity known from the ground [m/s]
    wheelMomentum: MissionTestKit.Vec3 @< Angular momentum stored in the reaction wheels [N m s] (wheel speed sensors)
    battery: F32 format "{.1f}" @< Battery state of charge [%]
    propellant: F32 format "{.1f}" @< Cold gas left for the momentum dumps [%]
  }

  @ State of the attitude software, sent with each step (no effect on the physics: telemetry of the simulator)
  struct SatStatus {
    mode: MissionTestKit.AdcsMode @< Current mode
    pointingError: F32 @< Estimated pointing error [deg]
    imaging: bool @< The camera takes a picture now
  }

  @ Advance the simulated CubeSat by dt seconds with the torques commanded to the reaction wheels and to the
  @ cold gas thrusters (momentum dumps), and return the resulting sensor measurements
  port SatStep(
                wheelTorque: MissionTestKit.Vec3 @< Torque applied by the wheels on the body [N m] (the wheels take the opposite)
                thrusterTorque: MissionTestKit.Vec3 @< Torque of the thrusters on the body [N m]
                dt: F32 @< Time step [s]
                status: MissionTestKit.SatStatus @< Attitude software state, for the telemetry of the simulator only
              ) -> MissionTestKit.SatState

}
