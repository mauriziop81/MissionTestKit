// ======================================================================
// \title  StateEstimator.hpp
// \brief  Navigation filter of the flight software
//
// Fuses the IMU (gyros and accelerometers), the laser rangefinder and the
// visual odometry of the navigation camera, like the MAVeN filter of Ingenuity:
//  - on the ground, before takeoff: leveling from the accelerometers, gyro
//    bias calibration (the vehicle is still) and, in daylight, heading from the
//    sun sensor (the heading error of the last flights does not pile up);
//  - in flight: attitude from the bias-corrected gyros; horizontal velocity and
//    position predicted with the accelerometers and corrected by the visual
//    odometry (Kalman-type gains); the velocity errors also correct the tilt
//    and the gyro biases (a tilt error makes the vehicle accelerate sideways);
//    heading corrected by the visual odometry; height above the terrain and
//    vertical speed from the accelerometers and the rangefinder.
//  The odometry is used as a relative measurement: after an interruption its
//  reference is re-aligned on the filter (the motion in between is unknown).
// Without the camera the horizontal state drifts (dead reckoning), without the
// rangefinder the height drifts: the flight software must react.
// ======================================================================

#ifndef MissionTestKit_StateEstimator_HPP
#define MissionTestKit_StateEstimator_HPP

#include "MissionTestKit/Ports/HeliStateSerializableAc.hpp"

namespace MissionTestKit {

class StateEstimator {
  public:
    //! Filter gains, applied at each update
    struct Gains {
        F32 velocity;         //!< Visual odometry velocity correction [0..1]
        F32 position;         //!< Visual odometry position correction [0..1]
        F32 tilt;             //!< Tilt correction from the velocity error [rad per (m/s / g)]
        F32 bias;             //!< Gyro bias correction from the tilt error [1/s per update]
        F32 heading;          //!< Visual odometry heading correction [0..1]
        F32 height;           //!< Rangefinder height correction per control step [0..1]
        F32 climb;            //!< Rangefinder vertical speed correction per control step [1/s]
        F32 accelBias;        //!< Vertical accelerometer bias correction from the rangefinder [1/s^3]
        F32 calibrationTime;  //!< Time constant of the leveling and gyro calibration on the ground [s]
    };

    //! Estimated state
    struct Estimate {
        F32 roll, pitch, yaw;  //!< Attitude [rad]
        F32 p, q, r;           //!< Bias-corrected body rates [rad/s]
        F32 x, y;              //!< Position [m]
        F32 vx, vy;            //!< Horizontal velocity [m/s]
        F32 agl;               //!< Height above the terrain [m]
        F32 vz;                //!< Vertical speed [m/s]
        F32 bias[3];           //!< Estimated gyro biases [rad/s]
    };

    StateEstimator();

    //! Forget everything: level, on the pad, unknown biases
    void reset();

    //! Process a new set of measurements
    //! \param rangeHeight height of the rangefinder above the bottom of the landing gear [m]
    //! \param still the vehicle rests on the ground with the rotors idle (calibration allowed)
    void update(const MissionTestKit::HeliState& m, F32 dt, F32 gravity, F32 rangeHeight, bool still, const Gains& gains);

    //! Current estimate
    const Estimate& get() const;

    //! Pre-flight alignment done (leveling and gyro biases converged since the power-on)
    bool calibrated() const;

    //! Gravity measured by the accelerometers at rest on the ground [m/s^2] (0 until measured)
    F32 gravity() const;

    //! Heading given from the ground [rad, counterclockwise from east]: the odometry is anchored on it again
    void setHeading(F32 yaw);

  private:
    //! Align the odometry reference after an interruption; true if the solution continues the previous one
    bool anchorNav(const MissionTestKit::HeliState& m);

    //! Odometry position and velocity expressed in the filter frame
    void navInFilterFrame(const MissionTestKit::HeliState& m, F32& x, F32& y, F32& vx, F32& vy) const;

    Estimate m_est;
    U32 m_lastNavSeq;    //!< Last visual odometry solution seen
    U32 m_lastValidSeq;  //!< Last valid visual odometry solution used
    bool m_navKnown;     //!< At least one valid visual odometry solution received
    F32 m_navDt;         //!< Time since the last visual odometry solution [s]
    F32 m_offset[3];     //!< Filter pose at the odometry reference (east, north [m]) and heading offset [rad]
    F32 m_anchor[2];     //!< Odometry position at the reference (east, north [m])
    F32 m_accelBiasZ;    //!< Estimated vertical accelerometer bias [m/s^2]
    F32 m_stillTime;     //!< Time spent at rest calibrating since the power-on [s]
    F32 m_readyTime;     //!< Calibration time needed before a takeoff (3 time constants) [s]
    F32 m_gravity;       //!< Gravity measured at rest [m/s^2] (0: not measured yet)
};

}  // namespace MissionTestKit

#endif
