// ======================================================================
// \title  StateEstimator.cpp
// \brief  Navigation filter of the flight software
// ======================================================================

#include "MissionTestKit/FlightCtrl/StateEstimator.hpp"

#include <algorithm>
#include <cmath>

namespace MissionTestKit {

namespace {
constexpr F32 PI = 3.14159265358979f;
//! Calibration time before a takeoff, in calibration time constants (the bias estimate has converged to 95%)
constexpr F32 CALIBRATION_READY_CONSTANTS = 3.0f;
//! Largest vertical accelerometer bias that can be estimated [m/s^2]
constexpr F32 MAX_ACCEL_BIAS = 0.3f;

F32 wrapAngle(F32 angle) {
    // Whole turns removed at once, no loop: bounded for any input (an infinite angle gives NaN)
    angle = std::remainder(angle, 2.0f * PI);
    return (angle <= -PI) ? angle + 2.0f * PI : angle;
}
}  // namespace

StateEstimator ::StateEstimator()
    : m_est(),
      m_lastNavSeq(0),
      m_lastValidSeq(0),
      m_navKnown(false),
      m_navDt(0.0f),
      m_offset{0.0f, 0.0f, 0.0f},
      m_anchor{0.0f, 0.0f},
      m_accelBiasZ(0.0f),
      m_stillTime(0.0f),
      m_readyTime(0.0f),
      m_gravity(0.0f) {
    this->reset();
}

void StateEstimator ::reset() {
    this->m_est = Estimate();
    this->m_lastNavSeq = 0;
    this->m_lastValidSeq = 0;
    this->m_navKnown = false;
    this->m_navDt = 0.0f;
    for (U32 i = 0; i < 3; i++) {
        this->m_offset[i] = 0.0f;
    }
    this->m_anchor[0] = 0.0f;
    this->m_anchor[1] = 0.0f;
    this->m_accelBiasZ = 0.0f;
    this->m_stillTime = 0.0f;
    this->m_gravity = 0.0f;
}

F32 StateEstimator ::gravity() const {
    return this->m_gravity;
}

void StateEstimator ::setHeading(F32 yaw) {
    this->m_est.yaw = wrapAngle(yaw);
    this->m_navKnown = false;
}

bool StateEstimator ::calibrated() const {
    // (m_readyTime is known after the first update)
    return (this->m_readyTime > 0.0f) && (this->m_stillTime >= this->m_readyTime);
}

bool StateEstimator ::anchorNav(const MissionTestKit::HeliState& m) {
    // The visual odometry measures the motion between consecutive pictures: after an interruption its
    // pose has lost what happened in between. Its reference is then aligned on the current estimate,
    // and only the motion measured from there on corrects the filter.
    // The odometry frame may also be rotated (its heading drifts): its motion is rotated by the heading offset.
    const bool continuous = this->m_navKnown && (m.get_navSeq() == this->m_lastValidSeq + 1);
    if (not continuous) {
        this->m_offset[0] = this->m_est.x;
        this->m_offset[1] = this->m_est.y;
        this->m_offset[2] = wrapAngle(this->m_est.yaw - m.get_navYaw());
        this->m_anchor[0] = m.get_x();
        this->m_anchor[1] = m.get_y();
    }
    this->m_lastValidSeq = m.get_navSeq();
    this->m_navKnown = true;
    this->m_navDt = 0.0f;
    return continuous;
}

void StateEstimator ::navInFilterFrame(const MissionTestKit::HeliState& m, F32& x, F32& y, F32& vx, F32& vy) const {
    const F32 c = std::cos(this->m_offset[2]);
    const F32 s = std::sin(this->m_offset[2]);
    const F32 dx = m.get_x() - this->m_anchor[0];
    const F32 dy = m.get_y() - this->m_anchor[1];
    x = this->m_offset[0] + c * dx - s * dy;
    y = this->m_offset[1] + s * dx + c * dy;
    vx = c * m.get_vx() - s * m.get_vy();
    vy = s * m.get_vx() + c * m.get_vy();
}

const StateEstimator::Estimate& StateEstimator ::get() const {
    return this->m_est;
}

void StateEstimator ::update(const MissionTestKit::HeliState& m,
                             F32 dt,
                             F32 gravity,
                             F32 rangeHeight,
                             bool still,
                             const Gains& gains) {
    Estimate& e = this->m_est;
    const F32 gyro[3] = {m.get_gyroX(), m.get_gyroY(), m.get_gyroZ()};
    const F32 force[3] = {m.get_accelX(), m.get_accelY(), m.get_accelZ()};
    const bool newNav = m.get_navSeq() != this->m_lastNavSeq;
    this->m_lastNavSeq = m.get_navSeq();
    this->m_navDt += dt;
    const F32 calibrationTime = std::max(gains.calibrationTime, 0.01f);
    this->m_readyTime = CALIBRATION_READY_CONSTANTS * calibrationTime;

    if (still) {
        // Pre-flight alignment: the accelerometers see only the gravity, the gyros only their bias
        const F32 k = std::min(dt / calibrationTime, 1.0f);
        this->m_stillTime = std::min(this->m_stillTime + dt, this->m_readyTime);
        // At rest the accelerometers measure the gravity of the world: no need to be told which world it is
        const F32 measuredGravity = std::sqrt(force[0] * force[0] + force[1] * force[1] + force[2] * force[2]);
        this->m_gravity =
            (this->m_gravity > 0.0f) ? this->m_gravity + k * (measuredGravity - this->m_gravity) : measuredGravity;
        const F32 roll = std::atan2(force[1], force[2]);
        const F32 pitch = std::atan2(-force[0], std::sqrt(force[1] * force[1] + force[2] * force[2]));
        e.roll += k * (roll - e.roll);
        e.pitch += k * (pitch - e.pitch);
        for (U32 i = 0; i < 3; i++) {
            e.bias[i] += k * (gyro[i] - e.bias[i]);
        }
        e.p = 0.0f;
        e.q = 0.0f;
        e.r = 0.0f;
        e.vx = 0.0f;
        e.vy = 0.0f;
        e.vz = 0.0f;
        e.agl = 0.0f;
        if (m.get_sunHeadingValid()) {
            // Absolute heading from the sun sensor: the heading error left by the last flights is removed
            // before the next takeoff. The odometry frame is anchored again on the corrected heading.
            e.yaw = wrapAngle(e.yaw + k * wrapAngle(m.get_sunHeading() - e.yaw));
            this->m_navKnown = false;
            return;
        }
        if (newNav && m.get_navValid()) {
            // Still on the pad: the odometry only confirms the pose (and tracks a slow heading drift)
            if (this->anchorNav(m)) {
                F32 vx = 0.0f;
                F32 vy = 0.0f;
                this->navInFilterFrame(m, e.x, e.y, vx, vy);
                e.yaw = wrapAngle(m.get_navYaw() + this->m_offset[2]);
            }
        }
        return;
    }

    // 1. Attitude: integrate the bias-corrected body rates (Euler angle kinematics)
    e.p = gyro[0] - e.bias[0];
    e.q = gyro[1] - e.bias[1];
    e.r = gyro[2] - e.bias[2];
    const F32 cr = std::cos(e.roll), sr = std::sin(e.roll);
    const F32 cp = std::cos(e.pitch), sp = std::sin(e.pitch);
    e.roll = wrapAngle(e.roll + (e.p + (e.q * sr + e.r * cr) * sp / std::max(cp, 0.05f)) * dt);
    e.pitch = std::min(std::max(e.pitch + (e.q * cr - e.r * sr) * dt, -1.5f), 1.5f);
    e.yaw = wrapAngle(e.yaw + (e.q * sr + e.r * cr) / std::max(cp, 0.05f) * dt);

    // 2. Velocity and position: accelerometers rotated to the world frame, minus the gravity
    const F32 c1 = std::cos(e.roll), s1 = std::sin(e.roll);
    const F32 c2 = std::cos(e.pitch), s2 = std::sin(e.pitch);
    const F32 c3 = std::cos(e.yaw), s3 = std::sin(e.yaw);
    const F32 ax = c3 * c2 * force[0] + (c3 * s2 * s1 - s3 * c1) * force[1] + (c3 * s2 * c1 + s3 * s1) * force[2];
    const F32 ay = s3 * c2 * force[0] + (s3 * s2 * s1 + c3 * c1) * force[1] + (s3 * s2 * c1 - c3 * s1) * force[2];
    const F32 az = -s2 * force[0] + c2 * s1 * force[1] + c2 * c1 * force[2] - gravity - this->m_accelBiasZ;
    e.vx += ax * dt;
    e.vy += ay * dt;
    e.x += e.vx * dt;
    e.y += e.vy * dt;
    e.vz += az * dt;
    e.agl += e.vz * dt;

    // 3. Rangefinder: slant range projected on the vertical (measured from the sensor, above the landing gear)
    if (m.get_rangeValid()) {
        const F32 measured = (m.get_range() + rangeHeight) * c1 * c2 - rangeHeight;
        const F32 error = measured - e.agl;
        e.agl += gains.height * error;
        e.vz += gains.climb * error * dt;
        // Slow estimate of the vertical accelerometer bias (dead reckoning without the rangefinder)
        this->m_accelBiasZ =
            std::min(std::max(this->m_accelBiasZ - gains.accelBias * error * dt, -MAX_ACCEL_BIAS), MAX_ACCEL_BIAS);
    }

    // 4. Visual odometry (about 10 Hz): velocity, position, heading, and through the velocity error
    //    the tilt and the gyro biases
    if (newNav && m.get_navValid()) {
        const bool continuous = this->anchorNav(m);
        {
            F32 navX = 0.0f, navY = 0.0f, navVx = 0.0f, navVy = 0.0f;
            this->navInFilterFrame(m, navX, navY, navVx, navVy);
            const F32 evx = navVx - e.vx;
            const F32 evy = navVy - e.vy;
            e.vx += gains.velocity * evx;
            e.vy += gains.velocity * evy;
            if (continuous) {
                e.x += gains.position * (navX - e.x);
                e.y += gains.position * (navY - e.y);
            }
            // A vehicle tilted more than estimated accelerates more than predicted in that direction
            const F32 forward = c3 * evx + s3 * evy;
            const F32 left = -s3 * evx + c3 * evy;
            const F32 g = std::max(gravity, 0.1f);
            const F32 pitchError = forward / g;
            const F32 rollError = -left / g;
            e.pitch += gains.tilt * pitchError;
            e.roll += gains.tilt * rollError;
            e.bias[1] -= gains.bias * pitchError;
            e.bias[0] -= gains.bias * rollError;
            if (continuous) {
                const F32 yawError = wrapAngle(m.get_navYaw() + this->m_offset[2] - e.yaw);
                e.yaw = wrapAngle(e.yaw + gains.heading * yawError);
                e.bias[2] -= 0.5f * gains.bias * yawError;
            }
        }
    }
}

}  // namespace MissionTestKit
