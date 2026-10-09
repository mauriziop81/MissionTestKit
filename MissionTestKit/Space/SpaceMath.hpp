// ======================================================================
// \title  SpaceMath.hpp
// \brief  Vectors, quaternions and the Mars constants shared by the CubeSat simulator (OrbitSim) and its
//         attitude software (AdcsCtrl). Header only.
//
// Quaternions are [w, x, y, z], unit, and rotate a vector of the body frame into the inertial frame:
// v_inertial = q * v_body * conj(q). The inertial frame is centered on Mars: X towards the Sun (vernal
// direction of this simplified model), Z along the spin axis of Mars.
// ======================================================================

#ifndef MissionTestKit_SpaceMath_HPP
#define MissionTestKit_SpaceMath_HPP

#include <Fw/FPrimeBasicTypes.hpp>

#include <cmath>

namespace MissionTestKit {
namespace Space {

//! Gravitational parameter of Mars [m^3/s^2]
constexpr F64 MARS_MU = 4.282837e13;
//! Equatorial radius of Mars [m]
constexpr F64 MARS_RADIUS = 3396.2e3;
//! J2 (oblateness) of Mars
constexpr F64 MARS_J2 = 1.96045e-3;
//! Rotation rate of Mars (sidereal day 88642.66 s) [rad/s]
constexpr F64 MARS_ROTATION = 7.088218e-5;
//! Pi
constexpr F64 PI = 3.14159265358979323846;

struct Vec {
    F64 x, y, z;
};

inline Vec vec(F64 x, F64 y, F64 z) {
    return Vec{x, y, z};
}
inline Vec operator+(const Vec& a, const Vec& b) {
    return Vec{a.x + b.x, a.y + b.y, a.z + b.z};
}
inline Vec operator-(const Vec& a, const Vec& b) {
    return Vec{a.x - b.x, a.y - b.y, a.z - b.z};
}
inline Vec operator-(const Vec& a) {
    return Vec{-a.x, -a.y, -a.z};
}
inline Vec operator*(F64 k, const Vec& a) {
    return Vec{k * a.x, k * a.y, k * a.z};
}
inline F64 dot(const Vec& a, const Vec& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline Vec cross(const Vec& a, const Vec& b) {
    return Vec{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline F64 norm(const Vec& a) {
    return std::sqrt(dot(a, a));
}
inline Vec unit(const Vec& a) {
    const F64 n = norm(a);
    return (n > 0.0) ? (1.0 / n) * a : Vec{1.0, 0.0, 0.0};
}
//! Angle between two vectors [rad]
inline F64 angle(const Vec& a, const Vec& b) {
    return std::atan2(norm(cross(a, b)), dot(a, b));
}

struct Quat {
    F64 w, x, y, z;
};

inline Quat identity() {
    return Quat{1.0, 0.0, 0.0, 0.0};
}
inline Quat mul(const Quat& a, const Quat& b) {
    return Quat{a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
inline Quat conj(const Quat& q) {
    return Quat{q.w, -q.x, -q.y, -q.z};
}
inline Quat normalized(const Quat& q) {
    const F64 n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return (n > 0.0) ? Quat{q.w / n, q.x / n, q.y / n, q.z / n} : identity();
}
//! Body vector to inertial
inline Vec rotate(const Quat& q, const Vec& v) {
    const Quat r = mul(mul(q, Quat{0.0, v.x, v.y, v.z}), conj(q));
    return Vec{r.x, r.y, r.z};
}
//! Inertial vector to body
inline Vec unrotate(const Quat& q, const Vec& v) {
    return rotate(conj(q), v);
}
//! Rotation of an angle about an axis
inline Quat axisAngle(const Vec& axis, F64 a) {
    const Vec u = unit(axis);
    const F64 s = std::sin(0.5 * a);
    return Quat{std::cos(0.5 * a), s * u.x, s * u.y, s * u.z};
}
//! Integrate the attitude over dt with the body rate w [rad/s]
inline Quat propagate(const Quat& q, const Vec& w, F64 dt) {
    const F64 rate = norm(w);
    if (rate * dt < 1.0e-12) {
        return q;
    }
    return normalized(mul(q, axisAngle(w, rate * dt)));
}
//! Rotation vector (axis times angle) taking the attitude a to the attitude b, in the body frame of a [rad]
inline Vec errorVector(const Quat& a, const Quat& b) {
    Quat e = mul(conj(a), b);
    if (e.w < 0.0) {
        e = Quat{-e.w, -e.x, -e.y, -e.z};
    }
    const F64 s = std::sqrt(e.x * e.x + e.y * e.y + e.z * e.z);
    if (s < 1.0e-12) {
        return Vec{0.0, 0.0, 0.0};
    }
    const F64 a2 = 2.0 * std::atan2(s, e.w);
    return (a2 / s) * Vec{e.x, e.y, e.z};
}
//! Attitude whose body axes X, Y, Z are the given orthonormal inertial vectors
inline Quat fromAxes(const Vec& x, const Vec& y, const Vec& z) {
    // Rotation matrix with columns x, y, z
    const F64 m00 = x.x, m01 = y.x, m02 = z.x;
    const F64 m10 = x.y, m11 = y.y, m12 = z.y;
    const F64 m20 = x.z, m21 = y.z, m22 = z.z;
    const F64 trace = m00 + m11 + m22;
    Quat q;
    if (trace > 0.0) {
        const F64 s = 0.5 / std::sqrt(trace + 1.0);
        q = Quat{0.25 / s, (m21 - m12) * s, (m02 - m20) * s, (m10 - m01) * s};
    } else if ((m00 > m11) && (m00 > m22)) {
        const F64 s = 2.0 * std::sqrt(1.0 + m00 - m11 - m22);
        q = Quat{(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s};
    } else if (m11 > m22) {
        const F64 s = 2.0 * std::sqrt(1.0 + m11 - m00 - m22);
        q = Quat{(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s};
    } else {
        const F64 s = 2.0 * std::sqrt(1.0 + m22 - m00 - m11);
        q = Quat{(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s};
    }
    return normalized(q);
}
//! Attitude pointing the body axis +Z (the camera) along `boresight`, with the body axis +X as close as
//! possible to `secondary` (e.g. the Sun, for the solar panels)
inline Quat pointing(const Vec& boresight, const Vec& secondary) {
    const Vec z = unit(boresight);
    Vec y = cross(z, secondary);
    if (norm(y) < 1.0e-6) {
        y = cross(z, (std::fabs(z.x) < 0.9) ? Vec{1.0, 0.0, 0.0} : Vec{0.0, 1.0, 0.0});
    }
    y = unit(y);
    const Vec x = cross(y, z);
    return fromAxes(x, y, z);
}

//! Gravity of Mars with J2 at an inertial position [m/s^2]
inline Vec gravity(const Vec& r) {
    const F64 d = norm(r);
    const F64 k = -MARS_MU / (d * d * d);
    const F64 z2 = (r.z * r.z) / (d * d);
    const F64 j = 1.5 * MARS_J2 * (MARS_RADIUS * MARS_RADIUS) / (d * d);
    return Vec{k * r.x * (1.0 + j * (1.0 - 5.0 * z2)), k * r.y * (1.0 + j * (1.0 - 5.0 * z2)),
               k * r.z * (1.0 + j * (3.0 - 5.0 * z2))};
}

//! Latitude and east longitude of the point under an inertial position at a time [deg] (Mars turns about Z,
//! its prime meridian along X at time 0)
inline void groundPoint(const Vec& r, F64 time, F64& latitude, F64& longitude) {
    const F64 turn = MARS_ROTATION * time;
    const F64 x = std::cos(turn) * r.x + std::sin(turn) * r.y;
    const F64 y = -std::sin(turn) * r.x + std::cos(turn) * r.y;
    latitude = std::atan2(r.z, std::sqrt(x * x + y * y)) * 180.0 / PI;
    longitude = std::atan2(y, x) * 180.0 / PI;
}

//! Inertial position of a point of the surface of Mars at a time
inline Vec surfacePoint(F64 latitude, F64 longitude, F64 time) {
    const F64 la = latitude * PI / 180.0;
    const F64 lo = longitude * PI / 180.0 + MARS_ROTATION * time;
    return MARS_RADIUS * Vec{std::cos(la) * std::cos(lo), std::cos(la) * std::sin(lo), std::sin(la)};
}

//! The spacecraft at r is in the shadow of Mars (cylindrical shadow, the Sun along `sun`)
inline bool inShadow(const Vec& r, const Vec& sun) {
    const Vec s = unit(sun);
    const F64 along = dot(r, s);
    return (along < 0.0) && (norm(r - along * s) < MARS_RADIUS);
}

}  // namespace Space
}  // namespace MissionTestKit

#endif
