#pragma once

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <time.h>

namespace pikachu_rt {

inline double monotonic_now_s() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

inline int64_t monotonic_now_ns() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + static_cast<int64_t>(ts.tv_nsec);
}

inline void sleep_until_ns(int64_t abs_ns) {
    struct timespec ts {};
    ts.tv_sec = static_cast<time_t>(abs_ns / 1000000000LL);
    ts.tv_nsec = static_cast<long>(abs_ns % 1000000000LL);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {
    }
}

using Vec3d = std::array<double, 3>;
using Quatd = std::array<double, 4>;  // wxyz convention

inline double vec3_norm(const Vec3d& v) {
    return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

inline double quat_norm(const Quatd& q) {
    return std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
}

inline Quatd quat_normalize(const Quatd& q) {
    double n = std::max(quat_norm(q), 1e-12);
    return {q[0] / n, q[1] / n, q[2] / n, q[3] / n};
}

inline Quatd quat_inv(const Quatd& q) {
    return {q[0], -q[1], -q[2], -q[3]};
}

inline Quatd quat_mul(const Quatd& a, const Quatd& b) {
    return {
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    };
}

inline Vec3d cross3(const Vec3d& a, const Vec3d& b) {
    return {
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    };
}

inline Vec3d quat_apply(const Quatd& q, const Vec3d& v) {
    Vec3d xyz{q[1], q[2], q[3]};
    Vec3d c1 = cross3(xyz, v);
    Vec3d t{2.0 * c1[0], 2.0 * c1[1], 2.0 * c1[2]};
    Vec3d c2 = cross3(xyz, t);
    return {
        v[0] + q[0] * t[0] + c2[0],
        v[1] + q[0] * t[1] + c2[1],
        v[2] + q[0] * t[2] + c2[2],
    };
}

inline Vec3d quat_apply_inverse(const Quatd& q, const Vec3d& v) {
    return quat_apply(quat_inv(q), v);
}

inline Quatd yaw_quat(const Quatd& q) {
    double yaw = std::atan2(
        2.0 * (q[0] * q[3] + q[1] * q[2]),
        1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
    double half = 0.5 * yaw;
    return {std::cos(half), 0.0, 0.0, std::sin(half)};
}

inline double heading_from_quat(const Quatd& q) {
    Vec3d fwd = quat_apply(q, {1.0, 0.0, 0.0});
    return std::atan2(fwd[1], fwd[0]);
}

inline Quatd crawl_heading_quat(const Quatd& q) {
    Vec3d fwd = quat_apply(q, {0.0, 0.0, 1.0});
    double yaw = std::atan2(fwd[1], fwd[0]);
    double half = 0.5 * yaw;
    return {std::cos(half), 0.0, 0.0, std::sin(half)};
}

inline std::array<double, 9> matrix_from_quat(const Quatd& q_in) {
    Quatd q = quat_normalize(q_in);
    double w = q[0], x = q[1], y = q[2], z = q[3];
    double s2 = 2.0 / std::max(w * w + x * x + y * y + z * z, 1e-12);
    return {
        1.0 - s2 * (y * y + z * z), s2 * (x * y - w * z),       s2 * (x * z + w * y),
        s2 * (x * y + w * z),       1.0 - s2 * (x * x + z * z), s2 * (y * z - w * x),
        s2 * (x * z - w * y),       s2 * (y * z + w * x),       1.0 - s2 * (x * x + y * y),
    };
}

inline void subtract_frame_transforms(
    const Vec3d& t01, const Quatd& q01,
    const Vec3d& t02, const Quatd& q02,
    Vec3d& t12_out, Quatd& q12_out) {
    Quatd q10 = quat_inv(q01);
    q12_out = quat_mul(q10, q02);
    Vec3d diff{t02[0] - t01[0], t02[1] - t01[1], t02[2] - t01[2]};
    t12_out = quat_apply(q10, diff);
}

inline Vec3d projected_gravity(const Quatd& q) {
    return quat_apply_inverse(q, {0.0, 0.0, -1.0});
}

inline Quatd euler_rpy_to_quat(double roll, double pitch, double yaw) {
    double cr = std::cos(roll * 0.5), sr = std::sin(roll * 0.5);
    double cp = std::cos(pitch * 0.5), sp = std::sin(pitch * 0.5);
    double cy = std::cos(yaw * 0.5), sy = std::sin(yaw * 0.5);
    return quat_normalize({
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    });
}

inline Vec3d quat_to_euler_rpy(const Quatd& q) {
    double w = q[0], x = q[1], y = q[2], z = q[3];
    double roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    double sinp = std::clamp(2.0 * (w * y - z * x), -1.0, 1.0);
    double pitch = std::asin(sinp);
    double yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    return {roll, pitch, yaw};
}

constexpr double kPi = 3.14159265358979323846;
inline double rad2deg(double r) { return r * (180.0 / kPi); }
inline double deg2rad(double d) { return d * (kPi / 180.0); }

}  // namespace pikachu_rt
