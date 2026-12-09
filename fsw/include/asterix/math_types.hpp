#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace asterix::math {

inline constexpr float kPi = 3.14159265358979323846f;
inline constexpr float kDegToRad = kPi / 180.0f;
inline constexpr float kRadToDeg = 180.0f / kPi;

struct Vec3 {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};

    constexpr Vec3 operator+(const Vec3& o) const noexcept { return {x + o.x, y + o.y, z + o.z}; }
    constexpr Vec3 operator-(const Vec3& o) const noexcept { return {x - o.x, y - o.y, z - o.z}; }
    constexpr Vec3 operator-() const noexcept { return {-x, -y, -z}; }
    constexpr Vec3 operator*(float s) const noexcept { return {x * s, y * s, z * s}; }
    constexpr Vec3 operator/(float s) const noexcept { return {x / s, y / s, z / s}; }

    Vec3& operator+=(const Vec3& o) noexcept {
        x += o.x;
        y += o.y;
        z += o.z;
        return *this;
    }

    float& operator[](std::size_t i) noexcept { return i == 0 ? x : (i == 1 ? y : z); }
    float operator[](std::size_t i) const noexcept { return i == 0 ? x : (i == 1 ? y : z); }
};

inline constexpr Vec3 operator*(float s, const Vec3& v) noexcept { return v * s; }

inline constexpr float dot(const Vec3& a, const Vec3& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline constexpr Vec3 cross(const Vec3& a, const Vec3& b) noexcept {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

inline float norm_sq(const Vec3& v) noexcept { return dot(v, v); }
inline float norm(const Vec3& v) noexcept { return std::sqrt(norm_sq(v)); }

inline Vec3 normalized(const Vec3& v, const Vec3& fallback = {1.0f, 0.0f, 0.0f}) noexcept {
    const float n = norm(v);
    if (n < 1e-9f) {
        return fallback;
    }
    return v / n;
}

inline Vec3 clamp_vec(const Vec3& v, float limit) noexcept {
    return {
        std::clamp(v.x, -limit, limit),
        std::clamp(v.y, -limit, limit),
        std::clamp(v.z, -limit, limit),
    };
}

struct Mat3 {
    std::array<float, 9> m{1, 0, 0, 0, 1, 0, 0, 0, 1};

    float& at(std::size_t r, std::size_t c) noexcept { return m[r * 3 + c]; }
    float at(std::size_t r, std::size_t c) const noexcept { return m[r * 3 + c]; }

    static constexpr Mat3 identity() noexcept { return Mat3{}; }
    static constexpr Mat3 zero() noexcept { return Mat3{{0, 0, 0, 0, 0, 0, 0, 0, 0}}; }
};

inline Vec3 mat3_mul_vec(const Mat3& A, const Vec3& v) noexcept {
    return {
        A.at(0, 0) * v.x + A.at(0, 1) * v.y + A.at(0, 2) * v.z,
        A.at(1, 0) * v.x + A.at(1, 1) * v.y + A.at(1, 2) * v.z,
        A.at(2, 0) * v.x + A.at(2, 1) * v.y + A.at(2, 2) * v.z,
    };
}

inline Mat3 skew(const Vec3& v) noexcept {
    return Mat3{{
        0.0f, -v.z, v.y,
        v.z, 0.0f, -v.x,
        -v.y, v.x, 0.0f,
    }};
}

inline bool invert_mat3(const Mat3& A, Mat3& inv) noexcept {
    const float a00 = A.at(0, 0), a01 = A.at(0, 1), a02 = A.at(0, 2);
    const float a10 = A.at(1, 0), a11 = A.at(1, 1), a12 = A.at(1, 2);
    const float a20 = A.at(2, 0), a21 = A.at(2, 1), a22 = A.at(2, 2);

    const float c00 = a11 * a22 - a12 * a21;
    const float c01 = -(a10 * a22 - a12 * a20);
    const float c02 = a10 * a21 - a11 * a20;
    const float det = a00 * c00 + a01 * c01 + a02 * c02;
    if (std::fabs(det) < 1e-12f) {
        return false;
    }
    const float inv_det = 1.0f / det;
    inv.at(0, 0) = c00 * inv_det;
    inv.at(0, 1) = -(a01 * a22 - a02 * a21) * inv_det;
    inv.at(0, 2) = (a01 * a12 - a02 * a11) * inv_det;
    inv.at(1, 0) = c01 * inv_det;
    inv.at(1, 1) = (a00 * a22 - a02 * a20) * inv_det;
    inv.at(1, 2) = -(a00 * a12 - a02 * a10) * inv_det;
    inv.at(2, 0) = c02 * inv_det;
    inv.at(2, 1) = -(a00 * a21 - a01 * a20) * inv_det;
    inv.at(2, 2) = (a00 * a11 - a01 * a10) * inv_det;
    return true;
}

/// Hamilton quaternion [w, x, y, z] representing ECI -> Body frame transformation:
/// v_body = R(q) * v_eci, and q_dot = 0.5 * q * (0, omega_body).
struct Quat {
    float w{1.0f};
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};

    constexpr Quat conjugate() const noexcept { return {w, -x, -y, -z}; }

    Quat normalized() const noexcept {
        const float n = std::sqrt(w * w + x * x + y * y + z * z);
        if (n < 1e-9f) {
            return {1.0f, 0.0f, 0.0f, 0.0f};
        }
        const float inv = 1.0f / n;
        if (w < 0.0f) {
            return {-w * inv, -x * inv, -y * inv, -z * inv};
        }
        return {w * inv, x * inv, y * inv, z * inv};
    }
};

inline Quat quat_mul(const Quat& a, const Quat& b) noexcept {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

/// Direction cosine matrix R(q) mapping v_eci -> v_body.
inline Mat3 quat_to_rotmat(const Quat& q_in) noexcept {
    const Quat q = q_in.normalized();
    const float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    return Mat3{{
        1.0f - 2.0f * (yy + zz), 2.0f * (xy + wz), 2.0f * (xz - wy),
        2.0f * (xy - wz), 1.0f - 2.0f * (xx + zz), 2.0f * (yz + wx),
        2.0f * (xz + wy), 2.0f * (yz - wx), 1.0f - 2.0f * (xx + yy),
    }};
}

inline Vec3 rotate_eci_to_body(const Quat& q, const Vec3& v_eci) noexcept {
    return mat3_mul_vec(quat_to_rotmat(q), v_eci);
}

inline Quat rotmat_to_quat(const Mat3& R) noexcept {
    const float trace = R.at(0, 0) + R.at(1, 1) + R.at(2, 2);
    Quat q{};
    if (trace > 0.0f) {
        const float s = 2.0f * std::sqrt(trace + 1.0f);
        q.w = 0.25f * s;
        q.x = (R.at(1, 2) - R.at(2, 1)) / s;
        q.y = (R.at(2, 0) - R.at(0, 2)) / s;
        q.z = (R.at(0, 1) - R.at(1, 0)) / s;
    } else if (R.at(0, 0) > R.at(1, 1) && R.at(0, 0) > R.at(2, 2)) {
        const float s = 2.0f * std::sqrt(1.0f + R.at(0, 0) - R.at(1, 1) - R.at(2, 2));
        q.w = (R.at(1, 2) - R.at(2, 1)) / s;
        q.x = 0.25f * s;
        q.y = (R.at(0, 1) + R.at(1, 0)) / s;
        q.z = (R.at(0, 2) + R.at(2, 0)) / s;
    } else if (R.at(1, 1) > R.at(2, 2)) {
        const float s = 2.0f * std::sqrt(1.0f + R.at(1, 1) - R.at(0, 0) - R.at(2, 2));
        q.w = (R.at(2, 0) - R.at(0, 2)) / s;
        q.x = (R.at(0, 1) + R.at(1, 0)) / s;
        q.y = 0.25f * s;
        q.z = (R.at(1, 2) + R.at(2, 1)) / s;
    } else {
        const float s = 2.0f * std::sqrt(1.0f + R.at(2, 2) - R.at(0, 0) - R.at(1, 1));
        q.w = (R.at(0, 1) - R.at(1, 0)) / s;
        q.x = (R.at(0, 2) + R.at(2, 0)) / s;
        q.y = (R.at(1, 2) + R.at(2, 1)) / s;
        q.z = 0.25f * s;
    }
    return q.normalized();
}

inline Quat quat_from_small_angle(const Vec3& dtheta) noexcept {
    const float angle = norm(dtheta);
    if (angle < 1e-8f) {
        return Quat{1.0f, 0.5f * dtheta.x, 0.5f * dtheta.y, 0.5f * dtheta.z}.normalized();
    }
    const float half = 0.5f * angle;
    const float s = std::sin(half) / angle;
    return Quat{std::cos(half), dtheta.x * s, dtheta.y * s, dtheta.z * s}.normalized();
}

inline float quat_angle_deg(const Quat& a, const Quat& b) noexcept {
    const float d = std::clamp(
        std::fabs(a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z),
        0.0f, 1.0f);
    return 2.0f * std::acos(d) * kRadToDeg;
}

struct Mat6 {
    std::array<float, 36> m{};

    float& at(std::size_t r, std::size_t c) noexcept { return m[r * 6 + c]; }
    float at(std::size_t r, std::size_t c) const noexcept { return m[r * 6 + c]; }

    static Mat6 identity() noexcept {
        Mat6 M{};
        for (std::size_t i = 0; i < 6; ++i) {
            M.at(i, i) = 1.0f;
        }
        return M;
    }
};

}  // namespace asterix::math
