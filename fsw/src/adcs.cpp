#include "asterix/adcs.hpp"

#include <algorithm>
#include <cmath>

namespace asterix {
namespace {

math::Quat triad_eci_to_body(const math::Vec3& v1_b, const math::Vec3& v1_i,
                             const math::Vec3& v2_b, const math::Vec3& v2_i,
                             bool& ok) noexcept {
    const math::Vec3 t1_b = math::normalized(v1_b);
    const math::Vec3 t1_i = math::normalized(v1_i);
    const math::Vec3 c_b = math::cross(t1_b, math::normalized(v2_b));
    const math::Vec3 c_i = math::cross(t1_i, math::normalized(v2_i));
    if (math::norm(c_b) < 0.05f || math::norm(c_i) < 0.05f) {
        ok = false;
        return math::Quat{};
    }
    const math::Vec3 t2_b = math::normalized(c_b);
    const math::Vec3 t2_i = math::normalized(c_i);
    const math::Vec3 t3_b = math::cross(t1_b, t2_b);
    const math::Vec3 t3_i = math::cross(t1_i, t2_i);

    // R_bi = [t1_b t2_b t3_b] * [t1_i t2_i t3_i]^T
    math::Mat3 R = math::Mat3::zero();
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            R.at(r, c) = t1_b[r] * t1_i[c] + t2_b[r] * t2_i[c] + t3_b[r] * t3_i[c];
        }
    }
    ok = true;
    return math::rotmat_to_quat(R);
}

math::Quat quat_from_body_axes_in_eci(const math::Vec3& bx, const math::Vec3& by,
                                       const math::Vec3& bz) noexcept {
    // R maps ECI -> Body, so rows of R are body axes expressed in ECI.
    math::Mat3 R{{
        bx.x, bx.y, bx.z,
        by.x, by.y, by.z,
        bz.x, bz.y, bz.z,
    }};
    return math::rotmat_to_quat(R);
}

}  // namespace

void AdcsController::reset() noexcept {
    initialized_ = false;
    sun_initialized_ = false;
    q_est_ = math::Quat{1.0f, 0.0f, 0.0f, 0.0f};
    gyro_bias_ = math::Vec3{0.0f, 0.0f, 0.0f};
    omega_est_ = math::Vec3{0.0f, 0.0f, 0.0f};
    P_ = math::Mat6::identity();
    for (std::size_t i = 0; i < 3; ++i) {
        P_.at(i, i) = 0.08f;
        P_.at(i + 3, i + 3) = 1e-4f;
    }
    has_prev_vecs_ = false;
    prev_mag_unit_ = math::Vec3{};
    prev_sun_unit_ = math::Vec3{};
}

void AdcsController::init_triad(const math::Vec3& mag_b, const math::Vec3& mag_i,
                                const math::Vec3& sun_b, const math::Vec3& sun_i) noexcept {
    bool ok = false;
    const math::Quat q = triad_eci_to_body(mag_b, mag_i, sun_b, sun_i, ok);
    if (ok) {
        q_est_ = q;
        initialized_ = true;
        sun_initialized_ = true;
        P_ = math::Mat6::identity();
        for (std::size_t i = 0; i < 3; ++i) {
            P_.at(i, i) = 0.005f;
            P_.at(i + 3, i + 3) = 1e-4f;
        }
    }
}

void AdcsController::mekf_predict(const math::Vec3& omega, float dt) noexcept {
    const math::Quat dq = math::quat_from_small_angle(omega * dt);
    q_est_ = math::quat_mul(q_est_, dq).normalized();

    // Discrete state transition F = I + F_c * dt
    math::Mat6 F = math::Mat6::identity();
    const math::Mat3 wx = math::skew(omega);
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            F.at(r, c) -= wx.at(r, c) * dt;
        }
        F.at(r, r + 3) = -dt;
    }

    math::Mat6 FP{};
    for (std::size_t r = 0; r < 6; ++r) {
        for (std::size_t c = 0; c < 6; ++c) {
            float sum = 0.0f;
            for (std::size_t k = 0; k < 6; ++k) {
                sum += F.at(r, k) * P_.at(k, c);
            }
            FP.at(r, c) = sum;
        }
    }

    math::Mat6 Pn{};
    for (std::size_t r = 0; r < 6; ++r) {
        for (std::size_t c = 0; c < 6; ++c) {
            float sum = 0.0f;
            for (std::size_t k = 0; k < 6; ++k) {
                sum += FP.at(r, k) * F.at(c, k);
            }
            Pn.at(r, c) = sum;
        }
    }

    const float q_att = 1.5e-5f * dt;
    const float q_bias = 1.0e-7f * dt;
    for (std::size_t i = 0; i < 3; ++i) {
        Pn.at(i, i) += q_att;
        Pn.at(i + 3, i + 3) += q_bias;
    }
    P_ = Pn;
}

float AdcsController::mekf_vector_update(const math::Vec3& v_body, const math::Vec3& v_eci,
                                         float r_var) noexcept {
    const float nb = math::norm(v_body);
    const float ni = math::norm(v_eci);
    if (nb < 1e-8f || ni < 1e-8f) {
        return 0.0f;
    }

    const math::Vec3 z = v_body / nb;
    const math::Vec3 v_hat = math::rotate_eci_to_body(q_est_, v_eci / ni);
    const math::Vec3 innov = z - v_hat;
    const float innov_norm = math::norm(innov);

    // Measurement Jacobian H = [skew(v_hat), 0_{3x3}]
    const math::Mat3 H0 = math::skew(v_hat);

    // P_H0t = P[:, 0:3] * H0^T  (6x3)
    float PHt[6][3]{};
    for (std::size_t r = 0; r < 6; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            float s = 0.0f;
            for (std::size_t k = 0; k < 3; ++k) {
                s += P_.at(r, k) * H0.at(c, k);
            }
            PHt[r][c] = s;
        }
    }

    // S = H0 * PHt[0:3][:] + R  (3x3)
    math::Mat3 S = math::Mat3::zero();
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            float s = (r == c) ? r_var : 0.0f;
            for (std::size_t k = 0; k < 3; ++k) {
                s += H0.at(r, k) * PHt[k][c];
            }
            S.at(r, c) = s;
        }
    }

    math::Mat3 S_inv{};
    if (!math::invert_mat3(S, S_inv)) {
        return innov_norm;
    }

    // Kalman gain K = PHt * S_inv (6x3)
    float K[6][3]{};
    for (std::size_t r = 0; r < 6; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            float s = 0.0f;
            for (std::size_t k = 0; k < 3; ++k) {
                s += PHt[r][k] * S_inv.at(k, c);
            }
            K[r][c] = s;
        }
    }

    // State error dx = K * innov
    float dx[6]{};
    for (std::size_t r = 0; r < 6; ++r) {
        dx[r] = K[r][0] * innov.x + K[r][1] * innov.y + K[r][2] * innov.z;
    }

    const math::Vec3 dtheta{
        std::clamp(dx[0], -0.35f, 0.35f),
        std::clamp(dx[1], -0.35f, 0.35f),
        std::clamp(dx[2], -0.35f, 0.35f),
    };
    q_est_ = math::quat_mul(q_est_, math::quat_from_small_angle(dtheta)).normalized();

    gyro_bias_.x = std::clamp(gyro_bias_.x + dx[3], -0.05f, 0.05f);
    gyro_bias_.y = std::clamp(gyro_bias_.y + dx[4], -0.05f, 0.05f);
    gyro_bias_.z = std::clamp(gyro_bias_.z + dx[5], -0.05f, 0.05f);

    // Covariance update P = (I - K*H) * P
    math::Mat6 Pn{};
    for (std::size_t r = 0; r < 6; ++r) {
        for (std::size_t c = 0; c < 6; ++c) {
            float kh_p = 0.0f;
            for (std::size_t k = 0; k < 3; ++k) {
                const float kh_rk = K[r][0] * H0.at(0, k) + K[r][1] * H0.at(1, k) + K[r][2] * H0.at(2, k);
                kh_p += kh_rk * P_.at(k, c);
            }
            Pn.at(r, c) = P_.at(r, c) - kh_p;
        }
    }
    // Symmetrize for numerical stability
    for (std::size_t r = 0; r < 6; ++r) {
        for (std::size_t c = r; c < 6; ++c) {
            const float avg = 0.5f * (Pn.at(r, c) + Pn.at(c, r));
            P_.at(r, c) = avg;
            P_.at(c, r) = avg;
        }
    }
    return innov_norm;
}

math::Quat AdcsController::compute_target_quat(const AdcsInput& in) const noexcept {
    const math::Vec3 nadir = math::normalized(in.nadir_ref_eci, {0.0f, 0.0f, -1.0f});
    const math::Vec3 sun = math::normalized(in.sun_ref_eci, {1.0f, 0.0f, 0.0f});

    auto pick_ortho = [](const math::Vec3& primary, const math::Vec3& hint) -> math::Vec3 {
        math::Vec3 c = math::cross(primary, hint);
        if (math::norm(c) < 0.05f) {
            const math::Vec3 alt = (std::fabs(primary.x) < 0.8f) ? math::Vec3{1.0f, 0.0f, 0.0f}
                                                                 : math::Vec3{0.0f, 1.0f, 0.0f};
            c = math::cross(primary, alt);
        }
        return math::normalized(c);
    };

    if (in.target == PointingTarget::SUN) {
        // +X solar array pointed to Sun, +Z towards nadir plane
        const math::Vec3 bx = sun;
        const math::Vec3 by = pick_ortho(nadir, bx);
        const math::Vec3 bz = math::normalized(math::cross(bx, by));
        return quat_from_body_axes_in_eci(bx, math::normalized(math::cross(bz, bx)), bz);
    }

    if (in.target == PointingTarget::THERMAL_SAFE) {
        // +Y pointed toward Sun so solar panels (+X) are edge-on (minimal thermal load)
        const math::Vec3 by = sun;
        const math::Vec3 bx = pick_ortho(by, nadir);
        const math::Vec3 bz = math::normalized(math::cross(bx, by));
        return quat_from_body_axes_in_eci(bx, by, bz);
    }

    // Default NADIR: +Z payload faces nadir, +X solar panel biased toward Sun
    const math::Vec3 bz = nadir;
    const math::Vec3 by = pick_ortho(bz, sun);
    const math::Vec3 bx = math::normalized(math::cross(by, bz));
    return quat_from_body_axes_in_eci(bx, by, bz);
}

AdcsOutput AdcsController::update(const AdcsInput& in) noexcept {
    AdcsOutput out{};
    const float dt = std::clamp(in.dt_s, 0.005f, 1.0f);

    bool just_sun_initialized = false;
    if (!sun_initialized_ && in.sun_valid && !in.in_eclipse && !in.gyro_isolated) {
        init_triad(in.mag_meas_body, in.mag_ref_eci, in.sun_meas_body, in.sun_ref_eci);
        just_sun_initialized = sun_initialized_;
    }

    if (!initialized_) {
        // Coarse single-vector alignment on magnetic field if starting in eclipse
            const math::Vec3 mb = math::normalized(in.mag_meas_body);
            const math::Vec3 mi = math::normalized(in.mag_ref_eci);
            const math::Vec3 axis = math::cross(mi, mb);
            const float s = math::norm(axis);
            const float c = math::dot(mi, mb);
            if (s > 1e-4f) {
                const float angle = std::atan2(s, c);
                q_est_ = math::quat_from_small_angle(math::normalized(axis) * (-angle));
            }
            initialized_ = true;
        }

    float max_innov = 0.0f;
    if (!in.gyro_isolated) {
        omega_est_ = in.gyro_meas - gyro_bias_;
        mekf_predict(omega_est_, dt);

        const float mag_innov = mekf_vector_update(in.mag_meas_body, in.mag_ref_eci, 0.025f * 0.025f);
        max_innov = mag_innov;
        if (in.sun_valid && !in.in_eclipse) {
            const float sun_innov = mekf_vector_update(in.sun_meas_body, in.sun_ref_eci, 0.015f * 0.015f);
            max_innov = std::max(max_innov, sun_innov);
        }
        if (just_sun_initialized) {
            max_innov = 0.0f;
        }
    } else {
        // Degraded gyro-free mode (FDIR-03 recovery): TRIAD + vector-rate estimation
        const math::Vec3 mag_u = math::normalized(in.mag_meas_body);
        const math::Vec3 sun_u = math::normalized(in.sun_meas_body);
        if (in.sun_valid && !in.in_eclipse) {
            bool ok = false;
            const math::Quat q_triad = triad_eci_to_body(in.mag_meas_body, in.mag_ref_eci,
                                                         in.sun_meas_body, in.sun_ref_eci, ok);
            if (ok) {
                const float alpha = 0.45f;
                const float sign = (q_est_.w * q_triad.w + q_est_.x * q_triad.x +
                                    q_est_.y * q_triad.y + q_est_.z * q_triad.z) < 0.0f
                                       ? -1.0f
                                       : 1.0f;
                q_est_ = math::Quat{
                    (1.0f - alpha) * q_est_.w + alpha * sign * q_triad.w,
                    (1.0f - alpha) * q_est_.x + alpha * sign * q_triad.x,
                    (1.0f - alpha) * q_est_.y + alpha * sign * q_triad.y,
                    (1.0f - alpha) * q_est_.z + alpha * sign * q_triad.z,
                }.normalized();
            }
            if (has_prev_vecs_) {
                const math::Vec3 dm = (mag_u - prev_mag_unit_) / dt;
                const math::Vec3 ds = (sun_u - prev_sun_unit_) / dt;
                // v_dot = -omega x v  =>  v x v_dot = omega - (omega . v) v
                const math::Vec3 w_est_raw = 0.5f * (math::cross(mag_u, dm) + math::cross(sun_u, ds));
                omega_est_ = 0.7f * omega_est_ + 0.3f * math::clamp_vec(w_est_raw, 1.0f);
            }
            prev_sun_unit_ = sun_u;
        } else {
            // In eclipse without gyro: propagate with damped rate estimate and mag update
            mekf_predict(omega_est_, dt);
            mekf_vector_update(in.mag_meas_body, in.mag_ref_eci, 0.02f * 0.02f);
            if (has_prev_vecs_) {
                const math::Vec3 dm = (mag_u - prev_mag_unit_) / dt;
                omega_est_ = 0.8f * omega_est_ + 0.2f * math::clamp_vec(math::cross(mag_u, dm), 0.5f);
            }
        }
        prev_mag_unit_ = mag_u;
        has_prev_vecs_ = true;
    }

    const math::Quat q_target = compute_target_quat(in);
    const float pointing_err_deg = math::quat_angle_deg(q_est_, q_target);

    math::Vec3 rw_torque{};
    math::Vec3 mtq_dipole{};
    const float b_sq = math::norm_sq(in.mag_meas_body) + 1e-12f;

    if (in.mode == FlightMode::BOOT) {
        // Passive during 3-tick boot sequence
    } else if (in.mode == FlightMode::DETUMBLING) {
        // Hybrid detumbling: B-dot magnetorquers + gentle RW rate damping on B-parallel components
        const float k_bdot = 3.0e-3f;
        const math::Vec3 H_rw = in.rw_omega_meas * kRwInertia;
        const math::Vec3 m_bdot = (k_bdot / b_sq) * math::cross(omega_est_, in.mag_meas_body);
        const math::Vec3 m_desat = (0.015f / b_sq) * math::cross(H_rw, in.mag_meas_body);
        mtq_dipole = math::clamp_vec(m_bdot + m_desat, kMtqMaxDipoleAm2);

        for (std::size_t i = 0; i < 3; ++i) {
            if (!in.rw_isolated[i] && std::fabs(in.rw_omega_meas[i]) < 320.0f) {
                rw_torque[i] = std::clamp(-0.008f * omega_est_[i], -0.0008f, 0.0008f);
            } else {
                rw_torque[i] = 0.0f;
            }
        }
    } else {
        // 3-axis Attitude Control: Quaternion PD + Gyroscopic Feedforward
        math::Quat q_err = math::quat_mul(q_target.conjugate(), q_est_);
        if (q_err.w < 0.0f) {
            q_err = {-q_err.w, -q_err.x, -q_err.y, -q_err.z};
        }
        const math::Vec3 err_vec{q_err.x, q_err.y, q_err.z};

        const math::Vec3 kp{0.007f, 0.007f, 0.0025f};
        const math::Vec3 kd{0.022f, 0.022f, 0.008f};

        const math::Vec3 H_sat{
            kSatInertia.x * omega_est_.x,
            kSatInertia.y * omega_est_.y,
            kSatInertia.z * omega_est_.z,
        };
        const math::Vec3 H_rw = in.rw_omega_meas * kRwInertia;
        const math::Vec3 gyro_ff = math::cross(omega_est_, H_sat + H_rw);

        const float torque_limit = in.thermal_derate ? (0.5f * kRwMaxTorqueNm) : kRwMaxTorqueNm;
        for (std::size_t i = 0; i < 3; ++i) {
            if (in.rw_isolated[i]) {
                rw_torque[i] = 0.0f;
            } else {
                const float cmd = -kp[i] * err_vec[i] - kd[i] * omega_est_[i] + gyro_ff[i];
                rw_torque[i] = std::clamp(cmd, -torque_limit, torque_limit);
            }
        }

        // Continuous magnetic momentum dumping (enhanced if an RW is isolated)
        const float k_desat = in.enhanced_desat ? 0.045f : 0.015f;
        mtq_dipole = math::clamp_vec((k_desat / b_sq) * math::cross(H_rw, in.mag_meas_body),
                                     kMtqMaxDipoleAm2);

        // If an RW axis is isolated (FDIR-02), allow MTQ to assist attitude control on that axis
        if (in.enhanced_desat) {
            math::Vec3 assist_tau{};
            for (std::size_t i = 0; i < 3; ++i) {
                if (in.rw_isolated[i]) {
                    assist_tau[i] = -kp[i] * err_vec[i] - kd[i] * omega_est_[i];
                }
            }
            const math::Vec3 m_assist = math::clamp_vec((1.0f / b_sq) * math::cross(in.mag_meas_body, assist_tau),
                                                        kMtqMaxDipoleAm2);
            mtq_dipole = math::clamp_vec(mtq_dipole + m_assist, kMtqMaxDipoleAm2);
        }
    }

    out.q_est = q_est_;
    out.q_target = q_target;
    out.omega_est = omega_est_;
    out.gyro_bias_est = gyro_bias_;
    out.rw_torque_cmd = rw_torque;
    out.mtq_dipole_cmd = mtq_dipole;
    out.pointing_error_deg = pointing_err_deg;
    out.mekf_innovation = max_innov;
    return out;
}

}  // namespace asterix
