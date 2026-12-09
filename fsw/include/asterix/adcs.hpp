#pragma once

#include "asterix/fsm.hpp"
#include "asterix/math_types.hpp"

#include <array>

namespace asterix {

struct AdcsInput {
    float dt_s{0.1f};
    math::Vec3 gyro_meas{};
    math::Vec3 mag_meas_body{};
    math::Vec3 mag_ref_eci{};
    math::Vec3 sun_meas_body{};
    math::Vec3 sun_ref_eci{};
    math::Vec3 nadir_ref_eci{};
    math::Vec3 rw_omega_meas{};
    bool in_eclipse{false};
    bool sun_valid{true};
    FlightMode mode{FlightMode::DETUMBLING};
    PointingTarget target{PointingTarget::NADIR};
    std::array<bool, 3> rw_isolated{false, false, false};
    bool gyro_isolated{false};
    bool thermal_derate{false};
    bool enhanced_desat{false};
};

struct AdcsOutput {
    math::Quat q_est{};
    math::Quat q_target{};
    math::Vec3 omega_est{};
    math::Vec3 gyro_bias_est{};
    math::Vec3 rw_torque_cmd{};
    math::Vec3 mtq_dipole_cmd{};
    float pointing_error_deg{0.0f};
    float mekf_innovation{0.0f};
};

class AdcsController {
public:
    static constexpr float kRwMaxTorqueNm = 0.0020f;
    static constexpr float kMtqMaxDipoleAm2 = 0.40f;
    static constexpr float kRwInertia = 1.5e-5f;
    static constexpr math::Vec3 kSatInertia{0.035f, 0.035f, 0.009f};

    void reset() noexcept;
    AdcsOutput update(const AdcsInput& in) noexcept;

    const math::Quat& q_est() const noexcept { return q_est_; }
    const math::Vec3& gyro_bias() const noexcept { return gyro_bias_; }

private:
    void init_triad(const math::Vec3& mag_b, const math::Vec3& mag_i,
                    const math::Vec3& sun_b, const math::Vec3& sun_i) noexcept;
    void mekf_predict(const math::Vec3& omega, float dt) noexcept;
    float mekf_vector_update(const math::Vec3& v_body, const math::Vec3& v_eci, float r_var) noexcept;
    math::Quat compute_target_quat(const AdcsInput& in) const noexcept;

    bool initialized_{false};
    bool sun_initialized_{false};
    math::Quat q_est_{};
    math::Vec3 gyro_bias_{};
    math::Vec3 omega_est_{};
    math::Mat6 P_{};

    bool has_prev_vecs_{false};
    math::Vec3 prev_mag_unit_{};
    math::Vec3 prev_sun_unit_{};
};

}  // namespace asterix
