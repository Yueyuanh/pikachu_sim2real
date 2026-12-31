#pragma once

#include "pikachu_rt/types.hpp"

#include <array>
#include <string>
#include <vector>

namespace pikachu_rt {

struct ArbiterStats {
    uint64_t slew_clamp_count = 0;
    uint64_t mit_reject_count = 0;
    bool estop_triggered = false;
    std::string last_trip_reason;
    double worst_mos_temp_c = 0.0;
    double worst_rotor_temp_c = 0.0;
    std::vector<std::string> fault_joints;
};

struct ArbiterResult {
    bool ok = false;
    std::string trip_reason;
    std::array<MitCommand, kNumJoints> safe_dm{};
    std::array<double, kNumJoints> safe_servo{};
    std::array<bool, kNumJoints> has_servo{};
};

class SafetyArbiter {
public:
    SafetyArbiter(const std::vector<JointSpec>& policy_joints, const SafetyConfig& safety);

    void reset_history();
    void clear_trip();
    const ArbiterStats& stats() const { return stats_; }

    std::string check_hardware_health(const HardwareSnapshot& snap);
    std::string check_measured_limits(const HardwareSnapshot& snap) const;

    ArbiterResult filter_commands(
        const std::array<MitCommand, kNumJoints>& dm_cmds,
        const std::array<double, kNumJoints>& servo_targets,
        const HardwareSnapshot& snap,
        double torque_scale,
        bool disable_slew_for_damping,
        bool rl_policy_mode,
        bool ignore_tracking_err);

    static std::string validate_mit_limits(const JointSpec& j, double kp, double kd,
                                           double q, double dq, double tau);

private:
    std::vector<JointSpec> joints_;  // policy_idx order (0..22)
    SafetyConfig safety_;
    ArbiterStats stats_;
    std::array<bool, kNumJoints> has_prev_q_{};
    std::array<double, kNumJoints> prev_q_cmd_{};
};

}  // namespace pikachu_rt
