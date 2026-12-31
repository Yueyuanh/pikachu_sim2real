#include "pikachu_rt/safety_arbiter.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace pikachu_rt {

SafetyArbiter::SafetyArbiter(const std::vector<JointSpec>& policy_joints, const SafetyConfig& safety)
    : joints_(policy_joints), safety_(safety) {
    reset_history();
}

void SafetyArbiter::reset_history() {
    has_prev_q_.fill(false);
    prev_q_cmd_.fill(0.0);
}

void SafetyArbiter::clear_trip() {
    stats_.estop_triggered = false;
    stats_.last_trip_reason.clear();
    stats_.fault_joints.clear();
}

std::string SafetyArbiter::validate_mit_limits(
    const JointSpec& j, double kp, double kd, double q, double dq, double tau) {
    if (!std::isfinite(kp) || !std::isfinite(kd) || !std::isfinite(q) ||
        !std::isfinite(dq) || !std::isfinite(tau)) {
        return j.name + " MIT 指令含 NaN/Inf";
    }
    if (!j.is_dm_motor) return "";
    const auto& lim = j.mit_limits;
    double r = j.external_ratio;
    double r2 = r * r;
    double kp_m = kp / r2;
    double kd_m = kd / r2;
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3);
    if (kp_m < lim.kp_min || kp_m > lim.kp_max) {
        oss << j.name << " kp_motor=" << kp_m << " 超出 [" << lim.kp_min << ", " << lim.kp_max << "]";
        return oss.str();
    }
    if (kd_m < lim.kd_min || kd_m > lim.kd_max) {
        oss << j.name << " kd_motor=" << kd_m << " 超出 [" << lim.kd_min << ", " << lim.kd_max << "]";
        return oss.str();
    }
    double q_m = j.motor_zero_rad + j.direction * q * r;
    double dq_m = j.direction * dq * r;
    double tau_m = j.direction * tau / r;
    if (std::abs(q_m) > lim.p_max) {
        oss << j.name << " q_motor=" << q_m << " 超出 " << j.actuator_name << " P_MAX=±" << lim.p_max;
        return oss.str();
    }
    if (std::abs(dq_m) > lim.v_max) {
        oss << j.name << " dq_motor=" << dq_m << " 超出 " << j.actuator_name << " V_MAX=±" << lim.v_max;
        return oss.str();
    }
    if (std::abs(tau_m) > lim.t_max) {
        oss << j.name << " tau_motor=" << tau_m << " 超出 " << j.actuator_name << " T_MAX=±" << lim.t_max;
        return oss.str();
    }
    return "";
}

std::string SafetyArbiter::check_hardware_health(const HardwareSnapshot& snap) {
    double worst_mos = 0.0, worst_rot = 0.0;
    std::vector<std::string> faults;
    for (const auto& j : joints_) {
        if (!j.is_dm_motor) continue;
        const auto& ms = snap.dm_by_policy[j.policy_idx];
        if (!ms.online || ms.age_ms < 0.0 || ms.age_ms > safety_.can_timeout_ms) {
            faults.push_back(j.name + ":离线或过期");
            continue;
        }
        worst_mos = std::max(worst_mos, static_cast<double>(ms.t_mos));
        worst_rot = std::max(worst_rot, static_cast<double>(ms.t_rotor));
        if (!std::isfinite(ms.q) || !std::isfinite(ms.dq) || !std::isfinite(ms.tau) ||
            !std::isfinite(ms.t_mos) || !std::isfinite(ms.t_rotor)) {
            faults.push_back(j.name + ":NaN");
        } else if (ms.err >= safety_.hw_error_estop_threshold) {
            std::ostringstream oss;
            oss << j.name << ":ERR=0x" << std::uppercase << std::hex << std::setw(2) << std::setfill('0') << ms.err;
            faults.push_back(oss.str());
        } else if (ms.t_mos >= safety_.max_mos_temp_c) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(1) << j.name << ":MOS=" << ms.t_mos << "°C";
            faults.push_back(oss.str());
        } else if (ms.t_rotor >= safety_.max_rotor_temp_c) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(1) << j.name << ":ROT=" << ms.t_rotor << "°C";
            faults.push_back(oss.str());
        }
    }
    stats_.worst_mos_temp_c = worst_mos;
    stats_.worst_rotor_temp_c = worst_rot;
    stats_.fault_joints = faults;
    if (!faults.empty()) {
        std::string reason = "硬件故障/过温保护触发: ";
        for (size_t i = 0; i < std::min<size_t>(4, faults.size()); ++i) {
            if (i > 0) reason += ", ";
            reason += faults[i];
        }
        stats_.estop_triggered = true;
        stats_.last_trip_reason = reason;
        return reason;
    }
    return "";
}

std::string SafetyArbiter::check_measured_limits(const HardwareSnapshot& snap) const {
    for (const auto& j : joints_) {
        if (j.is_dm_motor) {
            const auto& ms = snap.dm_by_policy[j.policy_idx];
            if (!std::isfinite(ms.q) || !std::isfinite(ms.dq)) return j.name + " 反馈含 NaN/Inf";
        } else {
            const auto& ss = snap.servo_by_policy[j.policy_idx];
            if (!std::isfinite(ss.q) || !std::isfinite(ss.dq)) return j.name + " 反馈含 NaN/Inf";
        }
    }
    return "";
}

ArbiterResult SafetyArbiter::filter_commands(
    const std::array<MitCommand, kNumJoints>& dm_cmds,
    const std::array<double, kNumJoints>& servo_targets,
    const HardwareSnapshot& snap,
    double torque_scale,
    bool disable_slew_for_damping,
    bool rl_policy_mode,
    bool ignore_tracking_err) {
    ArbiterResult res{};
    std::string health_err = check_hardware_health(snap);
    if (!health_err.empty()) {
        res.trip_reason = health_err;
        return res;
    }
    if (!rl_policy_mode) {
        std::string lim_err = check_measured_limits(snap);
        if (!lim_err.empty()) {
            stats_.estop_triggered = true;
            stats_.last_trip_reason = lim_err;
            res.trip_reason = lim_err;
            return res;
        }
    }
    if (torque_scale != 1.0) {
        res.trip_reason = "禁止全局缩放电机增益";
        return res;
    }

    // Validate all inputs finite first
    for (const auto& j : joints_) {
        int p = j.policy_idx;
        if (j.is_dm_motor && dm_cmds[p].active) {
            const auto& c = dm_cmds[p];
            if (!std::isfinite(c.kp) || !std::isfinite(c.kd) || !std::isfinite(c.q_des) ||
                !std::isfinite(c.dq_des) || !std::isfinite(c.tau_ff)) {
                stats_.estop_triggered = true;
                stats_.mit_reject_count += 1;
                stats_.last_trip_reason = j.name + " 控制指令含 NaN/Inf";
                res.trip_reason = stats_.last_trip_reason;
                return res;
            }
        } else if (j.is_servo) {
            if (!std::isfinite(servo_targets[p])) {
                stats_.estop_triggered = true;
                stats_.last_trip_reason = j.name + " 舵机目标含 NaN/Inf";
                res.trip_reason = stats_.last_trip_reason;
                return res;
            }
        }
    }

    for (const auto& j : joints_) {
        int p = j.policy_idx;
        if (j.is_dm_motor) {
            if (!dm_cmds[p].active) continue;
            double kp = dm_cmds[p].kp;
            double kd = dm_cmds[p].kd;
            double q_des = dm_cmds[p].q_des;
            double dq = dm_cmds[p].dq_des;
            double tau_ff = dm_cmds[p].tau_ff;

            if (!disable_slew_for_damping && !rl_policy_mode && kp > 0.0) {
                double prev_q = has_prev_q_[p] ? prev_q_cmd_[p] : snap.dm_by_policy[p].q;
                double step = q_des - prev_q;
                if (std::abs(step) > safety_.max_target_step_rad) {
                    q_des = prev_q + std::copysign(safety_.max_target_step_rad, step);
                    stats_.slew_clamp_count += 1;
                }
            }

            if (kp > 0.0 && !rl_policy_mode && !ignore_tracking_err) {
                double measured = snap.dm_by_policy[p].q;
                double err = std::abs(q_des - measured);
                if (err > safety_.max_joint_pos_err_rad) {
                    std::ostringstream oss;
                    oss << std::fixed << std::setprecision(3)
                        << j.name << " 跟踪误差超限 " << err << " > " << safety_.max_joint_pos_err_rad
                        << " rad（目标 " << q_des << "，反馈 " << measured << "）";
                    stats_.estop_triggered = true;
                    stats_.last_trip_reason = oss.str();
                    res.trip_reason = stats_.last_trip_reason;
                    return res;
                }
            }

            double eff_cap = std::min(j.effort_limit_nm, j.mit_limits.t_max);
            double tau_s = std::clamp(tau_ff, -eff_cap, eff_cap);

            std::string mit_err = validate_mit_limits(j, kp, kd, q_des, dq, tau_s);
            if (!mit_err.empty()) {
                stats_.mit_reject_count += 1;
                stats_.estop_triggered = true;
                stats_.last_trip_reason = mit_err;
                res.trip_reason = mit_err;
                return res;
            }

            has_prev_q_[p] = true;
            prev_q_cmd_[p] = q_des;
            res.safe_dm[p] = {
                static_cast<float>(kp), static_cast<float>(kd),
                static_cast<float>(q_des), static_cast<float>(dq),
                static_cast<float>(tau_s), true};
        } else if (j.is_servo) {
            double q_s = std::clamp(servo_targets[p], j.jnt_range_lo, j.jnt_range_hi);
            if (!disable_slew_for_damping && !rl_policy_mode) {
                double prev_q = has_prev_q_[p] ? prev_q_cmd_[p] : snap.servo_by_policy[p].q;
                double step = q_s - prev_q;
                if (std::abs(step) > safety_.max_target_step_rad) {
                    q_s = prev_q + std::copysign(safety_.max_target_step_rad, step);
                    stats_.slew_clamp_count += 1;
                }
            }
            has_prev_q_[p] = true;
            prev_q_cmd_[p] = q_s;
            res.safe_servo[p] = q_s;
            res.has_servo[p] = true;
        }
    }

    res.ok = true;
    return res;
}

}  // namespace pikachu_rt
