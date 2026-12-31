#include "pikachu_rt/state_machine.hpp"
#include "pikachu_rt/math_utils.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <unordered_set>

namespace pikachu_rt {

namespace {

inline double quintic(double s) {
    double x = std::clamp(s, 0.0, 1.0);
    return x * x * x * (10.0 + x * (-15.0 + 6.0 * x));
}

bool is_crawl_lift_joint(const std::string& name) {
    static const std::unordered_set<std::string> kSet = {
        "left_arm_pitch", "right_arm_pitch",
        "left_hip_pitch", "right_hip_pitch",
        "left_knee", "right_knee", "head_pitch",
    };
    return kSet.count(name) > 0;
}

bool is_ankle_joint(const std::string& name) {
    return name == "left_ankle_pitch" || name == "right_ankle_pitch";
}

}  // namespace

DeployStateMachine::DeployStateMachine(const std::vector<JointSpec>& policy_joints, const SafetyConfig& safety)
    : joints_(policy_joints), safety_(safety) {
    state_entered_at_ = monotonic_now_s();
    for (int i = 0; i < kNumJoints && i < static_cast<int>(joints_.size()); ++i) {
        stand_start_q_[i] = joints_[i].default_pos_biped;
        stand_target_q_[i] = joints_[i].default_pos_biped;
        rl_start_q_[i] = joints_[i].default_pos_biped;
    }
    stand_duration_s_ = safety_.stand_up_transition_s;
    rl_blend_dur_s_ = safety_.rl_blend_in_s;
}

void DeployStateMachine::enter(DeployState new_state, const std::string& reason, double now) {
    if (new_state != DeployState::STAND_UP && new_state != DeployState::RL_POLICY) {
        has_last_stand_ = false;
    }
    state_ = new_state;
    has_rt_damping_scale_ = false;
    rt_damping_scale_ = 1.0;
    reason_ = reason;
    state_entered_at_ = now;
    if (new_state != DeployState::DAMPING) {
        micro_step_.active = false;
    }
    if (new_state == DeployState::DAMPING_LATCHED) {
        damping_released_ = false;
    }
}

void DeployStateMachine::request_zero_check(double now) {
    if (state_ == DeployState::E_STOP) return;
    enter(DeployState::ZERO_CHECK, "零位与起姿检查", now);
}

void DeployStateMachine::request_damping(const std::string& reason, double now) {
    if (state_ == DeployState::E_STOP || state_ == DeployState::DAMPING_LATCHED) return;
    micro_step_.active = false;
    enter(DeployState::DAMPING, reason, now);
}

void DeployStateMachine::request_rt_damping(const std::string& policy_mode, double now) {
    if (state_ != DeployState::STAND_UP && state_ != DeployState::RL_POLICY && state_ != DeployState::DAMPING) {
        return;
    }
    if (micro_step_.active || has_rt_damping_scale_) return;
    bool crawl = ((state_ == DeployState::STAND_UP && pose_name_.rfind("crawl", 0) == 0) ||
                  (state_ == DeployState::RL_POLICY && policy_mode == "crawl"));
    double scale = crawl ? safety_.damping_protection_scale : 1.0;
    std::ostringstream oss;
    oss << "遥控器 RT 阻尼 ×" << scale << "，电机仍使能";
    request_damping(oss.str(), now);
    has_rt_damping_scale_ = true;
    rt_damping_scale_ = scale;
}

void DeployStateMachine::request_stand_up(
    const std::array<float, kNumJoints>& q_meas_policy,
    const std::array<float, kNumJoints>& target_policy,
    const std::string& pose_name,
    bool static_test,
    double duration_s,
    double max_speed_deg_s,
    const std::array<std::array<float, 2>, kNumJoints>* initial_gains,
    bool auto_enter_rl,
    double pose_tol_rad,
    double now) {
    if (state_ == DeployState::E_STOP) return;
    static_kp_scale_ = static_test ? safety_.static_kp_scale : 1.0;
    pose_name_ = pose_name;
    auto_enter_rl_ = auto_enter_rl;
    pose_tol_rad_ = pose_tol_rad;
    ready_for_auto_rl_ = false;
    for (int i = 0; i < kNumJoints; ++i) {
        stand_start_q_[i] = q_meas_policy[i];
        stand_target_q_[i] = target_policy[i];
    }

    double base_dur = std::max(0.15, duration_s > 0.0 ? duration_s : safety_.stand_up_transition_s);
    if (pose_name == "crawl" && initial_gains != nullptr) {
        double align_max = 0.0, lift_max = 0.0;
        for (const auto& j : joints_) {
            if (!j.is_dm_motor) continue;
            double d = std::abs(rad2deg(stand_target_q_[j.policy_idx] - stand_start_q_[j.policy_idx]));
            if (is_crawl_lift_joint(j.name)) lift_max = std::max(lift_max, d);
            else align_max = std::max(align_max, d);
        }
        double align_speed = std::max(max_speed_deg_s, 24.0);
        double lift_speed = std::max(max_speed_deg_s, 14.0);
        double t1 = std::max({2.2, 1.875 * align_max / align_speed, 1.875 * 0.25 * lift_max / lift_speed});
        double t2 = std::max(3.8, 1.875 * 0.75 * lift_max / lift_speed);
        t1 = std::ceil(t1 * 10.0) / 10.0;
        t2 = std::ceil(t2 * 10.0) / 10.0;
        stand_duration_s_ = std::max(base_dur, std::round((t1 + t2) * 10.0) / 10.0);
        crawl_stage1_frac_ = t1 / (t1 + t2);
    } else {
        double max_delta_deg = 0.0;
        for (const auto& j : joints_) {
            if (!j.is_dm_motor) continue;
            double d = std::abs(rad2deg(stand_target_q_[j.policy_idx] - stand_start_q_[j.policy_idx]));
            max_delta_deg = std::max(max_delta_deg, d);
        }
        double speed_dur = std::ceil((1.875 * max_delta_deg / std::max(0.5, max_speed_deg_s)) * 10.0) / 10.0;
        stand_duration_s_ = std::max(base_dur, speed_dur);
        crawl_stage1_frac_ = 0.0;
    }

    if (initial_gains != nullptr) {
        has_stand_initial_gains_ = true;
        stand_initial_gains_ = *initial_gains;
        stand_settle_s_ = (state_ != DeployState::STAND_UP) ? 1.5 : 0.0;
    } else {
        has_stand_initial_gains_ = false;
        stand_settle_s_ = 0.0;
    }
    stand_elapsed_s_ = 0.0;
    stand_progress_ = 0.0;

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(1)
        << "缓慢过渡(" << stand_total_s() << "s) -> " << pose_name
        << (auto_enter_rl_ ? " (到位后自动接入 RL)" : "");
    enter(DeployState::STAND_UP, oss.str(), now);
    stand_last_s_ = state_entered_at_;
}

void DeployStateMachine::request_rl_policy(
    const std::array<float, kNumJoints>& q_meas_policy,
    double blend_in_s,
    double now) {
    if (state_ == DeployState::E_STOP) return;
    auto_enter_rl_ = false;
    ready_for_auto_rl_ = false;
    static_kp_scale_ = 1.0;
    if (state_ == DeployState::STAND_UP && has_last_stand_) {
        rl_start_q_ = last_stand_q_des_;
        rl_start_kp_ = last_stand_kp_;
        rl_start_kd_ = last_stand_kd_;
        has_rl_start_gains_ = true;
    } else {
        for (int i = 0; i < kNumJoints; ++i) rl_start_q_[i] = q_meas_policy[i];
        has_rl_start_gains_ = false;
    }
    rl_blend_dur_s_ = std::max(0.0, blend_in_s);
    rl_blend_progress_ = 0.0;
    enter(DeployState::RL_POLICY, "RL 策略接管", now);
}

void DeployStateMachine::trigger_damping_latched(const std::string& reason, double now) {
    if (state_ == DeployState::E_STOP || state_ == DeployState::IDLE) return;
    if (state_ != DeployState::DAMPING_LATCHED) {
        enter(DeployState::DAMPING_LATCHED, reason, now);
    }
}

void DeployStateMachine::trigger_estop(const std::string& reason, double now) {
    if (state_ != DeployState::E_STOP) {
        enter(DeployState::E_STOP, reason, now);
    } else if (reason_.empty()) {
        reason_ = reason;
    }
}

void DeployStateMachine::clear_estop_to_idle(double now) {
    damping_released_ = false;
    micro_step_.active = false;
    enter(DeployState::IDLE, "已解除急停锁存，回到只读 IDLE", now);
}

MicroStepTask DeployStateMachine::start_micro_step(
    const std::string& joint_name, int policy_idx, double q_meas_rad, double now) {
    if (state_ != DeployState::IDLE) {
        throw std::runtime_error("微动请从 IDLE 开始");
    }
    MicroStepTask task;
    task.active = true;
    task.joint_name = joint_name;
    task.policy_idx = policy_idx;
    task.start_q_rad = q_meas_rad;
    task.amp_rad = deg2rad(safety_.micro_step_amp_deg);
    task.duration_s = safety_.micro_step_duration_s;
    task.kp = safety_.micro_step_kp;
    task.kd = safety_.micro_step_kd;
    task.max_torque_nm = safety_.micro_step_max_torque_nm;
    task.started_at = now;
    enter(DeployState::DAMPING, "L3 单轴微动: " + joint_name, now);
    micro_step_ = task;
    return task;
}

void DeployStateMachine::finish_micro_step() {
    if (state_ == DeployState::DAMPING && micro_step_.active && micro_step_.done) {
        MicroStepTask saved = micro_step_;
        enter(DeployState::IDLE, saved.note, monotonic_now_s());
        micro_step_ = saved;
    }
}

FsmCommands DeployStateMachine::compute_commands(
    const std::array<float, kNumJoints>& q_meas_policy,
    const std::array<float, kNumJoints>& policy_target_q,
    float policy_kp_scale,
    float policy_kd_scale,
    const std::string& servo_mode,
    double now) {
    FsmCommands out{};
    double elapsed = std::max(0.0, now - state_entered_at_);
    out.servo_targets.fill(0.0);

    if (state_ == DeployState::IDLE || state_ == DeployState::ZERO_CHECK || state_ == DeployState::E_STOP) {
        for (const auto& j : joints_) {
            if (!j.is_dm_motor) continue;
            out.dm_cmds[j.policy_idx] = {0.0f, 0.0f, q_meas_policy[j.policy_idx], 0.0f, 0.0f, true};
        }
        out.should_disable_hw = true;
        out.disable_slew = true;
        return out;
    }

    if (state_ == DeployState::DAMPING) {
        double scale = has_rt_damping_scale_ ? rt_damping_scale_ : 1.0;
        for (const auto& j : joints_) {
            if (!j.is_dm_motor) continue;
            out.dm_cmds[j.policy_idx] = {
                0.0f, static_cast<float>(j.damping_kd * scale),
                q_meas_policy[j.policy_idx], 0.0f, 0.0f, true};
        }
        if (micro_step_.active && !micro_step_.done) {
            double u = (now - micro_step_.started_at) / std::max(micro_step_.duration_s, 0.2);
            if (u >= 1.0) {
                micro_step_.done = true;
                micro_step_.has_passed = true;
                micro_step_.passed = (micro_step_.pos_peak_delta_deg >= 1.0 && micro_step_.neg_peak_delta_deg <= -1.0);
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(2) << std::showpos
                    << "正峰 " << micro_step_.pos_peak_delta_deg << "° / 负峰 "
                    << micro_step_.neg_peak_delta_deg << "°"
                    << (micro_step_.passed ? " · PASS" : " · 幅值不足或反向");
                micro_step_.note = oss.str();
            } else {
                double delta = micro_step_.amp_rad * std::sin(2.0 * kPi * u);
                double q_cmd = micro_step_.start_q_rad + delta;
                double meas_deg = rad2deg(static_cast<double>(q_meas_policy[micro_step_.policy_idx]) - micro_step_.start_q_rad);
                if (u > 0.0 && u < 0.5 && meas_deg > micro_step_.pos_peak_delta_deg) micro_step_.pos_peak_delta_deg = meas_deg;
                if (u > 0.5 && u < 1.0 && meas_deg < micro_step_.neg_peak_delta_deg) micro_step_.neg_peak_delta_deg = meas_deg;
                out.dm_cmds[micro_step_.policy_idx] = {
                    static_cast<float>(micro_step_.kp), static_cast<float>(micro_step_.kd),
                    static_cast<float>(q_cmd), 0.0f, 0.0f, true};
            }
        }
        out.should_disable_hw = false;
        out.disable_slew = true;
        return out;
    }

    if (state_ == DeployState::DAMPING_LATCHED) {
        if (elapsed >= safety_.damping_release_s) {
            damping_released_ = true;
            for (const auto& j : joints_) {
                if (!j.is_dm_motor) continue;
                out.dm_cmds[j.policy_idx] = {0.0f, 0.0f, q_meas_policy[j.policy_idx], 0.0f, 0.0f, true};
            }
            out.should_disable_hw = true;
            out.disable_slew = true;
            return out;
        }
        double scale = safety_.damping_protection_scale;
        for (const auto& j : joints_) {
            if (!j.is_dm_motor) continue;
            out.dm_cmds[j.policy_idx] = {
                0.0f, static_cast<float>(j.damping_kd * scale),
                q_meas_policy[j.policy_idx], 0.0f, 0.0f, true};
        }
        out.should_disable_hw = false;
        out.disable_slew = true;
        return out;
    }

    if (state_ == DeployState::STAND_UP) {
        if (slow_hold()) {
            stand_elapsed_s_ += std::min(0.05, std::max(0.0, now - stand_last_s_));
            stand_last_s_ = std::max(stand_last_s_, now);
            elapsed = std::max(0.0, stand_elapsed_s_ - stand_settle_s_);
        }
        double s = std::min(1.0, elapsed / stand_duration_s_);
        double w = quintic(s);
        stand_progress_ = slow_hold() ? std::min(1.0, stand_elapsed_s_ / stand_total_s()) : s;

        std::array<double, kNumJoints> q_des{};
        if (crawl_stage1_frac_ > 0.0) {
            double split = crawl_stage1_frac_;
            double w_align = 1.0, w_lift = 1.0;
            if (s <= split) {
                double u1 = quintic(s / split);
                w_align = u1;
                w_lift = 0.25 * u1;
            } else {
                double u2 = quintic((s - split) / std::max(1e-6, 1.0 - split));
                w_align = 1.0;
                w_lift = 0.25 + 0.75 * u2;
            }
            for (const auto& j : joints_) {
                int p = j.policy_idx;
                double wj = is_crawl_lift_joint(j.name) ? w_lift : w_align;
                q_des[p] = stand_start_q_[p] + wj * (stand_target_q_[p] - stand_start_q_[p]);
            }
        } else {
            for (int i = 0; i < kNumJoints; ++i) {
                q_des[i] = stand_start_q_[i] + w * (stand_target_q_[i] - stand_start_q_[i]);
            }
        }

        double max_span = 0.0;
        for (int i = 0; i < kNumJoints; ++i) {
            max_span = std::max(max_span, std::abs(stand_target_q_[i] - stand_start_q_[i]));
        }
        bool already_close = (max_span < 0.08);
        double gain_blend = 1.0;
        if (slow_hold()) {
            double u = (stand_settle_s_ > 0.0) ? std::min(1.0, stand_elapsed_s_ / stand_settle_s_) : s;
            gain_blend = 0.5 * (1.0 - std::cos(kPi * u));
        } else {
            gain_blend = already_close ? 1.0 : (0.35 + 0.65 * w);
        }

        double max_err = 0.0;
        std::array<double, kNumJoints> kp_pol{}, kd_pol{};
        for (const auto& j : joints_) {
            int p = j.policy_idx;
            if (j.is_servo) {
                out.servo_targets[p] = (servo_mode == "hold_zero") ? 0.0 : q_des[p];
                continue;
            }
            double kp_st = 0.0, kd_st = 0.0;
            if (j.actuator == ActuatorKind::DM3507) {
                kp_st = 7.0 * static_kp_scale_;
                kd_st = 0.35;
            } else if (j.name == "head_pitch") {
                kp_st = 45.0 * static_kp_scale_;
                kd_st = 2.0;
            } else if (is_ankle_joint(j.name)) {
                kp_st = 45.0 * static_kp_scale_;
                kd_st = 1.8;
            } else if (is_crawl_lift_joint(j.name)) {
                kp_st = std::min(j.kp_nom * 5.0, 45.0) * static_kp_scale_;
                kd_st = std::min(j.kd_nom * 3.0, 1.8);
            } else {
                kp_st = std::min(j.kp_nom * 3.2, 28.0) * static_kp_scale_;
                kd_st = std::min(j.kd_nom * 2.2, 1.2);
            }
            if (slow_hold()) {
                double kp0 = stand_initial_gains_[p][0];
                double kd0 = stand_initial_gains_[p][1];
                kp_st = kp0 + gain_blend * (kp_st - kp0);
                kd_st = kd0 + gain_blend * (kd_st - kd0);
            } else {
                kp_st *= gain_blend;
            }
            kp_pol[p] = kp_st;
            kd_pol[p] = kd_st;
            out.dm_cmds[p] = {
                static_cast<float>(kp_st), static_cast<float>(kd_st),
                static_cast<float>(q_des[p]), 0.0f, 0.0f, true};
            max_err = std::max(max_err, std::abs(static_cast<double>(q_meas_policy[p]) - stand_target_q_[p]));
        }
        last_stand_q_des_ = q_des;
        last_stand_kp_ = kp_pol;
        last_stand_kd_ = kd_pol;
        has_last_stand_ = true;
        pose_max_err_rad_ = max_err;
        bool ready = slow_hold() ? (s >= 1.0) : (s >= 0.95 || already_close);
        if (auto_enter_rl_ && ready && pose_max_err_rad_ <= pose_tol_rad_) {
            ready_for_auto_rl_ = true;
        }
        out.should_disable_hw = false;
        out.disable_slew = false;
        return out;
    }

    // RL_POLICY
    double b_s = 1.0, b_w = 1.0;
    if (rl_blend_dur_s_ > 1e-4) {
        b_s = std::min(1.0, elapsed / rl_blend_dur_s_);
        b_w = quintic(b_s);
    }
    rl_blend_progress_ = b_s;
    bool bumpless = (b_w < 1.0 && has_rl_start_gains_ && policy_kp_scale > 0.0f);

    for (const auto& j : joints_) {
        int p = j.policy_idx;
        double q_pol_des = (1.0 - b_w) * rl_start_q_[p] + b_w * static_cast<double>(policy_target_q[p]);
        if (j.is_servo) {
            out.servo_targets[p] = (servo_mode == "hold_zero") ? 0.0 : q_pol_des;
            continue;
        }
        double kp_rl = ((j.actuator == ActuatorKind::DM3507) ? std::min(j.kp_nom, safety_.rl_dm3507_kp_max) : j.kp_nom) *
                       static_cast<double>(policy_kp_scale);
        double kd_rl = ((j.actuator == ActuatorKind::DM3507) ? std::min(j.kd_nom, safety_.rl_dm3507_kd_max) : j.kd_nom) *
                       static_cast<double>(policy_kd_scale);
        double kp_cmd = kp_rl, kd_cmd = kd_rl, q_cmd = q_pol_des;
        if (bumpless) {
            double kp_0 = rl_start_kp_[p];
            double kd_0 = rl_start_kd_[p];
            double q_0 = rl_start_q_[p];
            kp_cmd = (1.0 - b_w) * kp_0 + b_w * kp_rl;
            kd_cmd = (1.0 - b_w) * kd_0 + b_w * kd_rl;
            if (kp_cmd > 1e-6) {
                q_cmd = ((1.0 - b_w) * kp_0 * q_0 + b_w * kp_rl * static_cast<double>(policy_target_q[p])) / kp_cmd;
            }
        }
        out.dm_cmds[p] = {
            static_cast<float>(kp_cmd), static_cast<float>(kd_cmd),
            static_cast<float>(q_cmd), 0.0f, 0.0f, true};
    }
    out.should_disable_hw = false;
    out.disable_slew = (policy_kp_scale == 0.0f);
    return out;
}

FsmStatusSnapshot DeployStateMachine::status() const {
    FsmStatusSnapshot s;
    s.state = state_;
    s.is_armed = deploy_state_is_armed(state_);
    s.reason = reason_;
    s.pose_name = pose_name_;
    s.stand_progress = stand_progress_;
    s.settle_remaining_s = slow_hold() ? std::max(0.0, stand_settle_s_ - stand_elapsed_s_) : 0.0;
    s.auto_enter_rl = auto_enter_rl_;
    s.pose_max_err_deg = rad2deg(pose_max_err_rad_);
    s.pose_tol_deg = rad2deg(pose_tol_rad_);
    s.rl_blend_progress = rl_blend_progress_;
    s.damping_released = damping_released_;
    s.has_rt_damping_scale = has_rt_damping_scale_;
    s.rt_damping_scale = rt_damping_scale_;
    s.micro_step = micro_step_;
    return s;
}

}  // namespace pikachu_rt
