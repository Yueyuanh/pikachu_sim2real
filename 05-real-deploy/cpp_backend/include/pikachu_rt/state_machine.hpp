#pragma once

#include "pikachu_rt/types.hpp"

#include <array>
#include <string>
#include <vector>

namespace pikachu_rt {

struct MicroStepTask {
    bool active = false;
    std::string joint_name;
    int policy_idx = -1;
    double start_q_rad = 0.0;
    double amp_rad = 0.0;
    double duration_s = 1.5;
    double kp = 4.0;
    double kd = 0.5;
    double max_torque_nm = 1.5;
    double started_at = 0.0;
    bool done = false;
    double pos_peak_delta_deg = 0.0;
    double neg_peak_delta_deg = 0.0;
    bool has_passed = false;
    bool passed = false;
    std::string note;
};

struct FsmCommands {
    std::array<MitCommand, kNumJoints> dm_cmds{};     // indexed by policy_idx
    std::array<double, kNumJoints> servo_targets{};   // indexed by policy_idx
    bool should_disable_hw = true;
    bool disable_slew = true;
};

struct FsmStatusSnapshot {
    DeployState state = DeployState::IDLE;
    bool is_armed = false;
    std::string reason;
    std::string pose_name = "biped";
    double stand_progress = 0.0;
    double settle_remaining_s = 0.0;
    bool auto_enter_rl = false;
    double pose_max_err_deg = 0.0;
    double pose_tol_deg = 5.0;
    double rl_blend_progress = 0.0;
    bool damping_released = false;
    bool has_rt_damping_scale = false;
    double rt_damping_scale = 1.0;
    MicroStepTask micro_step;
};

class DeployStateMachine {
public:
    DeployStateMachine(const std::vector<JointSpec>& policy_joints, const SafetyConfig& safety);

    DeployState state() const { return state_; }
    const std::string& reason() const { return reason_; }
    const std::string& pose_name() const { return pose_name_; }
    double stand_progress() const { return stand_progress_; }
    double stand_total_s() const { return stand_duration_s_ + stand_settle_s_; }
    double pose_max_err_rad() const { return pose_max_err_rad_; }
    double pose_tol_rad() const { return pose_tol_rad_; }
    bool ready_for_auto_rl() const { return ready_for_auto_rl_; }
    double static_kp_scale() const { return static_kp_scale_; }
    double rl_blend_dur_s() const { return rl_blend_dur_s_; }
    bool slow_hold() const { return state_ == DeployState::STAND_UP && has_stand_initial_gains_; }
    bool has_rt_damping_scale() const { return has_rt_damping_scale_; }
    double rt_damping_scale() const { return rt_damping_scale_; }
    const MicroStepTask& micro_step() const { return micro_step_; }
    bool has_active_micro_step() const { return micro_step_.active; }

    void request_zero_check(double now);
    void request_damping(const std::string& reason, double now);
    void request_rt_damping(const std::string& policy_mode, double now);
    void request_stand_up(
        const std::array<float, kNumJoints>& q_meas_policy,
        const std::array<float, kNumJoints>& target_policy,
        const std::string& pose_name,
        bool static_test,
        double duration_s,
        double max_speed_deg_s,
        const std::array<std::array<float, 2>, kNumJoints>* initial_gains,
        bool auto_enter_rl,
        double pose_tol_rad,
        double now);
    void request_rl_policy(
        const std::array<float, kNumJoints>& q_meas_policy,
        double blend_in_s,
        double now);
    void trigger_damping_latched(const std::string& reason, double now);
    void trigger_estop(const std::string& reason, double now);
    void clear_estop_to_idle(double now);
    MicroStepTask start_micro_step(const std::string& joint_name, int policy_idx, double q_meas_rad, double now);
    void finish_micro_step();

    FsmCommands compute_commands(
        const std::array<float, kNumJoints>& q_meas_policy,
        const std::array<float, kNumJoints>& policy_target_q,
        float policy_kp_scale,
        float policy_kd_scale,
        const std::string& servo_mode,
        double now);

    FsmStatusSnapshot status() const;

private:
    std::vector<JointSpec> joints_;  // policy_idx order (0..22)
    SafetyConfig safety_;

    DeployState state_ = DeployState::IDLE;
    std::string reason_;
    double state_entered_at_ = 0.0;

    std::string pose_name_ = "biped";
    bool auto_enter_rl_ = false;
    double pose_tol_rad_ = 5.0 * 3.14159265358979323846 / 180.0;
    double pose_max_err_rad_ = 0.0;
    bool ready_for_auto_rl_ = false;
    std::array<double, kNumJoints> stand_start_q_{};
    std::array<double, kNumJoints> stand_target_q_{};
    double stand_duration_s_ = 3.0;
    bool has_stand_initial_gains_ = false;
    std::array<std::array<float, 2>, kNumJoints> stand_initial_gains_{};
    double stand_settle_s_ = 0.0;
    double stand_elapsed_s_ = 0.0;
    double stand_last_s_ = 0.0;
    double crawl_stage1_frac_ = 0.0;
    double stand_progress_ = 0.0;
    double static_kp_scale_ = 1.0;

    std::array<double, kNumJoints> rl_start_q_{};
    bool has_rl_start_gains_ = false;
    std::array<double, kNumJoints> rl_start_kp_{};
    std::array<double, kNumJoints> rl_start_kd_{};
    double rl_blend_dur_s_ = 0.30;
    double rl_blend_progress_ = 0.0;

    bool has_last_stand_ = false;
    std::array<double, kNumJoints> last_stand_q_des_{};
    std::array<double, kNumJoints> last_stand_kp_{};
    std::array<double, kNumJoints> last_stand_kd_{};

    bool has_rt_damping_scale_ = false;
    double rt_damping_scale_ = 1.0;
    bool damping_released_ = false;

    MicroStepTask micro_step_;

    void enter(DeployState new_state, const std::string& reason, double now);
};

}  // namespace pikachu_rt
