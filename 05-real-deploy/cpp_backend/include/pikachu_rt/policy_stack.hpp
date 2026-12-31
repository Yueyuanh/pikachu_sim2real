#pragma once

#include "pikachu_rt/math_utils.hpp"
#include "pikachu_rt/mlp_engine.hpp"
#include "pikachu_rt/types.hpp"

#include <array>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace pikachu_rt {

struct RobotState {
    Vec3d root_pos_w{0.0, 0.0, 0.225};
    Quatd root_quat_w{1.0, 0.0, 0.0, 0.0};
    Vec3d root_lin_vel_w{0.0, 0.0, 0.0};
    Vec3d root_ang_vel_w{0.0, 0.0, 0.0};
    Vec3d imu_lin_vel_b{0.0, 0.0, 0.0};
    Vec3d imu_ang_vel_b{0.0, 0.0, 0.0};
    Vec3d imu_acc_b{0.0, 0.0, 9.81};
    Quatd imu_quat_w{1.0, 0.0, 0.0, 0.0};
    std::array<float, kNumJoints> joint_pos{};
    std::array<float, kNumJoints> joint_vel{};
    std::array<float, kNumJoints> joint_torque{};
    std::array<std::array<float, 2>, kNumJoints> joint_limits{};
    int step_index = 0;
    double sim_time = 0.0;
    std::vector<int> neutral_joint_indices;

    double heading_w() const { return heading_from_quat(root_quat_w); }
    Vec3d projected_gravity_b() const { return projected_gravity(root_quat_w); }
};

struct ControllerMetaCpp {
    std::string name;
    int obs_dim = 0;
    int action_dim = kNumJoints;
    std::array<float, kNumJoints> default_joint_pos{};
    std::array<float, kNumJoints> action_scale{};
    std::vector<std::string> obs_terms;
    int history_length = 1;
    FastMlpModel model;
};

struct ExtendedControllerMetaCpp {
    std::string name;
    std::string kind;  // "distilled_motion" | "smooth_posture"
    std::string group;
    int obs_dim = 0;
    int action_dim = kNumJoints;
    double duration_s = 3.5;
    double time_constant_s = 0.14;
    double max_vel_rad_s = 2.0;
    std::array<float, kNumJoints> default_joint_pos{};
    FastMlpModel model;
};

struct MotionClipData {
    int total_frames = 0;
    int num_bodies = 0;
    int anchor_idx = 0;
    // Flat arrays:
    // joint_pos: [T * 23], joint_vel: [T * 23]
    // body_pos_w: [T * B * 3], body_quat_w: [T * B * 4]
    // body_lin_vel_w: [T * B * 3], body_ang_vel_w: [T * B * 3]
    std::vector<float> joint_pos;
    std::vector<float> joint_vel;
    std::vector<double> base_body_pos_w;
    std::vector<double> base_body_quat_w;
    std::vector<double> base_body_lin_vel_w;
    std::vector<double> base_body_ang_vel_w;
};

struct SkillInfoCpp {
    std::string group;
    int index = 0;
    std::string code;
    std::string name;
    std::string label_zh;
    int clip_steps = 449;
    bool ends_prone = false;
};

struct SafetyRule {
    std::string label;
    double warning = 0.0;
    double trip = 0.0;
    double hard = 0.0;
    double duration = 0.1;
    std::string unit;
    bool enabled = true;
};

struct GateParams {
    double up_playback_speed = 1.0;
    bool match_reference_duration = true;
    double slew_rate = 0.25;
    double endpoint_mix = 0.10;
    int endpoint_sharpness = 2;
    bool zero_twist_in_interior = true;
    double interior_eps = 1e-6;
    std::string slew_profile = "linear";
    double ease_floor = 0.4;
    int settle_steps = 0;
    double settle_speed = 0.06;
    double settle_angular_speed = 0.2;
    double settle_tilt_deg = 20.0;
    double settle_stable_s = 0.3;
    double settle_min_s = 0.6;
    double settle_timeout_s = 5.0;
    int handoff_blend_steps = 15;
    bool has_up_endpoint_mix = false;
    double up_endpoint_mix = 0.0;
    bool has_up_handoff_blend_steps = false;
    int up_handoff_blend_steps = 15;
    bool crawl_align_enabled = false;
    double crawl_align_max_ang_vel = 0.25;
    double crawl_align_hip_trigger_deg = 6.0;
    double crawl_align_hip_ok_deg = 3.5;
    double crawl_align_max_lat_deg = 8.0;
    double crawl_align_lat_ok_deg = 6.0;
    double crawl_align_vx_mps = 0.15;
    double crawl_align_min_step_s = 0.16;
    double crawl_align_max_step_s = 0.65;
    double crawl_align_settle_s = 0.30;
    double crawl_align_timeout_s = 2.0;
};

struct BundleDataCpp {
    std::string bundle_id;
    std::string pace_version;
    double step_dt = 0.02;
    double biped_stand_height_m = 0.225;
    double crawl_period_s = 0.66;
    double crawl_moving_threshold = 0.04;
    std::array<std::string, kNumJoints> joint_names;
    std::array<float, kNumJoints> effort_limits_policy{};
    std::array<std::array<float, 2>, kNumJoints> jnt_limits_policy{};

    // Init states (biped, crawl, prone)
    std::array<float, kNumJoints> init_biped_pos{};
    std::array<float, kNumJoints> init_crawl_pos{};
    std::array<float, kNumJoints> init_prone_pos{};
    Quatd init_crawl_rot_wxyz{1.0, 0.0, 0.0, 0.0};
    Quatd init_prone_rot_wxyz{1.0, 0.0, 0.0, 0.0};
    bool has_prone_init = false;

    // 4 base controllers
    ControllerMetaCpp biped;
    ControllerMetaCpp crawl;
    ControllerMetaCpp transition_down;
    ControllerMetaCpp transition_up;

    // 2 transition motion clips
    MotionClipData motion_down;
    MotionClipData motion_up;

    // Optional 5 V5 extended controllers
    std::unique_ptr<ExtendedControllerMetaCpp> motion_biped;
    std::unique_ptr<ExtendedControllerMetaCpp> motion_crawl;
    std::unique_ptr<ExtendedControllerMetaCpp> getup_getdown;
    std::unique_ptr<ExtendedControllerMetaCpp> getup;
    std::unique_ptr<ExtendedControllerMetaCpp> recovery;

    // Loaded gate & safety YAML configs
    GateParams gate;
    std::map<std::string, SafetyRule> safety_rules;
    SafetyRule biped_attitude_rule;
    double protection_damping_scale = 1.5;
    double imu_quat_norm_tol = 0.05;
};

struct PolicyStepOutput {
    std::array<float, kNumJoints> target_q{};
    float kp_scale = 1.0f;
    float kd_scale = 1.0f;
    bool zero_twist = false;
    double infer_us = 0.0;
};

struct SafetyMonitorSnapshot {
    bool enabled = true;
    bool latched = false;
    std::string reason;
    std::string rule_key;
    std::map<std::string, std::string> stages;
    struct Row {
        std::string key;
        std::string label;
        std::string unit;
        bool has_value = false;
        double value = 0.0;
        double warning = 0.0;
        bool enabled = true;
        double trip = 0.0;
        double hard = 0.0;
        double duration = 0.0;
        double elapsed = 0.0;
        std::string joint;
    };
    std::vector<Row> rows;
};

struct ExtendedStatusSnapshot {
    bool has_extended_models = false;
    std::map<std::string, bool> available_models;
    std::string override_mode;
    std::string active_mode;
    bool is_motion_active = false;
    bool is_power_or_recovery_busy = false;
    bool is_shutdown_damped = false;
    bool suppress_attitude_trip = false;
    bool has_active_skill = false;
    SkillInfoCpp active_skill;
    double progress = 0.0;
    std::string note;
};

/**
 * Complete C++ policy stack:
 *   ObsAdapter -> ObservationBuilder -> GatedController -> ExtendedPolicyOrchestrator -> SafetyPolicy
 * Runs completely lock-free & allocation-free on the hot 50 Hz path (~25-60 us per step).
 */
class PolicyStack {
public:
    explicit PolicyStack(std::shared_ptr<BundleDataCpp> bundle);

    void set_head_yaw_lock(bool locked);
    void set_safety_enabled(bool enabled);
    void set_start_posture(const std::string& posture);
    void restart();
    void release_latch_for_recovery();

    // Operator policy actions
    void request_posture(const std::string& posture);
    void request_cancel();
    SkillInfoCpp request_motion(const std::string& skill_spec, const std::string& source);
    bool cancel_motion(const std::string& source);
    std::string request_shutdown(bool allow_down, const std::string& source);
    std::string request_startup(bool allow_recovery, const std::string& source,
                                const std::array<float, kNumJoints>* seed_q = nullptr,
                                bool force_from_prone = false);
    std::string request_power_toggle(bool allow_down, bool allow_recovery, const std::string& source);
    std::string request_recovery(const std::string& source);

    // Main 50 Hz step from HardwareSnapshot + command_b[3]
    PolicyStepOutput step(
        const HardwareSnapshot& snap,
        const std::array<float, 3>& cmd_vel,
        int step_index,
        const std::string& servo_mode,
        bool mask_unmounted_tail,
        const std::vector<int>& servo_policy_indices,
        const std::vector<int>& unmounted_tail_indices);

    // Queries
    std::string active_mode() const;
    std::string direction() const;
    bool has_pending_posture_request() const { return !pending_request_.empty(); }
    bool is_power_or_recovery_busy() const;
    bool is_shutdown_damped() const { return override_mode_ == "shutdown"; }
    bool suppress_attitude_trip() const;
    bool safety_latched() const { return mon_latched_; }
    bool safety_enabled() const { return safety_enabled_; }
    std::string safety_reason() const { return mon_reason_; }
    std::string status_line() const;
    Vec3d reference_gravity() const;
    std::array<float, kNumJoints> neutral_reference_pose() const;
    SafetyMonitorSnapshot safety_snapshot() const;
    ExtendedStatusSnapshot extended_status() const;
    bool has_extended(const std::string& key) const;

    static const SkillInfoCpp* resolve_skill(const std::string& spec);

private:
    std::shared_ptr<BundleDataCpp> bundle_;

    // HoldState (biped stand_hold)
    Vec3d hold_anchor_{0.0, 0.0, 0.225};
    double hold_yaw_ = 0.0;
    double hold_elapsed_ = 0.0;
    int hold_last_step_ = -1;
    bool hold_initial_ = true;
    bool hold_was_stand_ = false;
    bool hold_captured_ = false;
    bool hold_valid_ = false;
    std::array<float, 6> observe_hold(const RobotState& st, const std::array<float, 3>& cmd, double dt);

    // MotionClipPlayer runtime state
    struct MotionPlayerState {
        const MotionClipData* clip = nullptr;
        std::vector<double> body_pos_w;
        std::vector<double> body_quat_w;
        std::vector<double> body_lin_vel_w;
        std::vector<double> body_ang_vel_w;
        int frame = 0;
        bool active = false;
        void reset(const MotionClipData* c);
        void start(const RobotState& st, int f);
        void hold() { active = false; }
        void set_frame(int f);
        Quatd root_quat_at(int f = -1) const;
        void tracking_obs(const RobotState& st, float* cmd46, float* pos3, float* ori6) const;
    };
    MotionPlayerState motion_down_state_;
    MotionPlayerState motion_up_state_;

    // History ring buffers for obs_builder (when history_length > 1)
    std::map<std::string, std::map<std::string, std::deque<std::vector<float>>>> obs_history_;

    // Pre-allocated obs scratch buffer (max dim ~1200 for v4h15)
    std::vector<float> obs_buf_;

    // Base GatedController state
    std::string start_posture_ = "biped";
    double slew_state_ = 1.0;
    double slew_target_ = 1.0;
    double slew_rate_ = 0.25;
    std::string direction_;  // "" | "up" | "down"
    double brake_elapsed_ = 0.0;
    double brake_stable_elapsed_ = 0.0;
    double brake_speed_ = 0.0;
    double brake_ang_speed_ = 0.0;
    std::string brake_notice_;
    std::string pending_request_;
    std::string requested_posture_;
    bool cancel_requested_ = false;
    std::string last_note_;
    bool has_base_last_applied_ = false;
    std::array<float, kNumJoints> base_last_applied_{};
    bool has_handoff_from_ = false;
    std::array<float, kNumJoints> handoff_from_{};
    int handoff_left_ = 0;
    int handoff_total_ = 0;
    bool handoff_for_up_ = false;
    int l_hip_idx_ = -1;
    int r_hip_idx_ = -1;
    std::string crawl_align_phase_;
    double crawl_align_elapsed_ = 0.0;
    double crawl_align_step_elapsed_ = 0.0;
    double crawl_align_stable_elapsed_ = 0.0;
    double crawl_align_hip_deg_ = 0.0;
    double crawl_align_lat_deg_ = 0.0;

    std::array<float, kNumJoints> prev_raw_biped_{};
    std::array<float, kNumJoints> prev_raw_crawl_{};
    std::array<float, kNumJoints> prev_raw_down_{};
    std::array<float, kNumJoints> prev_raw_up_{};

    // ExtendedPolicyOrchestrator state
    std::string override_mode_;  // "" | "motion_biped" | "motion_crawl" | "getdown" | "shutdown" | "startup_getup" | "recovery" | "prone_settle" | "getup"
    bool pending_shutdown_ = false;
    double shutdown_settle_s_ = 0.0;
    double prone_settle_s_ = 0.0;
    bool has_prone_hold_target_ = false;
    std::array<float, kNumJoints> prone_hold_target_{};
    bool has_active_skill_ = false;
    SkillInfoCpp active_skill_;
    bool has_ext_blend_ = false;
    std::array<float, kNumJoints> ext_blend_from_{};
    int ext_blend_step_ = 0;
    int ext_blend_total_ = 0;
    bool has_ext_last_applied_ = false;
    std::array<float, kNumJoints> ext_last_applied_{};
    bool has_last_q_meas_ = false;
    std::array<float, kNumJoints> last_q_meas_{};
    Vec3d last_proj_g_{0.0, 0.0, -1.0};
    std::string event_note_;

    // Distilled motion states (motion_biped, motion_crawl, getup_getdown)
    struct DistilledState {
        int skill_idx = 0;
        int step = 0;
        std::array<float, kNumJoints> last_abs_target{};
    };
    DistilledState dist_biped_, dist_crawl_, dist_power_;

    // Smooth posture states (getup, recovery)
    struct SmoothState {
        std::array<float, kNumJoints> filtered{};
        std::array<float, kNumJoints> last_raw{};
        double elapsed_s = 0.0;
    };
    SmoothState smooth_getup_, smooth_recovery_;

    // SafetyPolicy (Defense #1) state
    bool safety_enabled_ = true;
    bool head_yaw_lock_ = false;
    int head_yaw_idx_ = -1;
    bool has_safety_prev_ = false;
    std::array<float, kNumJoints> safety_prev_{};
    std::string safety_mode_ = "starting";
    std::map<std::string, SafetyRule> rules_;
    SafetyRule default_attitude_rule_;
    SafetyRule biped_attitude_rule_;
    std::map<std::string, double> mon_elapsed_;
    std::map<std::string, double> mon_values_;
    std::map<std::string, double> mon_peaks_;
    std::map<std::string, std::string> stages_;
    std::map<std::string, std::string> worst_joint_;
    bool mon_latched_ = false;
    std::string mon_reason_;
    std::string mon_rule_key_;
    int mon_steps_ = 0;

    // Helpers
    int build_obs(const ControllerMetaCpp& meta, const RobotState& st,
                  const std::array<float, 3>& cmd_b, const std::array<float, kNumJoints>& prev_raw);
    std::array<float, kNumJoints> run_base_teacher(const std::string& name, const RobotState& st,
                                                   const std::array<float, 3>& cmd_b);
    std::array<float, kNumJoints> run_distilled_step(const ExtendedControllerMetaCpp& meta,
                                                     DistilledState& ds, const RobotState& st);
    std::array<float, kNumJoints> run_smooth_step(const ExtendedControllerMetaCpp& meta,
                                                  SmoothState& ss, const RobotState& st, double dt);
    void store_previous_raw(const std::array<float, kNumJoints>& applied);
    bool stopped_safely(const RobotState& st);
    std::tuple<double, double, double> crawl_align_metrics(const RobotState& st);
    void engage_transition(const std::string& dir, double phase, const RobotState& st);
    std::pair<std::array<float, kNumJoints>, bool> step_base_gated(const RobotState& st, std::array<float, 3> cmd_b);
    std::pair<std::array<float, kNumJoints>, bool> step_orchestrator(const RobotState& st, const std::array<float, 3>& cmd_b);
    void begin_ext_blend(int steps);
    std::array<float, kNumJoints> apply_ext_blend(const std::array<float, kNumJoints>& target);
    void sync_base_to_posture(const std::string& posture, const std::array<float, kNumJoints>& applied);
    void exit_override_to_base(int blend_steps, const std::string& note, const std::string& target_posture = "");
    std::array<float, kNumJoints> seed_q() const;
    void mon_trip(const std::string& reason, const std::string& key);
    void mon_check(const std::string& key, double val, bool enabled);
    void select_attitude_rule();
};

}  // namespace pikachu_rt
