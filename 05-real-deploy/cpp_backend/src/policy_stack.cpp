#include "pikachu_rt/policy_stack.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace pikachu_rt {

namespace {

const std::vector<SkillInfoCpp> kBipedSkills = {
    {"biped", 0, "biped:01", "stand_idle", "站立待机", 449, false},
    {"biped", 1, "biped:02", "stand_happy", "开心晃动", 349, false},
    {"biped", 2, "biped:03", "stand_curious", "好奇歪头", 374, false},
    {"biped", 3, "biped:04", "stand_look_around", "左右张望", 499, false},
    {"biped", 4, "biped:05", "stand_sway", "轻快摇摆", 499, false},
    {"biped", 5, "biped:06", "stand_wave", "挥手打招呼", 349, false},
};

const std::vector<SkillInfoCpp> kCrawlSkills = {
    {"crawl", 0, "crawl:01", "crawl_idle", "四足待机", 449, false},
    {"crawl", 1, "crawl:02", "crawl_rhythm", "四足律动", 499, false},
    {"crawl", 2, "crawl:03", "crawl_stretch", "四足伸懒腰", 699, false},
    {"crawl", 3, "crawl:04", "crawl_to_prone", "四足趴下", 299, true},
    {"crawl", 4, "crawl:05", "prone_idle", "趴卧休息", 599, true},
    {"crawl", 5, "crawl:06", "prone_to_crawl", "趴卧撑起", 249, false},
};

const std::vector<SkillInfoCpp> kPowerSkills = {
    {"getup_getdown", 0, "power:getup", "getup", "开机起身", 225, false},
    {"getup_getdown", 1, "power:getdown", "getdown", "关机趴下", 424, true},
};

const std::vector<SkillInfoCpp>& skills_for_group(const std::string& g) {
    if (g == "biped") return kBipedSkills;
    if (g == "crawl") return kCrawlSkills;
    return kPowerSkills;
}

inline double endpoint_weight(double p, int sharpness) {
    return std::pow(std::abs(2.0 * p - 1.0), static_cast<double>(sharpness));
}

inline int reference_frame(double p, int total_frames, const std::string& dir) {
    if (total_frames <= 1) return 0;
    double phase = std::clamp(p, 0.0, 1.0);
    if (dir == "down") {
        phase = 1.0 - phase;
    }
    return static_cast<int>(std::llround(phase * static_cast<double>(total_frames - 1)));
}

inline std::array<float, kNumJoints> cosine_blend(
    const std::array<float, kNumJoints>& from,
    const std::array<float, kNumJoints>& to,
    int step, int steps) {
    if (steps <= 0) return to;
    double s = static_cast<double>(std::clamp(step, 0, steps)) / static_cast<double>(steps);
    double w = 0.5 * (1.0 - std::cos(kPi * s));
    std::array<float, kNumJoints> out{};
    for (int i = 0; i < kNumJoints; ++i) {
        out[i] = static_cast<float>((1.0 - w) * from[i] + w * to[i]);
    }
    return out;
}

inline std::array<float, kNumJoints> safe_inverse_raw(
    const std::array<float, kNumJoints>& applied,
    const std::array<float, kNumJoints>& def_pos,
    const std::array<float, kNumJoints>& scale) {
    std::array<float, kNumJoints> out{};
    for (int i = 0; i < kNumJoints; ++i) {
        out[i] = (scale[i] != 0.0f) ? ((applied[i] - def_pos[i]) / scale[i]) : 0.0f;
    }
    return out;
}

std::string to_lower_trim(std::string s) {
    size_t a = 0;
    while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    size_t b = s.size();
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    s = s.substr(a, b - a);
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

}  // namespace

const SkillInfoCpp* PolicyStack::resolve_skill(const std::string& spec) {
    std::string k = to_lower_trim(spec);
    if (k.empty()) return nullptr;
    for (const auto* list : {&kBipedSkills, &kCrawlSkills, &kPowerSkills}) {
        for (const auto& sk : *list) {
            if (sk.code == k) return &sk;
        }
    }
    for (const auto* list : {&kBipedSkills, &kCrawlSkills}) {
        for (const auto& sk : *list) {
            if (sk.name == k) return &sk;
        }
    }
    return nullptr;
}

// ---------------------------------------------------------------------------
// MotionPlayerState
// ---------------------------------------------------------------------------
void PolicyStack::MotionPlayerState::reset(const MotionClipData* c) {
    clip = c;
    if (c) {
        body_pos_w = c->base_body_pos_w;
        body_quat_w = c->base_body_quat_w;
        body_lin_vel_w = c->base_body_lin_vel_w;
        body_ang_vel_w = c->base_body_ang_vel_w;
    } else {
        body_pos_w.clear();
        body_quat_w.clear();
        body_lin_vel_w.clear();
        body_ang_vel_w.clear();
    }
    frame = 0;
    active = false;
}

void PolicyStack::MotionPlayerState::set_frame(int f) {
    if (!clip || clip->total_frames <= 0) {
        frame = 0;
        return;
    }
    frame = std::clamp(f, 0, clip->total_frames - 1);
}

void PolicyStack::MotionPlayerState::start(const RobotState& st, int f) {
    if (!clip || clip->total_frames <= 0) return;
    int clamped = std::clamp(f, 0, clip->total_frames - 1);
    const int B = clip->num_bodies;
    const int T = clip->total_frames;
    const int anc = clip->anchor_idx;
    size_t idx_p = (static_cast<size_t>(clamped) * B + anc) * 3;
    size_t idx_q = (static_cast<size_t>(clamped) * B + anc) * 4;
    Vec3d ref_pos{body_pos_w[idx_p], body_pos_w[idx_p + 1], body_pos_w[idx_p + 2]};
    Quatd ref_quat{body_quat_w[idx_q], body_quat_w[idx_q + 1], body_quat_w[idx_q + 2], body_quat_w[idx_q + 3]};
    Quatd q_delta = yaw_quat(quat_mul(st.root_quat_w, quat_inv(ref_quat)));
    for (int t = 0; t < T; ++t) {
        for (int b = 0; b < B; ++b) {
            size_t pi = (static_cast<size_t>(t) * B + b) * 3;
            size_t qi = (static_cast<size_t>(t) * B + b) * 4;
            Vec3d p{body_pos_w[pi] - ref_pos[0], body_pos_w[pi + 1] - ref_pos[1], body_pos_w[pi + 2] - ref_pos[2]};
            Vec3d pr = quat_apply(q_delta, p);
            body_pos_w[pi + 0] = pr[0] + st.root_pos_w[0];
            body_pos_w[pi + 1] = pr[1] + st.root_pos_w[1];
            body_pos_w[pi + 2] = pr[2] + st.root_pos_w[2];

            Quatd q{body_quat_w[qi], body_quat_w[qi + 1], body_quat_w[qi + 2], body_quat_w[qi + 3]};
            Quatd qr = quat_mul(q_delta, q);
            body_quat_w[qi + 0] = qr[0];
            body_quat_w[qi + 1] = qr[1];
            body_quat_w[qi + 2] = qr[2];
            body_quat_w[qi + 3] = qr[3];

            Vec3d lv{body_lin_vel_w[pi], body_lin_vel_w[pi + 1], body_lin_vel_w[pi + 2]};
            Vec3d lvr = quat_apply(q_delta, lv);
            body_lin_vel_w[pi + 0] = lvr[0];
            body_lin_vel_w[pi + 1] = lvr[1];
            body_lin_vel_w[pi + 2] = lvr[2];

            Vec3d av{body_ang_vel_w[pi], body_ang_vel_w[pi + 1], body_ang_vel_w[pi + 2]};
            Vec3d avr = quat_apply(q_delta, av);
            body_ang_vel_w[pi + 0] = avr[0];
            body_ang_vel_w[pi + 1] = avr[1];
            body_ang_vel_w[pi + 2] = avr[2];
        }
    }
    frame = clamped;
    active = true;
}

Quatd PolicyStack::MotionPlayerState::root_quat_at(int f) const {
    if (!clip || clip->total_frames <= 0) return {1.0, 0.0, 0.0, 0.0};
    int idx = (f < 0) ? frame : std::clamp(f, 0, clip->total_frames - 1);
    size_t qi = (static_cast<size_t>(idx) * clip->num_bodies + clip->anchor_idx) * 4;
    return {body_quat_w[qi], body_quat_w[qi + 1], body_quat_w[qi + 2], body_quat_w[qi + 3]};
}

void PolicyStack::MotionPlayerState::tracking_obs(
    const RobotState& st, float* cmd46, float* pos3, float* ori6) const {
    if (!clip || clip->total_frames <= 0) {
        std::memset(cmd46, 0, 46 * sizeof(float));
        std::memset(pos3, 0, 3 * sizeof(float));
        std::memset(ori6, 0, 6 * sizeof(float));
        return;
    }
    size_t joff = static_cast<size_t>(frame) * kNumJoints;
    std::memcpy(cmd46, clip->joint_pos.data() + joff, kNumJoints * sizeof(float));
    std::memcpy(cmd46 + kNumJoints, clip->joint_vel.data() + joff, kNumJoints * sizeof(float));

    size_t pi = (static_cast<size_t>(frame) * clip->num_bodies + clip->anchor_idx) * 3;
    size_t qi = (static_cast<size_t>(frame) * clip->num_bodies + clip->anchor_idx) * 4;
    Vec3d anc_pos{body_pos_w[pi], body_pos_w[pi + 1], body_pos_w[pi + 2]};
    Quatd anc_quat{body_quat_w[qi], body_quat_w[qi + 1], body_quat_w[qi + 2], body_quat_w[qi + 3]};
    Vec3d pos_b{};
    Quatd ori_q_b{};
    subtract_frame_transforms(st.root_pos_w, st.root_quat_w, anc_pos, anc_quat, pos_b, ori_q_b);
    auto m = matrix_from_quat(ori_q_b);
    pos3[0] = static_cast<float>(pos_b[0]);
    pos3[1] = static_cast<float>(pos_b[1]);
    pos3[2] = static_cast<float>(pos_b[2]);
    // ori_mat[:, :2].reshape(6)
    ori6[0] = static_cast<float>(m[0]);
    ori6[1] = static_cast<float>(m[1]);
    ori6[2] = static_cast<float>(m[3]);
    ori6[3] = static_cast<float>(m[4]);
    ori6[4] = static_cast<float>(m[6]);
    ori6[5] = static_cast<float>(m[7]);
}

// ---------------------------------------------------------------------------
// PolicyStack Construction & Control
// ---------------------------------------------------------------------------
PolicyStack::PolicyStack(std::shared_ptr<BundleDataCpp> bundle)
    : bundle_(std::move(bundle)) {
    obs_buf_.reserve(2048);
    rules_ = bundle_->safety_rules;
    default_attitude_rule_ = rules_.count("attitude") ? rules_.at("attitude")
                                                      : SafetyRule{"姿态偏差", 25.0, 45.0, 70.0, 0.12, "°", true};
    biped_attitude_rule_ = bundle_->biped_attitude_rule;
    for (int i = 0; i < kNumJoints; ++i) {
        if (bundle_->joint_names[i] == "head_yaw_joint") head_yaw_idx_ = i;
        else if (bundle_->joint_names[i] == "left_hip_pitch_joint") l_hip_idx_ = i;
        else if (bundle_->joint_names[i] == "right_hip_pitch_joint") r_hip_idx_ = i;
    }
    restart();
}

void PolicyStack::set_head_yaw_lock(bool locked) { head_yaw_lock_ = locked; }

void PolicyStack::set_safety_enabled(bool enabled) {
    safety_enabled_ = enabled;
    for (auto& kv : mon_elapsed_) kv.second = 0.0;
}

void PolicyStack::set_start_posture(const std::string& posture) {
    start_posture_ = (posture == "quad" || posture == "crawl") ? "quad" : "biped";
}

void PolicyStack::restart() {
    // HoldState
    hold_anchor_ = {0.0, 0.0, bundle_->biped_stand_height_m};
    hold_yaw_ = 0.0;
    hold_elapsed_ = 0.0;
    hold_last_step_ = -1;
    hold_initial_ = true;
    hold_was_stand_ = false;
    hold_captured_ = false;
    hold_valid_ = false;

    motion_down_state_.reset(&bundle_->motion_down);
    motion_up_state_.reset(&bundle_->motion_up);
    obs_history_.clear();

    double p0 = (start_posture_ == "biped") ? 1.0 : 0.0;
    slew_state_ = p0;
    slew_target_ = p0;
    slew_rate_ = bundle_->gate.slew_rate;
    direction_.clear();
    brake_elapsed_ = 0.0;
    brake_stable_elapsed_ = 0.0;
    brake_speed_ = 0.0;
    brake_ang_speed_ = 0.0;
    brake_notice_.clear();
    pending_request_.clear();
    requested_posture_.clear();
    cancel_requested_ = false;
    last_note_.clear();
    has_base_last_applied_ = false;
    has_handoff_from_ = false;
    handoff_left_ = 0;
    handoff_total_ = 0;
    handoff_for_up_ = false;
    crawl_align_phase_.clear();
    crawl_align_elapsed_ = 0.0;
    crawl_align_step_elapsed_ = 0.0;
    crawl_align_stable_elapsed_ = 0.0;
    crawl_align_hip_deg_ = 0.0;
    crawl_align_lat_deg_ = 0.0;
    prev_raw_biped_.fill(0.0f);
    prev_raw_crawl_.fill(0.0f);
    prev_raw_down_.fill(0.0f);
    prev_raw_up_.fill(0.0f);

    override_mode_.clear();
    pending_shutdown_ = false;
    shutdown_settle_s_ = 0.0;
    prone_settle_s_ = 0.0;
    has_prone_hold_target_ = false;
    has_active_skill_ = false;
    has_ext_blend_ = false;
    ext_blend_step_ = 0;
    ext_blend_total_ = 0;
    has_ext_last_applied_ = false;
    event_note_.clear();

    // Monitor reset
    mon_latched_ = false;
    mon_reason_.clear();
    mon_rule_key_.clear();
    mon_steps_ = 0;
    mon_elapsed_.clear();
    mon_values_.clear();
    mon_peaks_.clear();
    for (const auto& kv : rules_) {
        mon_elapsed_[kv.first] = 0.0;
        mon_peaks_[kv.first] = 0.0;
    }
    has_safety_prev_ = false;
    stages_ = {{"health", "pending"}, {"imu", "pending"}, {"motor", "pending"}, {"output", "pending"}};
    worst_joint_.clear();
}

void PolicyStack::release_latch_for_recovery() {
    mon_latched_ = false;
    mon_reason_.clear();
    mon_rule_key_.clear();
    for (auto& kv : mon_elapsed_) kv.second = 0.0;
    has_safety_prev_ = false;
    stages_ = {{"health", "pending"}, {"imu", "pending"}, {"motor", "pending"}, {"output", "pending"}};
}

bool PolicyStack::has_extended(const std::string& key) const {
    if (key == "motion_biped") return bundle_->motion_biped && bundle_->motion_biped->model.is_ready();
    if (key == "motion_crawl") return bundle_->motion_crawl && bundle_->motion_crawl->model.is_ready();
    if (key == "getup_getdown") return bundle_->getup_getdown && bundle_->getup_getdown->model.is_ready();
    if (key == "getup") return bundle_->getup && bundle_->getup->model.is_ready();
    if (key == "recovery") return bundle_->recovery && bundle_->recovery->model.is_ready();
    return false;
}

std::string PolicyStack::active_mode() const {
    if (override_mode_ == "startup_getup") return "getup";
    if (override_mode_ == "prone_settle") return "prone";
    if (!override_mode_.empty()) return override_mode_;
    if (!direction_.empty()) return "transition_" + direction_;
    return (slew_state_ < 0.5) ? "crawl" : "biped";
}

std::string PolicyStack::direction() const { return direction_; }

bool PolicyStack::is_power_or_recovery_busy() const {
    return override_mode_ == "getdown" || override_mode_ == "startup_getup" ||
           override_mode_ == "getup" || override_mode_ == "recovery" ||
           override_mode_ == "prone_settle" || pending_shutdown_;
}

bool PolicyStack::suppress_attitude_trip() const {
    if (override_mode_ == "getdown" || override_mode_ == "shutdown" ||
        override_mode_ == "startup_getup" || override_mode_ == "getup" ||
        override_mode_ == "recovery" || override_mode_ == "prone_settle") {
        return true;
    }
    if (override_mode_ == "motion_crawl" && has_active_skill_) {
        if (active_skill_.index == 3 || active_skill_.index == 4 || active_skill_.index == 5) {
            return true;
        }
    }
    return false;
}

std::string PolicyStack::status_line() const {
    if (!override_mode_.empty() || pending_shutdown_) {
        if (!event_note_.empty()) return event_note_;
        return override_mode_;
    }
    if (!event_note_.empty() && last_note_.empty()) return event_note_;
    return last_note_.empty() ? "idle" : last_note_;
}

Vec3d PolicyStack::reference_gravity() const {
    if (override_mode_ == "getdown" || override_mode_ == "shutdown" ||
        override_mode_ == "prone_settle" || override_mode_ == "recovery") {
        if (bundle_->has_prone_init) {
            return projected_gravity(bundle_->init_prone_rot_wxyz);
        }
    }
    if (override_mode_ == "startup_getup" || override_mode_ == "getup" || override_mode_ == "motion_crawl") {
        return projected_gravity(bundle_->init_crawl_rot_wxyz);
    }
    if (override_mode_ == "motion_biped") {
        return {0.0, 0.0, -1.0};
    }
    if (direction_ == "up") {
        return projected_gravity(motion_up_state_.root_quat_at());
    }
    if (direction_ == "down") {
        return projected_gravity(motion_down_state_.root_quat_at());
    }
    int f = (slew_state_ >= 0.5) ? 0 : std::max(0, bundle_->motion_down.total_frames - 1);
    return projected_gravity(motion_down_state_.root_quat_at(f));
}

std::array<float, kNumJoints> PolicyStack::neutral_reference_pose() const {
    std::string mode = active_mode();
    if (mode == "transition_down" && bundle_->motion_down.total_frames > 0) {
        std::array<float, kNumJoints> out{};
        size_t off = static_cast<size_t>(motion_down_state_.frame) * kNumJoints;
        std::memcpy(out.data(), bundle_->motion_down.joint_pos.data() + off, kNumJoints * sizeof(float));
        return out;
    }
    if (mode == "transition_up" && bundle_->motion_up.total_frames > 0) {
        std::array<float, kNumJoints> out{};
        size_t off = static_cast<size_t>(motion_up_state_.frame) * kNumJoints;
        std::memcpy(out.data(), bundle_->motion_up.joint_pos.data() + off, kNumJoints * sizeof(float));
        return out;
    }
    if (mode == "biped" || mode == "motion_biped") return bundle_->biped.default_joint_pos;
    if (mode == "crawl" || mode == "motion_crawl" || mode == "getup") return bundle_->crawl.default_joint_pos;
    if ((mode == "getdown" || mode == "recovery" || mode == "prone" || mode == "shutdown") && bundle_->has_prone_init) {
        return bundle_->init_prone_pos;
    }
    return bundle_->crawl.default_joint_pos;
}

// ---------------------------------------------------------------------------
// Operator Actions
// ---------------------------------------------------------------------------
void PolicyStack::request_posture(const std::string& posture) {
    if (posture != "biped" && posture != "quad") {
        throw std::invalid_argument("未知姿态: " + posture);
    }
    if (is_power_or_recovery_busy() || override_mode_ == "shutdown") {
        throw std::runtime_error("当前处于开关机或恢复阶段，禁止切换站立姿态");
    }
    if (override_mode_ == "motion_biped" || override_mode_ == "motion_crawl") {
        exit_override_to_base(12, "姿态切换中止表演动作");
    }
    requested_posture_ = posture;
}

void PolicyStack::request_cancel() {
    if (override_mode_ == "motion_biped" || override_mode_ == "motion_crawl") {
        exit_override_to_base(12, "已中止表演动作");
        return;
    }
    pending_shutdown_ = false;
    cancel_requested_ = true;
}

std::array<float, kNumJoints> PolicyStack::seed_q() const {
    if (has_ext_last_applied_) return ext_last_applied_;
    if (has_last_q_meas_) return last_q_meas_;
    return (slew_state_ < 0.5) ? bundle_->crawl.default_joint_pos : bundle_->biped.default_joint_pos;
}

void PolicyStack::begin_ext_blend(int steps) {
    if (steps > 0 && has_ext_last_applied_) {
        ext_blend_from_ = ext_last_applied_;
        ext_blend_total_ = steps;
        ext_blend_step_ = 0;
        has_ext_blend_ = true;
    } else {
        has_ext_blend_ = false;
        ext_blend_total_ = 0;
        ext_blend_step_ = 0;
    }
}

std::array<float, kNumJoints> PolicyStack::apply_ext_blend(const std::array<float, kNumJoints>& target) {
    if (has_ext_blend_ && ext_blend_total_ > 0) {
        ext_blend_step_ += 1;
        auto out = cosine_blend(ext_blend_from_, target, ext_blend_step_, ext_blend_total_);
        if (ext_blend_step_ >= ext_blend_total_) {
            has_ext_blend_ = false;
            ext_blend_total_ = 0;
            ext_blend_step_ = 0;
        }
        return out;
    }
    return target;
}

void PolicyStack::sync_base_to_posture(const std::string& posture, const std::array<float, kNumJoints>& applied) {
    double p = (posture == "biped") ? 1.0 : 0.0;
    slew_state_ = p;
    slew_target_ = p;
    direction_.clear();
    pending_request_.clear();
    brake_elapsed_ = 0.0;
    brake_stable_elapsed_ = 0.0;
    hold_initial_ = true;
    hold_was_stand_ = false;
    hold_captured_ = false;
    hold_valid_ = false;
    hold_elapsed_ = 0.0;
    hold_last_step_ = -1;
    base_last_applied_ = applied;
    has_base_last_applied_ = true;
    store_previous_raw(applied);
}

void PolicyStack::exit_override_to_base(int blend_steps, const std::string& note, const std::string& target_posture) {
    override_mode_.clear();
    has_active_skill_ = false;
    if (!target_posture.empty() && has_ext_last_applied_) {
        sync_base_to_posture(target_posture, ext_last_applied_);
    } else if (has_ext_last_applied_) {
        store_previous_raw(ext_last_applied_);
    }
    begin_ext_blend(blend_steps);
    event_note_ = note;
}

SkillInfoCpp PolicyStack::request_motion(const std::string& skill_spec, const std::string& source) {
    const SkillInfoCpp* sk = resolve_skill(skill_spec);
    if (!sk || (sk->group != "biped" && sk->group != "crawl")) {
        throw std::invalid_argument("未知表演动作: " + skill_spec);
    }
    if (is_power_or_recovery_busy() || override_mode_ == "shutdown") {
        throw std::runtime_error("当前处于开关机或恢复状态，禁止触发表演动作");
    }
    if (!direction_.empty() || !pending_request_.empty()) {
        throw std::runtime_error("姿态过渡进行中，请等待稳定完成后再触发表演动作");
    }
    std::string steady = active_mode();
    auto q0 = seed_q();
    if (sk->group == "biped") {
        if (steady != "biped" && steady != "motion_biped") {
            throw std::runtime_error("姿态隔离：当前为 " + steady + "，禁止触发双足表演动作 " + sk->code);
        }
        if (!has_extended("motion_biped")) {
            throw std::runtime_error("当前模型包未包含双足表演模型 motion_biped");
        }
        dist_biped_.skill_idx = sk->index;
        dist_biped_.step = 0;
        dist_biped_.last_abs_target = q0;
    } else {
        if (steady != "crawl" && steady != "motion_crawl") {
            throw std::runtime_error("姿态隔离：当前为 " + steady + "，禁止触发四足表演动作 " + sk->code);
        }
        if (!has_extended("motion_crawl")) {
            throw std::runtime_error("当前模型包未包含四足表演模型 motion_crawl");
        }
        dist_crawl_.skill_idx = sk->index;
        dist_crawl_.step = 0;
        dist_crawl_.last_abs_target = q0;
    }
    override_mode_ = "motion_" + sk->group;
    active_skill_ = *sk;
    has_active_skill_ = true;
    begin_ext_blend(15);
    event_note_ = source + "触发 " + sk->code + " " + sk->label_zh;
    return *sk;
}

bool PolicyStack::cancel_motion(const std::string& source) {
    if (override_mode_ != "motion_biped" && override_mode_ != "motion_crawl") return false;
    exit_override_to_base(12, source + "中止表演动作，恢复稳态");
    return true;
}

std::string PolicyStack::request_shutdown(bool /*allow_down*/, const std::string& source) {
    if (!has_extended("getup_getdown")) {
        throw std::runtime_error("当前模型包未包含开关机模型 getup_getdown");
    }
    if (override_mode_ == "shutdown") return "shutdown";
    if (override_mode_ == "getdown" || pending_shutdown_) {
        throw std::runtime_error("关机趴下进行中，请等待完成");
    }
    if (override_mode_ == "startup_getup" || override_mode_ == "getup" ||
        override_mode_ == "recovery" || override_mode_ == "prone_settle") {
        throw std::runtime_error("开机或倒地恢复进行中，请等待完成后再关机");
    }
    if (!direction_.empty() || !pending_request_.empty()) {
        throw std::runtime_error("姿态过渡进行中，请等待稳定后再关机");
    }
    if (override_mode_ == "motion_biped" || (override_mode_.empty() && active_mode() != "crawl")) {
        throw std::runtime_error("关机动作仅允许在四足状态下触发，请先按 X 切回四足后再按 B 关机");
    }
    if (override_mode_ == "motion_crawl") {
        exit_override_to_base(0, source + "关机中止四足表演");
    }
    dist_power_.skill_idx = 1;
    dist_power_.step = 0;
    dist_power_.last_abs_target = seed_q();
    override_mode_ = "getdown";
    active_skill_ = kPowerSkills[1];
    has_active_skill_ = true;
    begin_ext_blend(15);
    event_note_ = source + "关机：执行缓慢趴下 (power:getdown)";
    return "getdown";
}

std::string PolicyStack::request_startup(
    bool allow_recovery, const std::string& source,
    const std::array<float, kNumJoints>* seed_q_ptr, bool force_from_prone) {
    if (!has_extended("getup_getdown") && !has_extended("getup")) {
        throw std::runtime_error("当前模型包未包含开机起身模型");
    }
    if (override_mode_ == "startup_getup" || override_mode_ == "getup" ||
        override_mode_ == "recovery" || override_mode_ == "prone_settle") {
        throw std::runtime_error("开机起身或倒地恢复进行中，请等待完成");
    }
    if (override_mode_ == "getdown" || pending_shutdown_) {
        throw std::runtime_error("关机趴下进行中，请等待完成后再开机");
    }
    if (!force_from_prone && override_mode_ != "shutdown") {
        throw std::runtime_error("机器人已处于开机运行态（四足态按 B 可执行关机）");
    }
    auto q0 = seed_q_ptr ? *seed_q_ptr : seed_q();
    ext_last_applied_ = q0;
    has_ext_last_applied_ = true;
    bool is_prone = force_from_prone || (last_proj_g_[0] > 0.35 && last_proj_g_[2] < 0.25);
    if (!is_prone && allow_recovery && has_extended("recovery") && has_extended("getup")) {
        smooth_recovery_.filtered = q0;
        smooth_recovery_.last_raw.fill(0.0f);
        smooth_recovery_.elapsed_s = 0.0;
        override_mode_ = "recovery";
        has_active_skill_ = false;
        begin_ext_blend(15);
        event_note_ = source + "开机：机身非趴卧，先执行倒地恢复再起身";
        return "recovery";
    }
    if (has_extended("getup")) {
        smooth_getup_.filtered = q0;
        smooth_getup_.last_raw.fill(0.0f);
        smooth_getup_.elapsed_s = 0.0;
        override_mode_ = "getup";
        has_active_skill_ = false;
        begin_ext_blend(force_from_prone ? 0 : 15);
        event_note_ = source + "开机：执行平滑起身至四足 (getup)";
        return "getup";
    }
    dist_power_.skill_idx = 0;
    dist_power_.step = 0;
    dist_power_.last_abs_target = q0;
    override_mode_ = "startup_getup";
    active_skill_ = kPowerSkills[0];
    has_active_skill_ = true;
    begin_ext_blend(force_from_prone ? 0 : 15);
    event_note_ = source + "开机：执行趴卧起身至四足 (power:getup)";
    return "startup_getup";
}

std::string PolicyStack::request_power_toggle(bool allow_down, bool allow_recovery, const std::string& source) {
    if (override_mode_ == "shutdown") {
        return request_startup(allow_recovery, source);
    }
    return request_shutdown(allow_down, source);
}

std::string PolicyStack::request_recovery(const std::string& source) {
    if (!has_extended("recovery") || !has_extended("getup")) {
        throw std::runtime_error("当前模型包未包含倒地恢复模型 (recovery/getup)");
    }
    if (override_mode_ == "recovery" || override_mode_ == "prone_settle" ||
        override_mode_ == "getup" || override_mode_ == "startup_getup") {
        throw std::runtime_error("倒地恢复或起身进行中，请等待完成");
    }
    pending_shutdown_ = false;
    smooth_recovery_.filtered = seed_q();
    smooth_recovery_.last_raw.fill(0.0f);
    smooth_recovery_.elapsed_s = 0.0;
    override_mode_ = "recovery";
    has_active_skill_ = false;
    begin_ext_blend(15);
    event_note_ = source + "触发倒地恢复 (recovery → getup → crawl)";
    return "recovery";
}

// ---------------------------------------------------------------------------
// Observation Builder & Inference
// ---------------------------------------------------------------------------
std::array<float, 6> PolicyStack::observe_hold(const RobotState& st, const std::array<float, 3>& cmd, double dt) {
    bool stand = (std::hypot(cmd[0], cmd[1]) < 0.01 && std::abs(cmd[2]) < 0.02);
    bool entering = stand && !hold_was_stand_;
    bool moving = !stand;
    if (entering || moving) {
        hold_elapsed_ = 0.0;
        hold_captured_ = false;
    }
    if (hold_last_step_ != st.step_index && hold_last_step_ >= 0 && stand && !entering) {
        hold_elapsed_ += dt;
    }
    if (moving) hold_initial_ = false;
    if (stand && !hold_captured_ && (hold_initial_ || hold_elapsed_ >= 0.5 - 1e-6)) {
        hold_anchor_ = {st.root_pos_w[0], st.root_pos_w[1], bundle_->biped_stand_height_m};
        hold_yaw_ = st.heading_w();
        hold_captured_ = true;
    }
    double delay = hold_initial_ ? 0.2 : 0.5;
    hold_valid_ = stand && hold_captured_ && (hold_elapsed_ >= delay - 1e-6);
    hold_was_stand_ = stand;
    hold_last_step_ = st.step_index;
    if (!hold_valid_) return {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    double dx = st.root_pos_w[0] - hold_anchor_[0];
    double dy = st.root_pos_w[1] - hold_anchor_[1];
    double dz = st.root_pos_w[2] - hold_anchor_[2];
    double c = std::cos(hold_yaw_), s = std::sin(hold_yaw_);
    double angle = st.heading_w() - hold_yaw_;
    return {
        static_cast<float>((c * dx + s * dy) / 0.01),
        static_cast<float>((-s * dx + c * dy) / 0.01),
        static_cast<float>(dz / 0.005),
        static_cast<float>(std::sin(angle)),
        static_cast<float>(std::cos(angle)),
        1.0f,
    };
}

int PolicyStack::build_obs(
    const ControllerMetaCpp& meta, const RobotState& st,
    const std::array<float, 3>& cmd_b, const std::array<float, kNumJoints>& prev_raw) {
    std::array<float, kNumJoints> q_rel{};
    std::array<float, kNumJoints> qd = st.joint_vel;
    std::array<float, kNumJoints> last_raw = prev_raw;
    for (int i = 0; i < kNumJoints; ++i) {
        q_rel[i] = st.joint_pos[i] - meta.default_joint_pos[i];
    }
    if (!st.neutral_joint_indices.empty()) {
        if (meta.name == "transition_down" || meta.name == "transition_up") {
            const auto& pl = (meta.name == "transition_down") ? motion_down_state_ : motion_up_state_;
            size_t joff = static_cast<size_t>(pl.frame) * kNumJoints;
            for (int idx : st.neutral_joint_indices) {
                float rq = pl.clip->joint_pos[joff + idx];
                float rdq = pl.clip->joint_vel[joff + idx];
                q_rel[idx] = rq - meta.default_joint_pos[idx];
                qd[idx] = rdq;
                float sc = meta.action_scale[idx];
                last_raw[idx] = (sc != 0.0f) ? ((rq - meta.default_joint_pos[idx]) / sc) : 0.0f;
            }
        } else {
            for (int idx : st.neutral_joint_indices) {
                q_rel[idx] = 0.0f;
                last_raw[idx] = 0.0f;
            }
        }
    }

    // Compute per-term vectors into small stack map
    Vec3d pg = st.projected_gravity_b();
    Vec3d crawl_lv{}, crawl_av{};
    if (meta.name == "crawl") {
        Quatd chq = crawl_heading_quat(st.root_quat_w);
        crawl_lv = quat_apply_inverse(chq, st.root_lin_vel_w);
        crawl_av = quat_apply_inverse(chq, st.root_ang_vel_w);
    }
    float tr_cmd[46]{}, tr_pos[3]{}, tr_ori[6]{};
    if (meta.name == "transition_down" || meta.name == "transition_up") {
        const auto& pl = (meta.name == "transition_down") ? motion_down_state_ : motion_up_state_;
        pl.tracking_obs(st, tr_cmd, tr_pos, tr_ori);
    }

    auto append_term = [&](const std::string& t, std::vector<float>& dst) {
        if (t == "base_lin_vel") {
            const auto& v = (meta.name == "crawl") ? crawl_lv : st.imu_lin_vel_b;
            dst.push_back(static_cast<float>(v[0]));
            dst.push_back(static_cast<float>(v[1]));
            dst.push_back(static_cast<float>(v[2]));
        } else if (t == "base_ang_vel") {
            const auto& v = (meta.name == "crawl") ? crawl_av : st.imu_ang_vel_b;
            dst.push_back(static_cast<float>(v[0]));
            dst.push_back(static_cast<float>(v[1]));
            dst.push_back(static_cast<float>(v[2]));
        } else if (t == "projected_gravity") {
            dst.push_back(static_cast<float>(pg[0]));
            dst.push_back(static_cast<float>(pg[1]));
            dst.push_back(static_cast<float>(pg[2]));
        } else if (t == "joint_pos") {
            dst.insert(dst.end(), q_rel.begin(), q_rel.end());
        } else if (t == "joint_vel") {
            dst.insert(dst.end(), qd.begin(), qd.end());
        } else if (t == "actions") {
            dst.insert(dst.end(), last_raw.begin(), last_raw.end());
        } else if (t == "command") {
            if (meta.name == "transition_down" || meta.name == "transition_up") {
                dst.insert(dst.end(), tr_cmd, tr_cmd + 46);
            } else {
                dst.insert(dst.end(), cmd_b.begin(), cmd_b.end());
            }
        } else if (t == "stand_hold") {
            auto hs = observe_hold(st, cmd_b, bundle_->step_dt);
            dst.insert(dst.end(), hs.begin(), hs.end());
        } else if (t == "crawl_phase") {
            double moving = (std::hypot(cmd_b[0], cmd_b[1]) + std::abs(cmd_b[2]) > bundle_->crawl_moving_threshold) ? 1.0 : 0.0;
            double phase = (st.step_index * bundle_->step_dt) / bundle_->crawl_period_s;
            dst.push_back(static_cast<float>(std::sin(2.0 * kPi * phase) * moving));
            dst.push_back(static_cast<float>(std::cos(2.0 * kPi * phase) * moving));
        } else if (t == "motion_anchor_pos_b") {
            dst.insert(dst.end(), tr_pos, tr_pos + 3);
        } else if (t == "motion_anchor_ori_b") {
            dst.insert(dst.end(), tr_ori, tr_ori + 6);
        }
    };

    obs_buf_.clear();
    if (meta.history_length <= 1) {
        for (const auto& t : meta.obs_terms) {
            append_term(t, obs_buf_);
        }
    } else {
        auto& buf_map = obs_history_[meta.name];
        for (const auto& t : meta.obs_terms) {
            std::vector<float> vec;
            vec.reserve(46);
            append_term(t, vec);
            auto& dq = buf_map[t];
            if (dq.empty()) {
                for (int i = 0; i < meta.history_length; ++i) dq.push_back(vec);
            } else {
                if (static_cast<int>(dq.size()) >= meta.history_length) dq.pop_front();
                dq.push_back(std::move(vec));
            }
            for (const auto& frame_v : dq) {
                obs_buf_.insert(obs_buf_.end(), frame_v.begin(), frame_v.end());
            }
        }
    }
    return static_cast<int>(obs_buf_.size());
}

std::array<float, kNumJoints> PolicyStack::run_base_teacher(
    const std::string& name, const RobotState& st, const std::array<float, 3>& cmd_b) {
    const ControllerMetaCpp* meta = nullptr;
    const std::array<float, kNumJoints>* prev_raw = nullptr;
    if (name == "biped") { meta = &bundle_->biped; prev_raw = &prev_raw_biped_; }
    else if (name == "crawl") { meta = &bundle_->crawl; prev_raw = &prev_raw_crawl_; }
    else if (name == "transition_down") { meta = &bundle_->transition_down; prev_raw = &prev_raw_down_; }
    else { meta = &bundle_->transition_up; prev_raw = &prev_raw_up_; }

    int dim = build_obs(*meta, st, cmd_b, *prev_raw);
    if (dim != meta->obs_dim) {
        throw std::runtime_error(name + ": obs_dim mismatch " + std::to_string(dim) + " != " + std::to_string(meta->obs_dim));
    }
    std::array<float, kNumJoints> raw{};
    meta->model.infer(obs_buf_.data(), raw.data());
    std::array<float, kNumJoints> out{};
    for (int i = 0; i < kNumJoints; ++i) {
        out[i] = meta->default_joint_pos[i] + raw[i] * meta->action_scale[i];
    }
    return out;
}

std::array<float, kNumJoints> PolicyStack::run_distilled_step(
    const ExtendedControllerMetaCpp& meta, DistilledState& ds, const RobotState& st) {
    const auto& skills = skills_for_group(meta.group);
    const auto& sk = skills[ds.skill_idx];
    double p = std::clamp(static_cast<double>(ds.step) / static_cast<double>(std::max(sk.clip_steps - 1, 1)), 0.0, 1.0);
    double two_pi = 2.0 * kPi;
    Vec3d pg = st.projected_gravity_b();

    obs_buf_.clear();
    for (size_t i = 0; i < skills.size(); ++i) {
        obs_buf_.push_back((static_cast<int>(i) == ds.skill_idx) ? 1.0f : 0.0f);
    }
    obs_buf_.push_back(static_cast<float>(p));
    obs_buf_.push_back(static_cast<float>(std::sin(two_pi * p)));
    obs_buf_.push_back(static_cast<float>(std::cos(two_pi * p)));
    obs_buf_.push_back(static_cast<float>(std::sin(2.0 * two_pi * p)));
    obs_buf_.push_back(static_cast<float>(std::cos(2.0 * two_pi * p)));
    obs_buf_.push_back(static_cast<float>(std::sin(4.0 * two_pi * p)));
    obs_buf_.push_back(static_cast<float>(std::cos(4.0 * two_pi * p)));
    obs_buf_.push_back(static_cast<float>(pg[0]));
    obs_buf_.push_back(static_cast<float>(pg[1]));
    obs_buf_.push_back(static_cast<float>(pg[2]));
    obs_buf_.push_back(static_cast<float>(st.imu_ang_vel_b[0]));
    obs_buf_.push_back(static_cast<float>(st.imu_ang_vel_b[1]));
    obs_buf_.push_back(static_cast<float>(st.imu_ang_vel_b[2]));
    for (int i = 0; i < kNumJoints; ++i) obs_buf_.push_back(st.joint_pos[i]);
    for (int i = 0; i < kNumJoints; ++i) obs_buf_.push_back(st.joint_vel[i]);
    for (int i = 0; i < kNumJoints; ++i) obs_buf_.push_back(ds.last_abs_target[i]);

    std::array<float, kNumJoints> target{};
    meta.model.infer(obs_buf_.data(), target.data());
    ds.last_abs_target = target;
    ds.step += 1;
    return target;
}

std::array<float, kNumJoints> PolicyStack::run_smooth_step(
    const ExtendedControllerMetaCpp& meta, SmoothState& ss, const RobotState& st, double dt) {
    double phase = std::clamp(ss.elapsed_s / std::max(meta.duration_s, 1e-6), 0.0, 1.0);
    float is_hold = (phase >= 1.0) ? 1.0f : 0.0f;
    Vec3d pg = st.projected_gravity_b();

    obs_buf_.clear();
    obs_buf_.push_back(static_cast<float>(phase));
    obs_buf_.push_back(is_hold);
    obs_buf_.push_back(static_cast<float>(pg[0]));
    obs_buf_.push_back(static_cast<float>(pg[1]));
    obs_buf_.push_back(static_cast<float>(pg[2]));
    obs_buf_.push_back(static_cast<float>(st.imu_ang_vel_b[0]));
    obs_buf_.push_back(static_cast<float>(st.imu_ang_vel_b[1]));
    obs_buf_.push_back(static_cast<float>(st.imu_ang_vel_b[2]));
    for (int i = 0; i < kNumJoints; ++i) obs_buf_.push_back(st.joint_pos[i] - meta.default_joint_pos[i]);
    for (int i = 0; i < kNumJoints; ++i) obs_buf_.push_back(st.joint_vel[i]);
    for (int i = 0; i < kNumJoints; ++i) obs_buf_.push_back(ss.filtered[i] - meta.default_joint_pos[i]);
    for (int i = 0; i < kNumJoints; ++i) obs_buf_.push_back(ss.last_raw[i]);

    std::array<float, kNumJoints> raw{};
    meta.model.infer(obs_buf_.data(), raw.data());
    ss.last_raw = raw;

    float alpha = static_cast<float>(1.0 - std::exp(-dt / std::max(meta.time_constant_s, 1e-6)));
    float max_delta = static_cast<float>(meta.max_vel_rad_s * dt);
    for (int i = 0; i < kNumJoints; ++i) {
        float lo = st.joint_limits[i][0] + 0.005f;
        float hi = st.joint_limits[i][1] - 0.005f;
        float desired = std::clamp(raw[i] + meta.default_joint_pos[i], lo, hi);
        float ema = ss.filtered[i] + alpha * (desired - ss.filtered[i]);
        float clamped = std::clamp(ema, ss.filtered[i] - max_delta, ss.filtered[i] + max_delta);
        ss.filtered[i] = std::clamp(clamped, lo, hi);
    }
    ss.elapsed_s += dt;
    return ss.filtered;
}

void PolicyStack::store_previous_raw(const std::array<float, kNumJoints>& applied) {
    prev_raw_biped_ = safe_inverse_raw(applied, bundle_->biped.default_joint_pos, bundle_->biped.action_scale);
    prev_raw_crawl_ = safe_inverse_raw(applied, bundle_->crawl.default_joint_pos, bundle_->crawl.action_scale);
    prev_raw_down_ = safe_inverse_raw(applied, bundle_->transition_down.default_joint_pos, bundle_->transition_down.action_scale);
    prev_raw_up_ = safe_inverse_raw(applied, bundle_->transition_up.default_joint_pos, bundle_->transition_up.action_scale);
}

bool PolicyStack::stopped_safely(const RobotState& st) {
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(st.root_lin_vel_w[i]) || !std::isfinite(st.root_ang_vel_w[i])) {
            brake_speed_ = brake_ang_speed_ = NAN;
            return false;
        }
    }
    for (int i = 0; i < 4; ++i) {
        if (!std::isfinite(st.root_quat_w[i])) {
            brake_speed_ = brake_ang_speed_ = NAN;
            return false;
        }
    }
    brake_speed_ = std::hypot(st.root_lin_vel_w[0], st.root_lin_vel_w[1]);
    brake_ang_speed_ = vec3_norm(st.root_ang_vel_w);
    const auto& q = st.root_quat_w;
    double upright = 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]);
    return brake_speed_ <= bundle_->gate.settle_speed &&
           brake_ang_speed_ <= bundle_->gate.settle_angular_speed &&
           upright >= std::cos(deg2rad(bundle_->gate.settle_tilt_deg)) &&
           std::abs(quat_norm(q) - 1.0) < 0.05;
}

std::tuple<double, double, double> PolicyStack::crawl_align_metrics(const RobotState& st) {
    double hip_asym_deg = 0.0;
    if (l_hip_idx_ >= 0 && r_hip_idx_ >= 0) {
        hip_asym_deg = std::abs(rad2deg(static_cast<double>(st.joint_pos[l_hip_idx_] + st.joint_pos[r_hip_idx_])));
    }
    Vec3d gb = st.projected_gravity_b();
    bool gb_ok = std::isfinite(gb[0]) && std::isfinite(gb[1]) && std::isfinite(gb[2]);
    double lat_tilt_deg = gb_ok ? rad2deg(std::asin(std::min(1.0, std::abs(gb[1])))) : 0.0;
    bool gy_ok = std::isfinite(st.imu_ang_vel_b[0]) && std::isfinite(st.imu_ang_vel_b[1]) && std::isfinite(st.imu_ang_vel_b[2]);
    double ang_vel = gy_ok ? vec3_norm(st.imu_ang_vel_b) : 0.0;
    crawl_align_hip_deg_ = hip_asym_deg;
    crawl_align_lat_deg_ = lat_tilt_deg;
    return {hip_asym_deg, lat_tilt_deg, ang_vel};
}

void PolicyStack::engage_transition(const std::string& dir, double phase, const RobotState& st) {
    if (direction_ == "down") motion_down_state_.hold();
    else if (direction_ == "up") motion_up_state_.hold();
    auto& pl = (dir == "down") ? motion_down_state_ : motion_up_state_;
    int f = reference_frame(phase, pl.clip->total_frames, dir);
    pl.start(st, f);
    pl.hold();
    direction_ = dir;
}

std::pair<std::array<float, kNumJoints>, bool> PolicyStack::step_base_gated(
    const RobotState& st, std::array<float, 3> cmd_b) {
    const double dt = bundle_->step_dt;
    const auto& g = bundle_->gate;
    bool zero_twist = false;

    std::string req = requested_posture_;
    bool cancel = cancel_requested_;
    requested_posture_.clear();
    cancel_requested_ = false;

    if (cancel) {
        bool was_braking = !pending_request_.empty();
        std::string prev_pending = pending_request_;
        pending_request_.clear();
        brake_elapsed_ = 0.0;
        brake_stable_elapsed_ = 0.0;
        crawl_align_phase_.clear();
        brake_notice_ = "已取消姿态切换";
        if (was_braking && prev_pending == "biped") {
            slew_target_ = 0.0;
        } else {
            slew_target_ = (was_braking || start_posture_ == "biped") ? 1.0 : 0.0;
        }
    } else if (!req.empty()) {
        if (req == "quad" && slew_state_ >= 1.0 - g.interior_eps && direction_ != "down") {
            if (pending_request_.empty()) {
                brake_elapsed_ = 0.0;
                brake_stable_elapsed_ = 0.0;
                pending_request_ = req;
                brake_notice_.clear();
            }
        } else if (req == "biped" && g.crawl_align_enabled && slew_state_ <= g.interior_eps && direction_ != "up") {
            auto [hip_asym, lat_deg, ang_vel] = crawl_align_metrics(st);
            bool need_step = (hip_asym > g.crawl_align_hip_trigger_deg || lat_deg > g.crawl_align_max_lat_deg);
            bool need_settle = (ang_vel > g.crawl_align_max_ang_vel);
            if (need_step || need_settle) {
                pending_request_ = "biped";
                crawl_align_phase_ = need_step ? "step" : "settle";
                crawl_align_elapsed_ = 0.0;
                crawl_align_step_elapsed_ = 0.0;
                crawl_align_stable_elapsed_ = 0.0;
                brake_notice_.clear();
            } else {
                pending_request_.clear();
                crawl_align_phase_.clear();
                brake_notice_.clear();
                slew_target_ = 1.0;
            }
        } else {
            pending_request_.clear();
            brake_elapsed_ = 0.0;
            brake_stable_elapsed_ = 0.0;
            crawl_align_phase_.clear();
            brake_notice_.clear();
            slew_target_ = (req == "biped") ? 1.0 : 0.0;
        }
    }

    if (pending_request_ == "quad") {
        zero_twist = true;
        cmd_b = {0.0f, 0.0f, 0.0f};
        bool stab = stopped_safely(st);
        brake_elapsed_ += dt;
        brake_stable_elapsed_ = stab ? (brake_stable_elapsed_ + dt) : 0.0;
        double min_s = std::max(g.settle_min_s, g.settle_steps * dt);
        double to_s = std::max(g.settle_timeout_s, g.settle_steps * dt);
        if (brake_elapsed_ + 1e-9 >= min_s && brake_stable_elapsed_ + 1e-9 >= g.settle_stable_s) {
            slew_target_ = 0.0;
            pending_request_.clear();
            brake_notice_ = "已停稳，开始趴下";
        } else if (brake_elapsed_ + 1e-9 >= to_s) {
            pending_request_.clear();
            brake_notice_ = "刹停超时，已取消趴下；请先停稳后重试";
        }
    } else if (pending_request_ == "biped") {
        zero_twist = true;
        auto [hip_asym, lat_deg, ang_vel] = crawl_align_metrics(st);
        crawl_align_elapsed_ += dt;
        if (crawl_align_elapsed_ + 1e-9 >= g.crawl_align_timeout_s) {
            pending_request_.clear();
            crawl_align_phase_.clear();
            slew_target_ = 1.0;
            brake_notice_ = "对齐超时，继续起立";
            cmd_b = {0.0f, 0.0f, 0.0f};
        } else if (crawl_align_phase_ == "step") {
            crawl_align_step_elapsed_ += dt;
            cmd_b = {static_cast<float>(g.crawl_align_vx_mps), 0.0f, 0.0f};
            bool aligned = (crawl_align_step_elapsed_ + 1e-9 >= g.crawl_align_min_step_s &&
                            hip_asym <= g.crawl_align_hip_ok_deg &&
                            lat_deg <= g.crawl_align_lat_ok_deg);
            if (aligned || crawl_align_step_elapsed_ + 1e-9 >= g.crawl_align_max_step_s) {
                crawl_align_phase_ = "settle";
                crawl_align_stable_elapsed_ = 0.0;
            }
        } else {
            cmd_b = {0.0f, 0.0f, 0.0f};
            if (ang_vel <= g.crawl_align_max_ang_vel) {
                crawl_align_stable_elapsed_ += dt;
            } else {
                crawl_align_stable_elapsed_ = 0.0;
            }
            if (crawl_align_stable_elapsed_ + 1e-9 >= g.crawl_align_settle_s) {
                pending_request_.clear();
                crawl_align_phase_.clear();
                slew_target_ = 1.0;
                brake_notice_ = "双脚已对齐停稳，开始站起";
            }
        }
    }

    bool slew_moving = std::abs(slew_target_ - slew_state_) > 1e-6;
    if (g.match_reference_duration && slew_moving) {
        std::string d = (slew_target_ - slew_state_ > 0.0) ? "up" : "down";
        const auto& clip = (d == "up") ? bundle_->motion_up : bundle_->motion_down;
        double dur = std::max(1, clip.total_frames - 1) * dt;
        double speed = (d == "up") ? g.up_playback_speed : 1.0;
        slew_rate_ = speed / std::max(dur, dt);
    }

    double limit = slew_rate_ * dt;
    if (g.slew_profile == "ease") {
        double mid = endpoint_weight(slew_state_, 2);
        limit *= g.ease_floor + (1.0 - g.ease_floor) * mid;
    }
    double delta = std::clamp(slew_target_ - slew_state_, -limit, limit);
    slew_state_ = std::clamp(slew_state_ + delta, 0.0, 1.0);
    double p = slew_state_;
    bool moving = std::abs(slew_target_ - p) > g.interior_eps;
    std::string dir = moving ? ((slew_target_ > p) ? "up" : "down") : "";

    if (!dir.empty() && dir != direction_) {
        has_handoff_from_ = false;
        handoff_left_ = 0;
        handoff_total_ = 0;
        handoff_for_up_ = false;
        engage_transition(dir, p, st);
    } else if (dir.empty() && !direction_.empty()) {
        std::string prev_dir = direction_;
        if (prev_dir == "up") {
            hold_initial_ = true;
            hold_was_stand_ = false;
            hold_captured_ = false;
            hold_valid_ = false;
            hold_elapsed_ = 0.0;
            hold_last_step_ = -1;
        }
        if (prev_dir == "down") motion_down_state_.hold();
        else motion_up_state_.hold();
        direction_.clear();
        int blend_steps = (prev_dir == "up" && g.has_up_handoff_blend_steps)
                              ? g.up_handoff_blend_steps
                              : g.handoff_blend_steps;
        if (blend_steps > 0 && has_base_last_applied_) {
            handoff_from_ = base_last_applied_;
            has_handoff_from_ = true;
            handoff_total_ = blend_steps;
            handoff_left_ = handoff_total_;
            handoff_for_up_ = (prev_dir == "up");
        }
    }

    if (!dir.empty()) {
        auto& pl = (dir == "down") ? motion_down_state_ : motion_up_state_;
        pl.set_frame(reference_frame(p, pl.clip->total_frames, dir));
        if (dir == "up") {
            hold_initial_ = true;
            hold_was_stand_ = false;
            hold_captured_ = false;
            hold_valid_ = false;
            hold_elapsed_ = 0.0;
            hold_last_step_ = -1;
        }
    }

    if ((g.zero_twist_in_interior && moving) || (handoff_left_ > 0 && handoff_for_up_)) {
        zero_twist = true;
        cmd_b = {0.0f, 0.0f, 0.0f};
    }

    // Optimization: skip evaluating zero-weight actor when at exact steady endpoint & history_length==1
    // Also skip evaluating crawl & biped during transition if mix == 0.0 (e.g. up_endpoint_mix == 0.0)!
    double trans_mix = (direction_ == "up" && g.has_up_endpoint_mix) ? g.up_endpoint_mix : g.endpoint_mix;
    bool need_endpoints = direction_.empty() || (trans_mix > 0.0) ||
                          (bundle_->biped.history_length > 1) || (bundle_->crawl.history_length > 1);
    std::array<float, kNumJoints> a_end{};
    if (need_endpoints) {
        bool need_biped = (p > 0.0) || (bundle_->biped.history_length > 1);
        bool need_crawl = (p < 1.0) || (bundle_->crawl.history_length > 1);
        if (need_biped && need_crawl) {
            auto a_crawl = run_base_teacher("crawl", st, cmd_b);
            auto a_biped = run_base_teacher("biped", st, cmd_b);
            for (int i = 0; i < kNumJoints; ++i) {
                a_end[i] = static_cast<float>((1.0 - p) * a_crawl[i] + p * a_biped[i]);
            }
        } else if (need_biped) {
            a_end = run_base_teacher("biped", st, cmd_b);
        } else {
            a_end = run_base_teacher("crawl", st, cmd_b);
        }
    }

    std::array<float, kNumJoints> action = a_end;
    if (direction_.empty()) {
        if (handoff_left_ > 0 && has_handoff_from_) {
            int step_i = handoff_total_ - handoff_left_ + 1;
            action = cosine_blend(handoff_from_, action, step_i, handoff_total_);
            handoff_left_ -= 1;
            if (handoff_left_ == 0) handoff_for_up_ = false;
        }
    } else {
        auto a_dir = run_base_teacher("transition_" + direction_, st, cmd_b);
        double w = endpoint_weight(p, g.endpoint_sharpness) * trans_mix;
        for (int i = 0; i < kNumJoints; ++i) {
            action[i] = static_cast<float>(w * a_end[i] + (1.0 - w) * a_dir[i]);
        }
    }

    base_last_applied_ = action;
    has_base_last_applied_ = true;
    store_previous_raw(action);

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);
    if (pending_request_ == "quad") {
        oss << "准备趴下 · 刹停 " << std::setprecision(3) << brake_speed_ << "/"
            << std::setprecision(2) << g.settle_speed << " m/s · 稳定 "
            << brake_stable_elapsed_ << "/" << std::setprecision(1) << g.settle_stable_s << " s";
    } else if (pending_request_ == "biped") {
        if (crawl_align_phase_ == "step") {
            oss << "起立前收齐双脚 · 髋差 " << std::setprecision(1) << crawl_align_hip_deg_
                << "° 侧倾 " << crawl_align_lat_deg_ << "°";
        } else {
            oss << "起立前停稳 · 稳定 " << std::setprecision(2) << crawl_align_stable_elapsed_
                << "/" << g.crawl_align_settle_s << " s";
        }
    } else {
        oss << (moving ? "transition" : "steady") << " p_state=" << p << " -> p_target=" << slew_target_;
        if (!brake_notice_.empty()) oss << " · " << brake_notice_;
        if (!dir.empty()) oss << " dir=" << dir;
    }
    last_note_ = oss.str();
    return {action, zero_twist};
}

std::pair<std::array<float, kNumJoints>, bool> PolicyStack::step_orchestrator(
    const RobotState& st, const std::array<float, 3>& cmd_b) {
    const double dt = bundle_->step_dt;
    last_q_meas_ = st.joint_pos;
    has_last_q_meas_ = true;
    last_proj_g_ = st.projected_gravity_b();

    if (override_mode_ == "shutdown") {
        ext_last_applied_ = st.joint_pos;
        has_ext_last_applied_ = true;
        store_previous_raw(st.joint_pos);
        return {st.joint_pos, true};
    }

    if (pending_shutdown_) {
        std::array<float, 3> z{0.0f, 0.0f, 0.0f};
        auto [action, _zt] = step_base_gated(st, z);
        action = apply_ext_blend(action);
        ext_last_applied_ = action;
        has_ext_last_applied_ = true;
        if (direction_.empty() && pending_request_.empty() && active_mode() == "crawl") {
            shutdown_settle_s_ += dt;
            if (shutdown_settle_s_ >= 0.30) {
                pending_shutdown_ = false;
                shutdown_settle_s_ = 0.0;
                dist_power_.skill_idx = 1;
                dist_power_.step = 0;
                dist_power_.last_abs_target = action;
                override_mode_ = "getdown";
                active_skill_ = kPowerSkills[1];
                has_active_skill_ = true;
                begin_ext_blend(15);
                event_note_ = "已切至四足，开始缓慢趴下关机 (power:getdown)";
            }
        } else {
            shutdown_settle_s_ = 0.0;
        }
        return {action, true};
    }

    if (override_mode_ == "motion_biped" || override_mode_ == "motion_crawl") {
        float max_cmd = std::max({std::abs(cmd_b[0]), std::abs(cmd_b[1]), std::abs(cmd_b[2])});
        if (max_cmd > 0.02f) {
            exit_override_to_base(12, "收到速度指令，立即切回稳态行走");
            auto [action, zt] = step_base_gated(st, cmd_b);
            action = apply_ext_blend(action);
            ext_last_applied_ = action;
            has_ext_last_applied_ = true;
            store_previous_raw(action);
            return {action, zt};
        }
        bool is_bi = (override_mode_ == "motion_biped");
        const auto& meta = is_bi ? *bundle_->motion_biped : *bundle_->motion_crawl;
        auto& ds = is_bi ? dist_biped_ : dist_crawl_;
        auto raw_target = run_distilled_step(meta, ds, st);
        auto action = apply_ext_blend(raw_target);
        ext_last_applied_ = action;
        has_ext_last_applied_ = true;
        store_previous_raw(action);
        const auto& sk = skills_for_group(meta.group)[ds.skill_idx];
        if (ds.step >= sk.clip_steps) {
            exit_override_to_base(15, "表演完成: " + sk.code + " " + sk.label_zh, is_bi ? "biped" : "crawl");
        }
        return {action, true};
    }

    if (override_mode_ == "getdown") {
        auto raw_target = run_distilled_step(*bundle_->getup_getdown, dist_power_, st);
        auto action = apply_ext_blend(raw_target);
        ext_last_applied_ = action;
        has_ext_last_applied_ = true;
        store_previous_raw(action);
        if (dist_power_.step >= kPowerSkills[1].clip_steps) {
            override_mode_ = "shutdown";
            has_active_skill_ = false;
            event_note_ = "已关机趴卧（Kp=0 柔和阻尼待机，按 B 键可开机起身）";
        }
        return {action, true};
    }

    if (override_mode_ == "startup_getup") {
        auto raw_target = run_distilled_step(*bundle_->getup_getdown, dist_power_, st);
        auto action = apply_ext_blend(raw_target);
        ext_last_applied_ = action;
        has_ext_last_applied_ = true;
        store_previous_raw(action);
        if (dist_power_.step >= kPowerSkills[0].clip_steps) {
            exit_override_to_base(15, "开机完成，已进入四足稳态 (CRAWL)", "crawl");
        }
        return {action, true};
    }

    if (override_mode_ == "recovery") {
        auto raw_target = run_smooth_step(*bundle_->recovery, smooth_recovery_, st, dt);
        auto action = apply_ext_blend(raw_target);
        ext_last_applied_ = action;
        has_ext_last_applied_ = true;
        store_previous_raw(action);
        if (smooth_recovery_.elapsed_s + 1e-9 >= bundle_->recovery->duration_s) {
            override_mode_ = "prone_settle";
            prone_settle_s_ = 0.0;
            prone_hold_target_ = action;
            has_prone_hold_target_ = true;
            event_note_ = "已翻正趴卧，稳定后开始起身 (getup)";
        }
        return {action, true};
    }

    if (override_mode_ == "prone_settle") {
        auto action = has_prone_hold_target_ ? prone_hold_target_ : st.joint_pos;
        prone_settle_s_ += dt;
        ext_last_applied_ = action;
        has_ext_last_applied_ = true;
        store_previous_raw(action);
        if (prone_settle_s_ >= 0.40) {
            smooth_getup_.filtered = action;
            smooth_getup_.last_raw.fill(0.0f);
            smooth_getup_.elapsed_s = 0.0;
            override_mode_ = "getup";
            begin_ext_blend(15);
            event_note_ = "执行趴卧起身至四足 (getup)";
        }
        return {action, true};
    }

    if (override_mode_ == "getup") {
        auto raw_target = run_smooth_step(*bundle_->getup, smooth_getup_, st, dt);
        auto action = apply_ext_blend(raw_target);
        ext_last_applied_ = action;
        has_ext_last_applied_ = true;
        store_previous_raw(action);
        if (smooth_getup_.elapsed_s + 1e-9 >= bundle_->getup->duration_s) {
            exit_override_to_base(15, "倒地恢复完成，已进入四足稳态 (CRAWL)", "crawl");
        }
        return {action, true};
    }

    auto [action, zt] = step_base_gated(st, cmd_b);
    action = apply_ext_blend(action);
    ext_last_applied_ = action;
    has_ext_last_applied_ = true;
    store_previous_raw(action);
    return {action, zt};
}

// ---------------------------------------------------------------------------
// Defense #1: SafetyPolicy wrapper
// ---------------------------------------------------------------------------
void PolicyStack::mon_trip(const std::string& reason, const std::string& key) {
    if (!mon_latched_) {
        mon_latched_ = true;
        mon_reason_ = reason;
        mon_rule_key_ = key;
    }
}

void PolicyStack::mon_check(const std::string& key, double val, bool enabled) {
    mon_values_[key] = val;
    auto it = rules_.find(key);
    if (it == rules_.end()) return;
    const auto& rule = it->second;
    if (!std::isfinite(val)) {
        if (enabled && rule.enabled) {
            mon_trip(rule.label + " 出现 NaN/Inf", key);
        }
        return;
    }
    mon_peaks_[key] = std::max(mon_peaks_[key], val);
    if (!enabled || !rule.enabled) {
        mon_elapsed_[key] = 0.0;
        return;
    }
    if (val >= rule.hard) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2) << rule.label << " " << val << rule.unit << " ≥ 严重阈值 " << rule.hard;
        mon_trip(oss.str(), key);
        return;
    }
    if (val >= rule.trip) {
        mon_elapsed_[key] += bundle_->step_dt;
        if (mon_elapsed_[key] + 1e-9 >= rule.duration) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(2) << rule.label << " " << val << rule.unit
                << " 连续 " << mon_elapsed_[key] << "s ≥ " << rule.trip;
            mon_trip(oss.str(), key);
            return;
        }
    } else {
        mon_elapsed_[key] = 0.0;
    }
}

void PolicyStack::select_attitude_rule() {
    const auto& desired = (safety_mode_ == "biped") ? biped_attitude_rule_ : default_attitude_rule_;
    auto& cur = rules_["attitude"];
    if (cur.warning != desired.warning || cur.trip != desired.trip ||
        cur.hard != desired.hard || cur.duration != desired.duration || cur.enabled != desired.enabled) {
        mon_elapsed_["attitude"] = 0.0;
        cur = desired;
    }
}

PolicyStepOutput PolicyStack::step(
    const HardwareSnapshot& snap,
    const std::array<float, 3>& cmd_vel,
    int step_index,
    const std::string& servo_mode,
    bool mask_unmounted_tail,
    const std::vector<int>& servo_policy_indices,
    const std::vector<int>& unmounted_tail_indices) {
    int64_t t0_ns = monotonic_now_ns();
    PolicyStepOutput out{};

    // 1. ObsAdapter (HardwareSnapshot -> RobotState)
    auto active_default = neutral_reference_pose();
    RobotState rstate{};
    rstate.joint_pos = snap.q_policy;
    rstate.joint_vel = snap.dq_policy;
    rstate.joint_torque = snap.tau_policy;
    rstate.joint_limits = bundle_->jnt_limits_policy;
    rstate.step_index = step_index;
    rstate.sim_time = snap.sim_time_s;

    if (servo_mode == "hold_zero") {
        rstate.neutral_joint_indices = servo_policy_indices;
    } else if (mask_unmounted_tail) {
        rstate.neutral_joint_indices = unmounted_tail_indices;
    }
    if (!rstate.neutral_joint_indices.empty()) {
        for (int idx : rstate.neutral_joint_indices) {
            rstate.joint_pos[idx] = active_default[idx];
            rstate.joint_vel[idx] = 0.0f;
            rstate.joint_torque[idx] = 0.0f;
            if (has_safety_prev_) {
                safety_prev_[idx] = active_default[idx];
            }
        }
    }

    Quatd imu_q = quat_normalize(snap.imu.quat_wxyz);
    rstate.imu_quat_w = imu_q;
    rstate.root_quat_w = imu_q;
    rstate.imu_ang_vel_b = snap.imu.gyro_rad_s;
    rstate.imu_acc_b = snap.imu.acc_m_s2;
    rstate.root_ang_vel_w = quat_apply(imu_q, snap.imu.gyro_rad_s);
    rstate.root_pos_w = snap.has_base_pos ? snap.base_pos_w : Vec3d{0.0, 0.0, 0.225};

    // 2. SafetyPolicy pre-checks
    safety_mode_ = active_mode();
    select_attitude_rule();

    Vec3d g = rstate.projected_gravity_b();
    Vec3d ref_g = reference_gravity();
    bool quat_ok = true;
    for (double v : snap.imu.quat_wxyz) if (!std::isfinite(v)) quat_ok = false;
    if (quat_ok && std::abs(quat_norm(snap.imu.quat_wxyz) - 1.0) >= bundle_->imu_quat_norm_tol) quat_ok = false;
    bool finite_ok = true;
    for (int i = 0; i < kNumJoints; ++i) {
        if (!std::isfinite(rstate.joint_pos[i]) || !std::isfinite(rstate.joint_vel[i]) || !std::isfinite(rstate.joint_torque[i])) {
            finite_ok = false;
            break;
        }
    }
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(g[i]) || !std::isfinite(ref_g[i]) || !std::isfinite(rstate.imu_ang_vel_b[i])) finite_ok = false;
    }
    if (!quat_ok || !finite_ok) {
        stages_["health"] = "trip";
        if (safety_enabled_) mon_trip("IMU / 电机反馈含 NaN 或四元数异常", "health");
    } else {
        stages_["health"] = "pass";
    }

    double denom = std::max(vec3_norm(g) * vec3_norm(ref_g), 1e-8);
    double dot = std::clamp((g[0] * ref_g[0] + g[1] * ref_g[1] + g[2] * ref_g[2]) / denom, -1.0, 1.0);
    double att_deg = rad2deg(std::acos(dot));
    double gyro_val = vec3_norm(rstate.imu_ang_vel_b);

    double max_speed = 0.0, max_effort = 0.0, max_jlim = 0.0, max_track = 0.0;
    int w_speed = 0, w_jlim = 0, w_track = 0;
    for (int i = 0; i < kNumJoints; ++i) {
        double sp = std::abs(static_cast<double>(rstate.joint_vel[i]));
        if (sp > max_speed) { max_speed = sp; w_speed = i; }
        double ef = std::abs(static_cast<double>(rstate.joint_torque[i])) / std::max(static_cast<double>(bundle_->effort_limits_policy[i]), 1e-3);
        if (ef > max_effort) max_effort = ef;
        double jl = std::max({static_cast<double>(rstate.joint_limits[i][0] - rstate.joint_pos[i]),
                              static_cast<double>(rstate.joint_pos[i] - rstate.joint_limits[i][1]), 0.0});
        if (jl > max_jlim) { max_jlim = jl; w_jlim = i; }
        double tr = has_safety_prev_ ? std::abs(static_cast<double>(rstate.joint_pos[i] - safety_prev_[i])) : 0.0;
        if (tr > max_track) { max_track = tr; w_track = i; }
    }
    worst_joint_["speed"] = bundle_->joint_names[w_speed];
    worst_joint_["joint_limit"] = bundle_->joint_names[w_jlim];
    worst_joint_["tracking"] = bundle_->joint_names[w_track];

    mon_steps_ += 1;
    bool sup = suppress_attitude_trip();
    bool en_main = safety_enabled_ && !mon_latched_ && !sup;
    mon_check("attitude", att_deg, en_main);
    mon_check("gyro", gyro_val, en_main);
    mon_check("speed", max_speed, en_main);
    mon_check("effort", max_effort, en_main);
    mon_check("tracking", max_track, en_main);
    mon_check("joint_limit", max_jlim, safety_enabled_ && !mon_latched_);

    auto update_stage = [&](const std::string& st_name, const std::vector<std::string>& keys) {
        bool any_trip = false, any_warn = false;
        for (const auto& k : keys) {
            double v = mon_values_[k];
            const auto& r = rules_[k];
            if (!std::isfinite(v) || v >= r.trip) any_trip = true;
            else if (v >= r.warning) any_warn = true;
        }
        stages_[st_name] = any_trip ? "trip" : (any_warn ? "warning" : "pass");
    };
    update_stage("imu", {"attitude", "gyro"});
    update_stage("motor", {"speed", "tracking", "effort", "joint_limit"});

    if (mon_latched_) {
        stages_["output"] = "trip";
        out.target_q = rstate.joint_pos;
        out.kp_scale = 0.0f;
        out.kd_scale = static_cast<float>(bundle_->protection_damping_scale);
        out.zero_twist = true;
        out.infer_us = static_cast<double>(monotonic_now_ns() - t0_ns) * 1e-3;
        return out;
    }

    // 3. Policy Inference (GatedController / ExtendedPolicyOrchestrator)
    auto [target, zero_twist] = step_orchestrator(rstate, cmd_vel);

    if (is_shutdown_damped()) {
        stages_["output"] = "pass";
        safety_prev_ = rstate.joint_pos;
        has_safety_prev_ = true;
        out.target_q = rstate.joint_pos;
        out.kp_scale = 0.0f;
        out.kd_scale = 1.0f;
        out.zero_twist = true;
        out.infer_us = static_cast<double>(monotonic_now_ns() - t0_ns) * 1e-3;
        return out;
    }

    bool out_finite = true;
    for (float v : target) if (!std::isfinite(v)) { out_finite = false; break; }
    if (!out_finite) {
        mon_trip("策略输出含 NaN/Inf", "output");
        stages_["output"] = "trip";
        out.target_q = rstate.joint_pos;
        out.kp_scale = 0.0f;
        out.kd_scale = static_cast<float>(bundle_->protection_damping_scale);
        out.zero_twist = true;
        out.infer_us = static_cast<double>(monotonic_now_ns() - t0_ns) * 1e-3;
        return out;
    }

    if (head_yaw_lock_ && head_yaw_idx_ >= 0) {
        target[head_yaw_idx_] = 0.0f;
        ext_last_applied_ = target;
        store_previous_raw(target);
    }

    double max_clip = 0.0;
    for (int i = 0; i < kNumJoints; ++i) {
        double ce = std::max({static_cast<double>(rstate.joint_limits[i][0] - target[i]),
                              static_cast<double>(target[i] - rstate.joint_limits[i][1]), 0.0});
        if (ce > max_clip) max_clip = ce;
    }
    mon_check("target_clip", max_clip, safety_enabled_ && !mon_latched_);
    stages_["output"] = "pass";
    safety_prev_ = target;
    has_safety_prev_ = true;

    // Post-step neutral masking (matches DeployRuntime._step_policy)
    if (!rstate.neutral_joint_indices.empty()) {
        auto post_default = neutral_reference_pose();
        for (int idx : rstate.neutral_joint_indices) {
            target[idx] = post_default[idx];
            safety_prev_[idx] = post_default[idx];
        }
        store_previous_raw(target);
    }

    out.target_q = target;
    out.kp_scale = 1.0f;
    out.kd_scale = 1.0f;
    out.zero_twist = zero_twist;
    out.infer_us = static_cast<double>(monotonic_now_ns() - t0_ns) * 1e-3;
    return out;
}

SafetyMonitorSnapshot PolicyStack::safety_snapshot() const {
    SafetyMonitorSnapshot s;
    s.enabled = safety_enabled_;
    s.latched = mon_latched_;
    s.reason = mon_reason_;
    s.rule_key = mon_rule_key_;
    s.stages = stages_;
    static const std::vector<std::string> kOrder = {
        "attitude", "gyro", "speed", "tracking", "effort", "joint_limit", "target_clip"
    };
    for (const auto& k : kOrder) {
        auto it = rules_.find(k);
        if (it == rules_.end()) continue;
        SafetyMonitorSnapshot::Row r;
        r.key = k;
        r.label = it->second.label;
        r.unit = it->second.unit;
        auto vit = mon_values_.find(k);
        if (vit != mon_values_.end() && std::isfinite(vit->second)) {
            r.has_value = true;
            r.value = vit->second;
        }
        r.warning = it->second.warning;
        r.enabled = it->second.enabled;
        r.trip = it->second.trip;
        r.hard = it->second.hard;
        r.duration = it->second.duration;
        auto eit = mon_elapsed_.find(k);
        r.elapsed = (eit != mon_elapsed_.end()) ? eit->second : 0.0;
        auto jit = worst_joint_.find(k);
        if (jit != worst_joint_.end()) r.joint = jit->second;
        s.rows.push_back(std::move(r));
    }
    return s;
}

ExtendedStatusSnapshot PolicyStack::extended_status() const {
    ExtendedStatusSnapshot e;
    e.available_models = {
        {"motion_biped", has_extended("motion_biped")},
        {"motion_crawl", has_extended("motion_crawl")},
        {"getup_getdown", has_extended("getup_getdown")},
        {"getup", has_extended("getup")},
        {"recovery", has_extended("recovery")},
    };
    for (const auto& kv : e.available_models) {
        if (kv.second) e.has_extended_models = true;
    }
    e.override_mode = override_mode_;
    e.active_mode = active_mode();
    e.is_motion_active = (override_mode_ == "motion_biped" || override_mode_ == "motion_crawl");
    e.is_power_or_recovery_busy = is_power_or_recovery_busy();
    e.is_shutdown_damped = is_shutdown_damped();
    e.suppress_attitude_trip = suppress_attitude_trip();
    e.has_active_skill = has_active_skill_;
    e.active_skill = active_skill_;
    if (override_mode_ == "motion_biped") {
        e.progress = std::clamp(static_cast<double>(dist_biped_.step) / std::max(kBipedSkills[dist_biped_.skill_idx].clip_steps - 1, 1), 0.0, 1.0);
    } else if (override_mode_ == "motion_crawl") {
        e.progress = std::clamp(static_cast<double>(dist_crawl_.step) / std::max(kCrawlSkills[dist_crawl_.skill_idx].clip_steps - 1, 1), 0.0, 1.0);
    } else if (override_mode_ == "getdown" || override_mode_ == "startup_getup") {
        e.progress = std::clamp(static_cast<double>(dist_power_.step) / std::max(kPowerSkills[dist_power_.skill_idx].clip_steps - 1, 1), 0.0, 1.0);
    } else if (override_mode_ == "getup" && bundle_->getup) {
        e.progress = std::clamp(smooth_getup_.elapsed_s / std::max(bundle_->getup->duration_s, 1e-6), 0.0, 1.0);
    } else if (override_mode_ == "recovery" && bundle_->recovery) {
        e.progress = std::clamp(smooth_recovery_.elapsed_s / std::max(bundle_->recovery->duration_s, 1e-6), 0.0, 1.0);
    } else if (override_mode_ == "prone_settle") {
        e.progress = std::clamp(prone_settle_s_ / 0.40, 0.0, 1.0);
    }
    e.note = status_line();
    return e;
}

}  // namespace pikachu_rt
