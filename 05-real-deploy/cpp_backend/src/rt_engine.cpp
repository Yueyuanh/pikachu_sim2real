#include "pikachu_rt/rt_engine.hpp"
#include "pikachu_rt/math_utils.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <pthread.h>
#include <sched.h>
#include <sstream>
#include <stdexcept>

namespace pikachu_rt {

using json = nlohmann::json;

namespace {

inline double round_n(double v, int digits) {
    if (!std::isfinite(v)) return 0.0;
    double p = std::pow(10.0, digits);
    return std::round(v * p) / p;
}

void try_set_realtime_thread() {
    struct sched_param sp {};
    sp.sched_priority = 60;
    // Best-effort SCHED_FIFO; silently ignored if lacking CAP_SYS_NICE
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
}

}  // namespace

DeployModeCaps RtDeployEngine::deploy_mode_caps(const std::string& mode) {
    DeployModeCaps c;
    c.key = mode;
    if (mode == "crawl-only") {
        c = {mode, true, false, false, false, false, false, false, false};
    } else if (mode == "biped-crawl") {
        c = {mode, true, true, false, false, false, false, false, false};
    } else if (mode == "allow-transition") {
        c = {mode, true, true, true, true, false, false, false, false};
    } else if (mode == "allow-power") {
        c = {mode, true, true, true, true, true, false, false, false};
    } else if (mode == "allow-motions") {
        c = {mode, true, true, true, true, true, true, true, false};
    } else if (mode == "allow-recovery" || mode == "full") {
        c = {mode, true, true, true, true, true, true, true, true};
    } else if (mode == "biped-only") {
        c = {mode, false, true, false, false, false, false, false, false};
    } else if (mode == "allow-down") {
        c = {mode, true, true, true, false, false, false, false, false};
    } else if (mode == "allow-up") {
        c = {mode, true, true, false, true, false, false, false, false};
    } else {
        throw std::invalid_argument("Unsupported deploy_mode: " + mode);
    }
    return c;
}

RtDeployEngine::RtDeployEngine(
    const EngineConfig& cfg,
    std::shared_ptr<BundleDataCpp> bundle,
    SimTransportBridge sim_bridge)
    : cfg_(cfg),
      bundle_(std::move(bundle)),
      sim_bridge_(std::move(sim_bridge)),
      is_real_(cfg.target == "real"),
      policy_(bundle_),
      fsm_(cfg.joints_policy_order, cfg.safety),
      arbiter_(cfg.joints_policy_order, cfg.safety) {
    if (cfg_.torque_scale != 1.0) {
        throw std::invalid_argument("策略缩放必须为 1.0");
    }
    policy_.set_head_yaw_lock(cfg_.servo_mode == "hold_zero");

    double pol_dt = 1.0 / std::max(1.0, cfg_.policy_freq_hz);
    double ll_dt = 1.0 / std::max(1.0, cfg_.low_level_freq_hz);
    policy_decimation_ = std::max(1, static_cast<int>(std::llround(pol_dt / std::max(ll_dt, 1e-6))));

    for (const auto& j : cfg_.joints_policy_order) {
        if (j.is_dm_motor) {
            dm_policy_indices_.push_back(j.policy_idx);
        } else if (j.is_servo) {
            servo_policy_indices_.push_back(j.policy_idx);
            if (j.name == "tail_pitch" || j.name == "tail_yaw") {
                unmounted_tail_indices_.push_back(j.policy_idx);
            }
        }
        policy_target_q_[j.policy_idx] = static_cast<float>(j.default_pos_biped);
        last_q_target_sent_[j.policy_idx] = static_cast<float>(j.default_pos_biped);
        last_command_[j.policy_idx] = {0.0f, 0.0f, 0.0f, 0.0f};
    }

    if (is_real_) {
        dm_can_ = std::make_unique<DmCanTransport>(cfg_.joints_policy_order, cfg_.buses, cfg_.safety);
        imu_ = std::make_unique<HipnucImuDriver>(cfg_.imu_cfg, true);
        std::vector<JointSpec> sv_joints;
        for (const auto& j : cfg_.joints_real_order) {
            if (j.is_servo) sv_joints.push_back(j);
        }
        servo_ = std::make_unique<DspowerServoDriver>(sv_joints, cfg_.servo_bus_cfg, cfg_.safety);
    }

    if (cfg_.enable_gamepad) {
        DriveMappingCpp gm = cfg_.gamepad_mapping;
        gm.fraction = 1.0;
        gm.turn_fraction = 1.0;
        gm.filter_alpha = 1.0;
        gm.ramp_seconds = cfg_.vel_biped.ramp_seconds;
        gamepad_ = std::make_unique<LinuxGamepadDriver>(gm);
    }

    watchdog_ = std::make_unique<MultiChannelWatchdog>(
        cfg_.safety,
        [this](const std::string& reason) { this->handle_watchdog_estop(reason); },
        [this](const std::string& reason) { this->handle_watchdog_damping(reason); },
        [this]() {
            std::lock_guard<std::recursive_mutex> lk(state_mtx_);
            return deploy_state_is_armed(fsm_.state()) || motors_may_be_enabled_.load(std::memory_order_acquire);
        },
        [this]() {
            std::lock_guard<std::recursive_mutex> lk(state_mtx_);
            return fsm_.state() == DeployState::RL_POLICY;
        },
        [this]() { return arming_started_s_.load(std::memory_order_acquire); });
}

RtDeployEngine::~RtDeployEngine() { stop(); }

void RtDeployEngine::push_log(const std::string& level, const std::string& source, const std::string& msg) {
    std::lock_guard<std::mutex> lk(log_mtx_);
    if (log_queue_.size() >= kMaxLogQueue) log_queue_.pop_front();
    log_queue_.push_back({level, source, msg});
}

void RtDeployEngine::push_bb_frame(const BlackboxFrame& fr) {
    std::lock_guard<std::mutex> lk(bb_mtx_);
    if (bb_queue_.size() >= kMaxBbQueue) bb_queue_.pop_front();
    bb_queue_.push_back(fr);
}

HardwareSnapshot RtDeployEngine::collect_real_snapshot() {
    HardwareSnapshot snap{};
    double now = monotonic_now_s();
    snap.timestamp_s = now;
    snap.sim_time_s = now;
    snap.source = "real_hardware";
    if (dm_can_) dm_can_->collect_dm_feedback(snap);
    if (servo_) servo_->collect_servo_feedback(snap);
    if (imu_) snap.imu = imu_->get_latest();
    return snap;
}

HardwareSnapshot RtDeployEngine::read_transport_snapshot() {
    if (is_real_) {
        if (dm_can_) dm_can_->refresh_all();
        return collect_real_snapshot();
    }
    if (sim_bridge_.read_snapshot) {
        return sim_bridge_.read_snapshot();
    }
    throw std::runtime_error("SimTransportBridge read_snapshot 未绑定");
}

HardwareSnapshot RtDeployEngine::open() {
    if (!is_open_.load(std::memory_order_acquire)) {
        if (is_real_) {
            dm_can_->open();
            imu_->start();
            servo_->open();
            dm_can_->release_inhibit();
            servo_->set_tx_inhibit(false);
        }
        is_open_.store(true, std::memory_order_release);
    }
    HardwareSnapshot snap = read_transport_snapshot();
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    latest_snap_ = snap;
    has_latest_snap_ = true;
    last_q_target_sent_ = snap.q_policy;
    return snap;
}

void RtDeployEngine::start_loops() {
    if (started_.load(std::memory_order_acquire)) return;
    open();
    stop_flag_.store(false, std::memory_order_release);
    started_.store(true, std::memory_order_release);

    double now = monotonic_now_s();
    watchdog_->kick_control(now);
    watchdog_->kick_policy(now);
    watchdog_->start();

    policy_tick_counter_ = 0;
    pol_hz_ticks_ = 0;
    pol_hz_win_t_ = now;
    ctrl_hz_ticks_ = 0;
    ctrl_hz_win_t_ = now;

    control_thread_ = std::thread(&RtDeployEngine::control_loop_thread, this);
}

void RtDeployEngine::stop() {
    stop_flag_.store(true, std::memory_order_release);
    if (is_open_.load(std::memory_order_acquire)) {
        try {
            emergency_stop("运行目标断开");
        } catch (...) {
        }
    }
    if (control_thread_.joinable()) {
        control_thread_.join();
    }
    started_.store(false, std::memory_order_release);
    if (watchdog_) watchdog_->stop();
    if (gamepad_) gamepad_->close();
    if (is_real_) {
        if (servo_) servo_->close();
        if (imu_) imu_->stop();
        if (dm_can_) dm_can_->close();
    }
    is_open_.store(false, std::memory_order_release);
}

void RtDeployEngine::operator_heartbeat() {
    operator_ts_s_.store(monotonic_now_s(), std::memory_order_release);
}

void RtDeployEngine::set_blackbox_healthy(bool healthy) {
    blackbox_healthy_.store(healthy, std::memory_order_release);
}

void RtDeployEngine::handle_watchdog_estop(const std::string& reason) {
    emergency_stop(reason);
}

void RtDeployEngine::handle_watchdog_damping(const std::string& reason) {
    if (bypass_policy_guard_) {
        double now = monotonic_now_s();
        if (now - last_soft_bypass_log_ts_ >= 1.0) {
            last_soft_bypass_log_ts_ = now;
            push_log("WARN", "watchdog", "已忽略策略风控软保护: " + reason);
        }
        return;
    }
    push_log("WARN", "watchdog", "soft_trip -> DAMPING_LATCHED: " + reason);
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    fsm_.trigger_damping_latched(reason, monotonic_now_s());
}

double RtDeployEngine::emergency_stop(const std::string& reason) {
    double t0 = monotonic_now_s();
    {
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        stop_count_.fetch_add(1, std::memory_order_acq_rel);
        stop_in_progress_.fetch_add(1, std::memory_order_acq_rel);
        fsm_.trigger_estop(reason, t0);
        manual_cmd_vel_ = {0.0f, 0.0f, 0.0f};
        active_cmd_vel_ = {0.0f, 0.0f, 0.0f};
        gp_a_armed_ = false;
        gp_a_pressed_at_ = -1.0;
        gp_y_armed_ = false;
        gp_y_pressed_at_ = -1.0;
    }
    push_log("ERROR", "estop", reason);

    std::string dis_err;
    try {
        if (is_real_) {
            if (servo_) servo_->set_tx_inhibit(true);
            // Run CAN disable and servo disable in parallel so servo ACK never delays CAN 0xFD
            std::string can_err, sv_err;
            std::thread t_can([&]() {
                try { if (dm_can_) dm_can_->emergency_disable_all(3); }
                catch (const std::exception& e) { can_err = e.what(); }
            });
            std::thread t_sv([&]() {
                try { if (servo_) servo_->force_servos_off(); }
                catch (const std::exception& e) { sv_err = e.what(); }
            });
            t_can.join();
            t_sv.join();
            if (!can_err.empty() || !sv_err.empty()) {
                dis_err = can_err + ((!can_err.empty() && !sv_err.empty()) ? " / " : "") + sv_err;
            }
        } else if (sim_bridge_.disable_all) {
            auto s = sim_bridge_.disable_all(3);
            std::lock_guard<std::recursive_mutex> lk(state_mtx_);
            latest_snap_ = s;
            has_latest_snap_ = true;
        }
        if (!dis_err.empty()) {
            throw std::runtime_error(dis_err);
        }
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        disable_error_.clear();
        motors_may_be_enabled_.store(false, std::memory_order_release);
    } catch (const std::exception& e) {
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        disable_error_ = std::string("失能未确认，请立即使用物理急停！") + e.what();
        last_error_ = disable_error_;
        push_log("ERROR", "estop", disable_error_);
    }
    stop_in_progress_.fetch_sub(1, std::memory_order_acq_rel);

    double lat_ms = (monotonic_now_s() - t0) * 1000.0;
    {
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        if (disable_error_.empty()) {
            has_estop_latency_ = true;
            last_estop_latency_ms_ = lat_ms;
        } else {
            has_estop_latency_ = false;
        }
    }
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2) << "disable finished in " << lat_ms << " ms";
    push_log("INFO", "estop", oss.str());
    return lat_ms;
}

void RtDeployEngine::clear_estop() {
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    if (fsm_.state() != DeployState::E_STOP || stop_in_progress_.load() > 0 ||
        !disable_error_.empty() || arming_started_s_.load() > 0.0) {
        throw std::runtime_error(disable_error_.empty() ? "仅在急停完成后可解除锁存" : disable_error_);
    }
    if (is_real_) {
        validate_feedback(latest_snap_, true);
        if (dm_can_) dm_can_->release_inhibit();
        if (servo_) servo_->set_tx_inhibit(false);
    }
    fsm_.clear_estop_to_idle(monotonic_now_s());
    arbiter_.clear_trip();
    arbiter_.reset_history();
    {
        std::lock_guard<std::mutex> plk(policy_mtx_);
        policy_.release_latch_for_recovery();
    }
    watchdog_->reset_latches();
    last_error_.clear();
}

void RtDeployEngine::validate_feedback(const HardwareSnapshot& snap, bool require_disabled) const {
    const auto& saf = cfg_.safety;
    double elapsed = (monotonic_now_s() - snap.timestamp_s) * 1000.0;
    if (elapsed < 0.0 || elapsed > saf.can_timeout_ms ||
        snap.dm_online_count != static_cast<int>(dm_policy_indices_.size()) ||
        (snap.dm_max_age_ms + elapsed) > saf.can_timeout_ms) {
        throw std::runtime_error("电机反馈缺失或过期 (online=" + std::to_string(snap.dm_online_count) + "/" +
                                 std::to_string(dm_policy_indices_.size()) + ")");
    }
    for (const auto& j : cfg_.joints_policy_order) {
        if (!j.is_dm_motor) continue;
        const auto& ms = snap.dm_by_policy[j.policy_idx];
        if (!ms.online || ms.age_ms < 0.0 || ms.age_ms > saf.can_timeout_ms) {
            throw std::runtime_error(j.name + ": 离线或过期");
        }
        if (ms.err >= saf.hw_error_estop_threshold) {
            throw std::runtime_error(j.name + ": 硬件故障码 ERR=" + std::to_string(ms.err));
        }
        if (ms.t_mos >= saf.max_mos_temp_c || ms.t_rotor >= saf.max_rotor_temp_c) {
            throw std::runtime_error(j.name + ": 电机过温");
        }
        if (require_disabled && (ms.enabled || !motor_state_matches(ms.err, j.tx_id, false))) {
            throw std::runtime_error("电机尚未全部确认失能: " + j.name);
        }
    }
    const auto& imu = snap.imu;
    double qn = quat_norm(imu.quat_wxyz);
    bool finite_ok = std::isfinite(qn);
    for (float v : snap.q_policy) if (!std::isfinite(v)) finite_ok = false;
    for (float v : snap.dq_policy) if (!std::isfinite(v)) finite_ok = false;
    if (!imu.online || (imu.age_ms + elapsed) > saf.imu_timeout_ms ||
        std::abs(qn - 1.0) > saf.imu_quat_norm_tol || !finite_ok) {
        throw std::runtime_error("IMU 或关节数据无效、过期");
    }
    if (!bypass_policy_guard_ && !policy_.suppress_attitude_trip()) {
        double tilt_lim = (cfg_.deploy_mode == "biped-only") ? saf.max_tilt_deg : std::max(saf.max_tilt_deg, 125.0);
        double upright = 1.0 - 2.0 * (imu.quat_wxyz[1] * imu.quat_wxyz[1] + imu.quat_wxyz[2] * imu.quat_wxyz[2]);
        if (upright < std::cos(deg2rad(tilt_lim))) {
            throw std::runtime_error("机身倾角超限");
        }
    }
}

bool RtDeployEngine::deadman_held(bool allow_rt) const {
    const auto& gp = last_gp_snap_;
    bool link_ok = (!is_real_) || gp_link_ok_;
    return link_ok && gp.connected && gp.buttons.size() > 9 &&
           gp.buttons[7] && !gp.buttons[8] && (allow_rt || !gp.buttons[9]);
}

void RtDeployEngine::check_generation(int gen) const {
    if (gen != stop_count_.load(std::memory_order_acquire) ||
        stop_flag_.load(std::memory_order_acquire) ||
        fsm_.state() == DeployState::DAMPING_LATCHED ||
        fsm_.state() == DeployState::E_STOP) {
        throw std::runtime_error("急停已取消本次动作");
    }
}

int RtDeployEngine::guard_motion(const std::string& action) {
    int gen = stop_count_.load(std::memory_order_acquire);
    if (fsm_.state() == DeployState::E_STOP || fsm_.state() == DeployState::DAMPING_LATCHED ||
        stop_flag_.load(std::memory_order_acquire)) {
        throw std::runtime_error("保护已锁存，请先排查原因并解除急停");
    }
    if (is_real_) {
        if (!started_.load(std::memory_order_acquire)) {
            throw std::runtime_error("实机运动前必须启动控制主环");
        }
        if (action == "damping" && fsm_.state() != DeployState::IDLE) {
            throw std::runtime_error("实机请从 IDLE 进入纯阻尼，退出当前动作请使用急停");
        }
        if (monotonic_now_s() - operator_ts_s_.load(std::memory_order_acquire) > 1.0) {
            throw std::runtime_error("现场页面心跳超时");
        }
        validate_feedback(latest_snap_, !deploy_state_is_armed(fsm_.state()));
        if (action == "rl_policy") {
            if (!deadman_held(false) || !blackbox_healthy_.load(std::memory_order_acquire)) {
                throw std::runtime_error("请先开启健康日志，确认手柄链路实测配置并按住 RB");
            }
            if (fsm_.stand_progress() < 1.0 || fsm_.pose_max_err_rad() > fsm_.pose_tol_rad()) {
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(2)
                    << "静态姿态尚未到位，最大误差 " << rad2deg(fsm_.pose_max_err_rad())
                    << "°，要求 ≤ " << rad2deg(fsm_.pose_tol_rad()) << "°";
                throw std::runtime_error(oss.str());
            }
        }
    }
    return gen;
}

void RtDeployEngine::enable_hw(int gen, const std::vector<std::string>& names, bool enable_servos) {
    if (!arming_mtx_.try_lock()) {
        throw std::runtime_error("已有使能请求进行中");
    }
    std::unique_lock<std::mutex> alk(arming_mtx_, std::adopt_lock);
    try {
        check_generation(gen);
        bool need_enable = !deploy_state_is_armed(fsm_.state()) || !names.empty() || fsm_.has_active_micro_step();
        if (need_enable) {
            arming_started_s_.store(monotonic_now_s(), std::memory_order_release);
            motors_may_be_enabled_.store(true, std::memory_order_release);
            if (is_real_) {
                dm_can_->enable_motors(names);
            } else if (sim_bridge_.enable_motors) {
                sim_bridge_.enable_motors(names);
            }
        }
        bool want_servo = enable_servos && (cfg_.servo_mode == "full") && names.empty();
        if (want_servo) {
            if (is_real_ && servo_) servo_->set_torque({}, true);
            else if (sim_bridge_.set_servo_torque) sim_bridge_.set_servo_torque(true);
        } else if (!is_real_ && sim_bridge_.set_servo_torque) {
            sim_bridge_.set_servo_torque(false);
        }
        check_generation(gen);
    } catch (...) {
        arming_started_s_.store(0.0, std::memory_order_release);
        emergency_stop("使能中断或反馈异常");
        throw;
    }
    arming_started_s_.store(0.0, std::memory_order_release);
}

void RtDeployEngine::enter_damping() {
    int gen = guard_motion("damping");
    auto snap = open();
    if (is_real_) {
        validate_feedback(snap, true);
    }
    enable_hw(gen, {}, false);
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    check_generation(gen);
    arbiter_.clear_trip();
    arbiter_.reset_history();
    watchdog_->reset_latches();
    fsm_.request_damping("进入纯阻尼安全港", monotonic_now_s());
    push_log("INFO", "fsm", "enter_damping");
}

RtDeployEngine::StandUpResult RtDeployEngine::enter_stand_up(
    const std::string& pose_name_in,
    double duration_s,
    bool auto_enter_rl,
    double pose_tol_deg,
    bool static_test,
    bool slow_pd_mode) {
    int gen = guard_motion(static_test ? "static_test" : "stand_up");
    std::string pose_name = pose_name_in;
    if (is_real_ && (pose_name == "crawl" || pose_name == "crawl_clamped" || pose_name == "crawl_raw" || pose_name == "prone")) {
        slow_pd_mode = true;
    }
    if (static_test && auto_enter_rl) {
        throw std::runtime_error("吊装静态测试禁止自动接管");
    }
    if (is_real_) {
        if (auto_enter_rl) throw std::runtime_error("实机禁止自动接管，请先缓慢进入静态姿态并确认后再手动切入 RL");
        if (static_test && pose_name != "biped") throw std::runtime_error("L3 吊装静态测试仅允许双足静态");
        if ((fsm_.state() != DeployState::DAMPING && fsm_.state() != DeployState::STAND_UP) || fsm_.has_active_micro_step()) {
            throw std::runtime_error("请先进入纯阻尼");
        }
        double base_dur = (slow_pd_mode && pose_name == "prone") ? 3.0
                          : (slow_pd_mode ? 6.0 : cfg_.safety.stand_up_transition_s);
        duration_s = std::max(base_dur, duration_s);
        pose_tol_deg = 5.0;
    } else if (slow_pd_mode) {
        duration_s = std::max((pose_name == "prone") ? 3.0 : 6.0, duration_s);
    }

    std::array<float, kNumJoints> target{};
    std::string sim_posture;
    if (pose_name == "biped") {
        for (const auto& j : cfg_.joints_policy_order) target[j.policy_idx] = static_cast<float>(j.default_pos_biped);
        sim_posture = "biped";
    } else if (pose_name == "crawl" || pose_name == "crawl_clamped" || pose_name == "crawl_raw") {
        for (const auto& j : cfg_.joints_policy_order) target[j.policy_idx] = static_cast<float>(j.default_pos_crawl);
        pose_name = "crawl";
        sim_posture = "crawl";
    } else if (pose_name == "prone") {
        for (const auto& j : cfg_.joints_policy_order) target[j.policy_idx] = static_cast<float>(j.default_pos_prone);
        sim_posture = "prone";
    } else {
        throw std::invalid_argument("Unknown pose_name: " + pose_name);
    }
    if (static_test) sim_posture += "_suspended";

    HardwareSnapshot snap{};
    if (!is_real_ && !slow_pd_mode &&
        (fsm_.state() == DeployState::IDLE || fsm_.state() == DeployState::ZERO_CHECK ||
         fsm_.state() == DeployState::E_STOP || fsm_.state() == DeployState::DAMPING_LATCHED ||
         fsm_.pose_name() != pose_name || static_test != sim_suspended_)) {
        snap = reset_simulation(sim_posture);
    } else if (slow_pd_mode && has_latest_snap_) {
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        snap = latest_snap_;
    } else {
        snap = open();
    }

    enable_hw(gen, {}, cfg_.servo_mode == "full");

    double eff_dur = 0.0;
    {
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        check_generation(gen);
        auto start_q = snap.q_policy;
        std::array<std::array<float, 2>, kNumJoints> gains{};
        bool continuing = slow_pd_mode && (fsm_.state() == DeployState::STAND_UP);
        if (slow_pd_mode) {
            start_q = continuing ? last_q_target_sent_ : latest_snap_.q_policy;
            for (int i = 0; i < kNumJoints; ++i) {
                gains[i] = {last_command_[i][0], last_command_[i][1]};
            }
            if (fsm_.state() == DeployState::DAMPING) {
                double sc = fsm_.has_rt_damping_scale() ? fsm_.rt_damping_scale() : 1.0;
                for (const auto& j : cfg_.joints_policy_order) {
                    gains[j.policy_idx] = {0.0f, static_cast<float>(j.damping_kd * sc)};
                }
            } else if (!continuing) {
                for (int i = 0; i < kNumJoints; ++i) gains[i] = {0.0f, 0.0f};
            }
        }
        arbiter_.clear_trip();
        if (!continuing) arbiter_.reset_history();
        watchdog_->reset_latches();
        fsm_.request_stand_up(
            start_q, target, pose_name, static_test, duration_s,
            (pose_name == "prone") ? 16.0 : 8.0,
            slow_pd_mode ? &gains : nullptr,
            auto_enter_rl, deg2rad(pose_tol_deg), monotonic_now_s());
        eff_dur = fsm_.stand_total_s();
    }
    push_log("INFO", "fsm", "enter_stand_up pose=" + pose_name);
    return {pose_name, round_n(eff_dur, 1), auto_enter_rl};
}

std::string RtDeployEngine::enter_rl_policy(bool require_static_pose, const std::string& posture_req) {
    int gen = guard_motion("rl_policy");
    if (sim_suspended_) {
        throw std::runtime_error("请退出 L3 吊装测试后在地面演练策略");
    }
    if ((require_static_pose || is_real_) && fsm_.state() != DeployState::STAND_UP) {
        throw std::runtime_error("请先进入「平趴状态（开机准备）」「四足静态」或「双足静态」使电机给力就位，再切入 RL 模型！");
    }
    std::string req = posture_req;
    for (char& c : req) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    bool is_crawl = (fsm_.pose_name().rfind("crawl", 0) == 0);
    bool is_prone = (fsm_.pose_name() == "prone");
    bool is_getup = (req == "getup" || req == "prone") || (req.empty() && is_prone);
    if ((req == "getup" || req == "prone") && !is_prone) {
        throw std::runtime_error("请先进入「平趴状态（开机准备）」，再执行开机动作 Getup");
    }
    if ((req == "crawl" || req == "quad") && !is_crawl) {
        throw std::runtime_error("请先进入「四足静态」，再切入四足 RL 模型");
    }
    if (req == "biped" && (is_crawl || is_prone)) {
        throw std::runtime_error("请先进入「双足静态」，再切入双足 RL 模型");
    }
    auto caps = deploy_mode_caps(cfg_.deploy_mode);
    if (is_getup) {
        if (!caps.allow_power) throw std::runtime_error("当前部署模式未开启开关机功能");
        if (!policy_.has_extended("getup_getdown") && !policy_.has_extended("getup")) {
            throw std::runtime_error("当前模型包未包含开机起身模型");
        }
    } else if (is_crawl && !caps.allow_crawl) {
        throw std::runtime_error("当前部署模式禁止在四足静态下切入 RL 模型");
    } else if (!is_crawl && !caps.allow_biped) {
        throw std::runtime_error("当前部署模式禁止在双足静态下切入 RL 模型");
    }

    HardwareSnapshot snap{};
    {
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        snap = has_latest_snap_ ? latest_snap_ : open();
    }
    std::string start_posture = (is_crawl || is_getup) ? "quad" : "biped";
    double max_dm_err = 0.0;
    for (int p : dm_policy_indices_) {
        double ref_v = is_getup ? cfg_.joints_policy_order[p].default_pos_prone
                                : (start_posture == "quad" ? cfg_.joints_policy_order[p].default_pos_crawl
                                                           : cfg_.joints_policy_order[p].default_pos_biped);
        max_dm_err = std::max(max_dm_err, std::abs(static_cast<double>(snap.q_policy[p]) - ref_v));
    }
    bool near_static = (!is_getup) && !(cfg_.real_limits && is_crawl) && (max_dm_err < 0.18);

    {
        std::lock_guard<std::mutex> plk(policy_mtx_);
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        check_generation(gen);
        policy_.set_start_posture(start_posture);
        policy_.restart();
        if (is_getup) {
            policy_.request_startup(false, "开机接管", &snap.q_policy, true);
        }
        arbiter_.clear_trip();
        arbiter_.reset_history();
        watchdog_->reset_latches();
        policy_step_index_ = 0;
        policy_tick_counter_ = 0;
        policy_target_q_ = snap.q_policy;
        policy_kp_scale_ = 1.0f;
        policy_kd_scale_ = 1.0f;
        fsm_.request_rl_policy(snap.q_policy, near_static ? 0.04 : cfg_.safety.rl_blend_in_s, monotonic_now_s());
    }
    try {
        step_policy_once();
    } catch (const std::exception& e) {
        push_log("ERROR", "rl_policy", std::string("首次推理失败: ") + e.what());
        emergency_stop("首次推理失败");
        throw;
    }
    last_error_.clear();
    std::string reported = is_getup ? "getup" : start_posture;
    push_log("INFO", "fsm", "enter_rl_policy posture=" + reported + " backend=cpp");
    return reported;
}

MicroStepTask RtDeployEngine::start_micro_step(const std::string& joint_name) {
    int pidx = -1;
    for (const auto& j : cfg_.joints_policy_order) {
        if (j.name == joint_name && j.is_dm_motor) { pidx = j.policy_idx; break; }
    }
    if (pidx < 0) throw std::invalid_argument("仅支持达妙电机执行 L3 单轴微动: " + joint_name);
    int gen = guard_motion("micro_step");
    if (fsm_.state() != DeployState::IDLE) throw std::runtime_error("微动请从 IDLE 开始");
    auto snap = open();
    if (is_real_) validate_feedback(snap, true);
    const auto& j = cfg_.joints_policy_order[pidx];
    double amp = deg2rad(cfg_.safety.micro_step_amp_deg);
    if (snap.q_policy[pidx] < j.soft_limit_lo + amp || snap.q_policy[pidx] > j.soft_limit_hi - amp) {
        throw std::runtime_error("微动余量不足，请在无力矩时调整至安全范围");
    }
    micro_passed_.erase(joint_name);
    enable_hw(gen, {joint_name}, false);
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    check_generation(gen);
    arbiter_.clear_trip();
    arbiter_.reset_history();
    watchdog_->reset_latches();
    return fsm_.start_micro_step(joint_name, pidx, snap.q_policy[pidx], monotonic_now_s());
}

HardwareSnapshot RtDeployEngine::reset_simulation(const std::string& posture) {
    if (is_real_) throw std::runtime_error("实机不可重置仿真");
    int gen = guard_motion("reset_sim");
    if (!sim_bridge_.reset_sim) throw std::runtime_error("Sim reset_sim 未绑定");
    auto snap = sim_bridge_.reset_sim(posture);
    std::lock_guard<std::mutex> plk(policy_mtx_);
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    check_generation(gen);
    latest_snap_ = snap;
    has_latest_snap_ = true;
    sim_suspended_ = (posture.size() >= 10 && posture.substr(posture.size() - 10) == "_suspended");
    last_q_target_sent_ = snap.q_policy;
    manual_cmd_vel_ = {0.0f, 0.0f, 0.0f};
    active_cmd_vel_ = {0.0f, 0.0f, 0.0f};
    policy_step_index_ = 0;
    policy_.restart();
    arbiter_.clear_trip();
    arbiter_.reset_history();
    fsm_.clear_estop_to_idle(monotonic_now_s());
    watchdog_->reset_latches();
    return snap;
}

void RtDeployEngine::set_deploy_mode(const std::string& mode) {
    deploy_mode_caps(mode);  // validate
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    if (deploy_state_is_armed(fsm_.state())) throw std::runtime_error("请先失能再切换部署模式");
    cfg_.deploy_mode = mode;
}

void RtDeployEngine::set_servo_mode(const std::string& mode) {
    if (mode != "readonly" && mode != "hold_zero" && mode != "full") {
        throw std::invalid_argument("Unsupported servo_mode: " + mode);
    }
    {
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        if (deploy_state_is_armed(fsm_.state())) throw std::runtime_error("请先失能再切换舵机模式");
        cfg_.servo_mode = mode;
    }
    {
        std::lock_guard<std::mutex> plk(policy_mtx_);
        policy_.set_head_yaw_lock(mode == "hold_zero");
    }
    if (mode != "full") {
        set_servo_torque(false);
    }
}

void RtDeployEngine::set_bypass_policy_guard(bool enabled) {
    std::lock_guard<std::mutex> plk(policy_mtx_);
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    bypass_policy_guard_ = enabled;
    policy_.set_safety_enabled(!enabled);
    if (enabled && policy_.safety_latched()) {
        policy_.release_latch_for_recovery();
    }
    push_log(enabled ? "WARN" : "INFO", "safety",
             std::string("bypass_policy_guard=") + (enabled ? "true" : "false") + " (硬件红线始终生效)");
}

void RtDeployEngine::set_manual_cmd_vel(float vx, float vy, float wz) {
    if (is_real_) throw std::runtime_error("实机首测参数已锁定，速度仅接受现场手柄");
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    manual_cmd_vel_ = {std::clamp(vx, -1.0f, 1.0f), std::clamp(vy, -0.6f, 0.6f), std::clamp(wz, -1.2f, 1.2f)};
}

void RtDeployEngine::walk_briefly(bool reverse) {
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    if (fsm_.state() != DeployState::RL_POLICY) throw std::runtime_error("请先接入仿真策略");
    set_manual_cmd_vel(reverse ? -0.2f : 0.2f, 0.0f, 0.0f);
    walk_until_s_ = monotonic_now_s() + 1.0;
}

void RtDeployEngine::request_posture_switch(const std::string& posture) {
    if (posture != "quad" && posture != "biped") throw std::invalid_argument("未知切换姿态");
    if (!policy_.direction().empty() || policy_.has_pending_posture_request()) {
        throw std::runtime_error("姿态过渡进行中，请等待稳定完成后再切换");
    }
    auto caps = deploy_mode_caps(cfg_.deploy_mode);
    if (posture == "quad" && !caps.allow_down) throw std::runtime_error("当前部署模式未开启双足→四足姿态转换");
    if (posture == "biped" && !caps.allow_up) throw std::runtime_error("当前部署模式未开启四足→双足姿态转换");
    std::lock_guard<std::mutex> plk(policy_mtx_);
    policy_.request_posture(posture);
    push_log("INFO", "fsm", "request_posture_switch -> " + posture);
}

std::string RtDeployEngine::toggle_posture_switch() {
    if (!policy_.direction().empty() || policy_.has_pending_posture_request()) {
        throw std::runtime_error("姿态过渡进行中，请等待稳定完成后再切换");
    }
    std::string cur = policy_.active_mode();
    if (cur == "getdown" || cur == "getup" || cur == "recovery" || cur == "shutdown" || cur == "prone") {
        throw std::runtime_error("当前处于开关机或恢复状态，禁止切换站立姿态");
    }
    std::string tgt = (cur == "crawl" || cur == "motion_crawl") ? "biped" : "quad";
    request_posture_switch(tgt);
    return tgt;
}

SkillInfoCpp RtDeployEngine::trigger_motion(const std::string& skill_spec, const std::string& source) {
    if (fsm_.state() != DeployState::RL_POLICY) throw std::runtime_error("请先接入 RL 策略后再触发表演动作");
    if (policy_.safety_latched()) throw std::runtime_error("策略风控锁存中，禁止触发表演动作");
    const auto* sk = PolicyStack::resolve_skill(skill_spec);
    if (!sk || (sk->group != "biped" && sk->group != "crawl")) throw std::invalid_argument("未知表演动作: " + skill_spec);
    auto caps = deploy_mode_caps(cfg_.deploy_mode);
    if (sk->group == "biped" && !caps.allow_motion_biped) throw std::runtime_error("当前部署模式未开启双足表演动作");
    if (sk->group == "crawl" && !caps.allow_motion_crawl) throw std::runtime_error("当前部署模式未开启四足表演动作");
    std::lock_guard<std::mutex> plk(policy_mtx_);
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    manual_cmd_vel_ = {0.0f, 0.0f, 0.0f};
    active_cmd_vel_ = {0.0f, 0.0f, 0.0f};
    auto started = policy_.request_motion(sk->code, source);
    last_error_.clear();
    push_log("INFO", "motion", source + "触发表演动作 " + started.code);
    return started;
}

bool RtDeployEngine::stop_motion(const std::string& source) {
    std::lock_guard<std::mutex> plk(policy_mtx_);
    bool st = policy_.cancel_motion(source);
    if (st) push_log("INFO", "motion", source + "中止表演动作");
    return st;
}

std::string RtDeployEngine::trigger_power(const std::string& command, const std::string& source) {
    auto caps = deploy_mode_caps(cfg_.deploy_mode);
    if (!caps.allow_power) throw std::runtime_error("当前部署模式未开启开关机功能");
    std::string cmd = command.empty() ? "toggle" : command;
    if (fsm_.state() == DeployState::STAND_UP) {
        if (cmd == "toggle" || cmd == "startup") {
            if (fsm_.pose_name() != "prone") throw std::runtime_error("请先进入平趴静态到位后再执行开机");
            enter_rl_policy(true, "getup");
            return "startup_getup";
        }
        throw std::runtime_error("机器人尚未开机，无需关机");
    }
    if (fsm_.state() != DeployState::RL_POLICY) throw std::runtime_error("请先接入 RL 策略后再执行开关机");
    if (policy_.safety_latched()) throw std::runtime_error("策略风控锁存中");
    std::lock_guard<std::mutex> plk(policy_mtx_);
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    manual_cmd_vel_ = {0.0f, 0.0f, 0.0f};
    active_cmd_vel_ = {0.0f, 0.0f, 0.0f};
    if (gamepad_) gamepad_->reset_gate();
    std::string phase;
    if (cmd == "shutdown") phase = policy_.request_shutdown(false, source);
    else if (cmd == "startup") phase = policy_.request_startup(caps.allow_recovery, source);
    else if (cmd == "toggle") phase = policy_.request_power_toggle(false, caps.allow_recovery, source);
    else throw std::invalid_argument("未知开关机指令: " + command);
    last_error_.clear();
    return phase;
}

std::string RtDeployEngine::trigger_recovery(const std::string& source) {
    if (fsm_.state() != DeployState::RL_POLICY) throw std::runtime_error("请先接入 RL 策略后再执行倒地恢复");
    auto caps = deploy_mode_caps(cfg_.deploy_mode);
    if (!caps.allow_recovery) throw std::runtime_error("当前部署模式未开启倒地恢复功能");
    std::lock_guard<std::mutex> plk(policy_mtx_);
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    manual_cmd_vel_ = {0.0f, 0.0f, 0.0f};
    active_cmd_vel_ = {0.0f, 0.0f, 0.0f};
    if (gamepad_) gamepad_->reset_gate();
    if (policy_.safety_latched()) policy_.release_latch_for_recovery();
    auto phase = policy_.request_recovery(source);
    last_error_.clear();
    return phase;
}

void RtDeployEngine::set_velocity_limits(const PostureVelocityLimits& biped, const PostureVelocityLimits& crawl) {
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    if (is_real_ && fsm_.state() == DeployState::RL_POLICY) {
        throw std::runtime_error("策略运行时禁止更改手柄速度上限");
    }
    cfg_.vel_biped = biped;
    cfg_.vel_crawl = crawl;
    if (gamepad_) {
        std::string mode = policy_.active_mode();
        double ramp = (mode == "crawl") ? crawl.ramp_seconds : biped.ramp_seconds;
        gamepad_->update_tuning(-1.0, -1.0, ramp);
    }
}

void RtDeployEngine::update_gamepad_tuning(double deadzone, double filter_alpha, double ramp_seconds) {
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    if (gamepad_) gamepad_->update_tuning(deadzone, filter_alpha, ramp_seconds);
}

GamepadSnapshotCpp RtDeployEngine::refresh_gamepad() {
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    if (!gamepad_) {
        GamepadSnapshotCpp s;
        s.connected = false;
        s.error = "手柄模块未启用";
        return s;
    }
    gamepad_->refresh();
    auto cmd = gamepad_->poll_command(true, true, cfg_.vel_biped, 0.02, monotonic_now_s());
    last_gp_snap_ = cmd.snapshot;
    return cmd.snapshot;
}

void RtDeployEngine::set_imu_mount_rpy_deg(double r, double p, double y) {
    if (imu_) imu_->set_mount_rpy_deg(r, p, y);
}

void RtDeployEngine::zero_imu_yaw() {
    if (imu_) imu_->zero_yaw();
}

void RtDeployEngine::set_servo_torque(bool enabled) {
    if (is_real_ && servo_) {
        servo_->set_torque({}, enabled);
    } else if (sim_bridge_.set_servo_torque) {
        sim_bridge_.set_servo_torque(enabled);
    }
}

void RtDeployEngine::clear_faults() {
    if (is_real_ && dm_can_) dm_can_->clear_faults({});
}

MotorRegisters RtDeployEngine::read_motor_registers(const std::string& joint_name) {
    if (is_real_ && dm_can_) return dm_can_->read_motor_registers(joint_name);
    MotorRegisters r{};
    r.valid = true;
    r.ctrl_mode = 1.0;
    r.has_timeout = true;
    r.timeout = 0;
    return r;
}

// ---------------------------------------------------------------------------
// Gamepad Edge Helpers
// ---------------------------------------------------------------------------
bool RtDeployEngine::poll_rb_short_button(
    const GamepadSnapshotCpp& gp, double now, int btn_idx, bool& prev, double& pressed_at, bool& armed) {
    if (!gp.connected || static_cast<int>(gp.buttons.size()) <= std::max(9, btn_idx)) {
        prev = false;
        pressed_at = -1.0;
        armed = false;
        return false;
    }
    bool btn_now = gp.buttons[btn_idx];
    bool rb_ok = gp.buttons[7] && !gp.buttons[8] && !gp.buttons[9];
    bool trig = false;
    if (btn_now && !prev) {
        armed = rb_ok;
        pressed_at = rb_ok ? now : -1.0;
    } else if (btn_now) {
        if (!rb_ok) { armed = false; pressed_at = -1.0; }
    } else if (prev) {
        if (armed && rb_ok && pressed_at >= 0.0 && (now - pressed_at) <= 0.6) trig = true;
        armed = false;
        pressed_at = -1.0;
    }
    prev = btn_now;
    return trig;
}

bool RtDeployEngine::poll_x_toggle(const GamepadSnapshotCpp& gp) {
    if (!gp.connected || gp.buttons.size() <= 9) { gp_prev_x_ = false; gp_x_ready_ = false; return false; }
    bool x_now = gp.buttons[3];
    if (!gp_x_ready_) { if (!x_now) gp_x_ready_ = true; gp_prev_x_ = x_now; return false; }
    bool trig = x_now && !gp_prev_x_ && !gp.buttons[8] && !gp.buttons[9];
    gp_prev_x_ = x_now;
    return trig;
}

bool RtDeployEngine::poll_b_toggle(const GamepadSnapshotCpp& gp) {
    if (!gp.connected || gp.buttons.size() <= 9) { gp_prev_b_ = false; gp_b_ready_ = false; return false; }
    bool b_now = gp.buttons[1];
    if (!gp_b_ready_) { if (!b_now) gp_b_ready_ = true; gp_prev_b_ = b_now; return false; }
    bool trig = b_now && !gp_prev_b_ && !gp.buttons[8] && !gp.buttons[9];
    gp_prev_b_ = b_now;
    return trig;
}

std::string RtDeployEngine::read_dpad_dir(const GamepadSnapshotCpp& gp) const {
    if (!gp.connected) return "";
    const auto& b = cfg_.motion_bindings;
    if (std::max(b.dpad_x_axis, b.dpad_y_axis) >= static_cast<int>(gp.axes.size())) return "";
    double x = gp.axes[b.dpad_x_axis];
    double y = gp.axes[b.dpad_y_axis];
    double th = b.dpad_threshold;
    if (y < -th) return "up";
    if (y > th) return "down";
    if (x < -th) return "left";
    if (x > th) return "right";
    return "";
}

std::string RtDeployEngine::poll_dpad(const GamepadSnapshotCpp& gp) {
    if (!gp.connected || gp.buttons.size() <= 9) { gp_prev_dpad_.clear(); gp_dpad_ready_ = false; return ""; }
    std::string cur = read_dpad_dir(gp);
    if (!gp_dpad_ready_) { if (cur.empty()) gp_dpad_ready_ = true; gp_prev_dpad_ = cur; return ""; }
    std::string trig = (!cur.empty() && gp_prev_dpad_.empty() && !gp.buttons[8] && !gp.buttons[9]) ? cur : "";
    gp_prev_dpad_ = cur;
    return trig;
}

bool RtDeployEngine::try_enter_rl_from_gamepad(const std::string& posture) {
    try {
        enter_rl_policy(true, posture);
        push_log("INFO", "gamepad", "手柄触发切入 RL: " + posture);
        return true;
    } catch (const std::exception& e) {
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        last_error_ = e.what();
        push_log("WARN", "gamepad", std::string("手柄切入 RL 被拒: ") + e.what());
        return false;
    }
}

// ---------------------------------------------------------------------------
// Hot 50 Hz Policy Step & 200-500 Hz Control Step
// ---------------------------------------------------------------------------
PolicyStepOutput RtDeployEngine::step_policy_once(
    const HardwareSnapshot* snap_override, const std::array<float, 3>* cmd_override) {
    HardwareSnapshot snap{};
    std::array<float, 3> cmd{};
    int idx = 0;
    std::string servo_mode;
    {
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        snap = snap_override ? *snap_override : (has_latest_snap_ ? latest_snap_ : open());
        cmd = cmd_override ? *cmd_override : active_cmd_vel_;
        idx = policy_step_index_;
        servo_mode = cfg_.servo_mode;
    }

    PolicyStepOutput out{};
    {
        std::lock_guard<std::mutex> plk(policy_mtx_);
        out = policy_.step(
            snap, cmd, idx, servo_mode, cfg_.mask_tail,
            servo_policy_indices_, unmounted_tail_indices_);
    }

    {
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        policy_target_q_ = out.target_q;
        policy_kp_scale_ = out.kp_scale;
        policy_kd_scale_ = out.kd_scale;
        policy_step_index_ += 1;
        if (out.zero_twist) {
            active_cmd_vel_ = {0.0f, 0.0f, 0.0f};
            manual_cmd_vel_ = {0.0f, 0.0f, 0.0f};
        }
        timing_.last_infer_us = out.infer_us;
        timing_.ema_infer_us = (timing_.total_policy_ticks == 0)
                                   ? out.infer_us
                                   : (0.9 * timing_.ema_infer_us + 0.1 * out.infer_us);
        timing_.max_infer_us = std::max(timing_.max_infer_us, out.infer_us);
        timing_.total_policy_ticks += 1;
    }
    watchdog_->kick_policy(monotonic_now_s());
    return out;
}

HardwareSnapshot RtDeployEngine::step_control_once(int substeps, bool sync_policy, double now_override) {
    int64_t t_step0_ns = monotonic_now_ns();
    double ts = (now_override >= 0.0) ? now_override : monotonic_now_s();
    bool just_entered_rl = false;

    HardwareSnapshot snap{};
    std::array<float, kNumJoints> pol_q{};
    float kp_s = 1.0f, kd_s = 1.0f;
    DeployState fsm_state = DeployState::IDLE;
    std::array<float, 3> cmd_vel{0.0f, 0.0f, 0.0f};

    {
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        if (!has_latest_snap_) {
            snap = open();
        } else {
            snap = latest_snap_;
        }
        pol_q = policy_target_q_;
        kp_s = policy_kp_scale_;
        kd_s = policy_kd_scale_;
        fsm_state = fsm_.state();
        if (walk_until_s_ > 0.0 && ts >= walk_until_s_) {
            manual_cmd_vel_ = {0.0f, 0.0f, 0.0f};
            walk_until_s_ = 0.0;
        }
        cmd_vel = manual_cmd_vel_;
    }

    // 1. Poll Linux Gamepad directly in C++ (zero GIL)
    if (gamepad_) {
        std::string mode = policy_.active_mode();
        bool is_crawl_family = (mode == "crawl" || mode == "motion_crawl" || mode == "getup" ||
                                mode == "getdown" || mode == "recovery" || mode == "prone" || mode == "shutdown");
        PostureVelocityLimits plim = is_crawl_family ? cfg_.vel_crawl : cfg_.vel_biped;
        if (std::abs(gamepad_->mapping().ramp_seconds - plim.ramp_seconds) > 1e-6) {
            gamepad_->update_tuning(-1.0, -1.0, plim.ramp_seconds);
        }
        bool transitioning = !policy_.direction().empty() || policy_.has_pending_posture_request() ||
                             policy_.is_power_or_recovery_busy() || policy_.is_shutdown_damped();
        bool blocked = (fsm_state != DeployState::RL_POLICY) || policy_.safety_latched() || transitioning;
        double ll_dt = 1.0 / std::max(1.0, cfg_.low_level_freq_hz);
        auto gp = gamepad_->poll_command(true, blocked, plim, ll_dt, ts);

        {
            std::lock_guard<std::recursive_mutex> lk(state_mtx_);
            last_gp_snap_ = gp.snapshot;
            last_gp_armed_ = gp.armed;
            last_gp_active_ = gp.active;
            gp_link_ok_ = gp.snapshot.connected;
        }
        watchdog_->update_gamepad(gp_link_ok_, is_real_ && (fsm_state == DeployState::RL_POLICY), ts);

        bool rb_short_a = poll_rb_short_button(gp.snapshot, ts, 0, gp_prev_a_, gp_a_pressed_at_, gp_a_armed_);
        bool rb_short_y = poll_rb_short_button(gp.snapshot, ts, 4, gp_prev_y_, gp_y_pressed_at_, gp_y_armed_);
        bool x_toggle = poll_x_toggle(gp.snapshot);
        bool b_toggle = poll_b_toggle(gp.snapshot);
        std::string dpad_dir = poll_dpad(gp.snapshot);

        if (gp.action == "stop") {
            emergency_stop("遥控器 LT 紧急急停");
            return latest_snapshot();
        }
        if (gp.action == "shutdown" &&
            (fsm_state == DeployState::DAMPING || fsm_state == DeployState::STAND_UP || fsm_state == DeployState::RL_POLICY)) {
            if (fsm_.has_active_micro_step()) {
                emergency_stop("遥控器 RT 中止单轴微动");
                return snap;
            }
            if (is_real_ && fsm_state == DeployState::RL_POLICY &&
                (!deadman_held(true) || !blackbox_healthy_.load(std::memory_order_acquire))) {
                emergency_stop("手柄 RB 松开、掉线或日志中断");
                return snap;
            }
            {
                std::lock_guard<std::recursive_mutex> lk(state_mtx_);
                if (fsm_state == DeployState::RL_POLICY && policy_.safety_latched()) {
                    handle_watchdog_damping("策略保护锁存");
                } else {
                    fsm_.request_rt_damping(mode, ts);
                }
                active_cmd_vel_ = {0.0f, 0.0f, 0.0f};
                manual_cmd_vel_ = {0.0f, 0.0f, 0.0f};
                cmd_vel = {0.0f, 0.0f, 0.0f};
                fsm_state = fsm_.state();
            }
            if (is_real_ && servo_) servo_->request_off_async();
            else if (sim_bridge_.set_servo_torque) sim_bridge_.set_servo_torque(false);
        }

        if (b_toggle && fsm_state == DeployState::STAND_UP && fsm_.pose_name() == "prone") {
            if (try_enter_rl_from_gamepad("getup")) {
                just_entered_rl = true;
                std::lock_guard<std::recursive_mutex> lk(state_mtx_);
                pol_q = policy_target_q_;
                kp_s = policy_kp_scale_;
                kd_s = policy_kd_scale_;
                fsm_state = fsm_.state();
                cmd_vel = {0.0f, 0.0f, 0.0f};
            }
        } else if (b_toggle && fsm_state == DeployState::RL_POLICY && !policy_.safety_latched()) {
            try { trigger_power("toggle", "手柄B键"); cmd_vel = {0.0f, 0.0f, 0.0f}; }
            catch (const std::exception& e) { last_error_ = e.what(); }
        } else if (x_toggle && fsm_state == DeployState::RL_POLICY && !policy_.safety_latched()) {
            try { toggle_posture_switch(); }
            catch (const std::exception& e) { last_error_ = e.what(); }
        } else if (!dpad_dir.empty() && fsm_state == DeployState::RL_POLICY && !policy_.safety_latched()) {
            std::string cm = policy_.active_mode();
            if (cm == "biped" || cm == "motion_biped" || cm == "crawl" || cm == "motion_crawl") {
                bool is_cr = (cm == "crawl" || cm == "motion_crawl");
                const auto& mb = cfg_.motion_bindings;
                std::string sk;
                if (dpad_dir == "up") sk = is_cr ? mb.crawl_up : mb.biped_up;
                else if (dpad_dir == "down") sk = is_cr ? mb.crawl_down : mb.biped_down;
                else if (dpad_dir == "left") sk = is_cr ? mb.crawl_left : mb.biped_left;
                else if (dpad_dir == "right") sk = is_cr ? mb.crawl_right : mb.biped_right;
                if (!sk.empty()) {
                    try { trigger_motion(sk, "手柄方向键(" + dpad_dir + ")"); cmd_vel = {0.0f, 0.0f, 0.0f}; }
                    catch (const std::exception& e) { last_error_ = e.what(); }
                }
            }
        }
        if ((rb_short_a || rb_short_y) && fsm_state == DeployState::STAND_UP) {
            if (try_enter_rl_from_gamepad(rb_short_y ? "biped" : "crawl")) {
                just_entered_rl = true;
                std::lock_guard<std::recursive_mutex> lk(state_mtx_);
                pol_q = policy_target_q_;
                kp_s = policy_kp_scale_;
                kd_s = policy_kd_scale_;
                fsm_state = fsm_.state();
            }
        }
        if (gp.has_velocity_cmd && fsm_state == DeployState::RL_POLICY) {
            cmd_vel = gp.velocity_cmd;
        }
    }

    // 2. Synchronous 50 Hz policy decimation inside 200-500 Hz loop (zero thread handoff lag!)
    bool policy_due = false;
    if (sync_policy) {
        if (just_entered_rl) {
            policy_tick_counter_ = 0;
            pol_hz_ticks_ += 1;
        } else {
            policy_tick_counter_ += 1;
            if (policy_tick_counter_ >= policy_decimation_) {
                policy_tick_counter_ = 0;
                policy_due = true;
                pol_hz_ticks_ += 1;
                double dtw = ts - pol_hz_win_t_;
                if (dtw >= 1.0) {
                    timing_.policy_hz = static_cast<double>(pol_hz_ticks_) / dtw;
                    pol_hz_ticks_ = 0;
                    pol_hz_win_t_ = ts;
                }
            }
        }
    }

    if (policy_due && fsm_state == DeployState::RL_POLICY && is_real_) {
        snap = collect_real_snapshot();
    }

    if (is_real_ && deploy_state_is_armed(fsm_.state())) {
        if (fsm_state == DeployState::RL_POLICY && policy_.safety_latched()) {
            handle_watchdog_damping("策略保护锁存");
        }
        if (monotonic_now_s() - operator_ts_s_.load(std::memory_order_acquire) > 1.0) {
            emergency_stop("现场工作台失联");
            return snap;
        }
        if (fsm_.state() == DeployState::RL_POLICY &&
            (!deadman_held(false) || !blackbox_healthy_.load(std::memory_order_acquire))) {
            emergency_stop("手柄 RB 松开、掉线或日志中断");
            return snap;
        }
        try {
            validate_feedback(snap, false);
        } catch (const std::exception& e) {
            emergency_stop(e.what());
            return snap;
        }
    }

    if (cfg_.real_limits && policy_.active_mode() == "biped") {
        cmd_vel[0] = std::max(cmd_vel[0], -static_cast<float>(cfg_.vel_biped.vx_rev));
    }

    if (policy_due) {
        if (fsm_state == DeployState::RL_POLICY) {
            try {
                auto pout = step_policy_once(&snap, &cmd_vel);
                pol_q = pout.target_q;
                kp_s = pout.kp_scale;
                kd_s = pout.kd_scale;
                {
                    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
                    cmd_vel = active_cmd_vel_;
                }
                if (is_real_ && policy_.safety_latched()) {
                    handle_watchdog_damping("策略保护锁存");
                    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
                    fsm_state = fsm_.state();
                }
            } catch (const std::exception& e) {
                last_error_ = std::string("策略推理异常: ") + e.what();
                push_log("ERROR", "policy_loop", last_error_);
                handle_watchdog_damping(last_error_);
                std::lock_guard<std::recursive_mutex> lk(state_mtx_);
                fsm_state = fsm_.state();
            }
        } else {
            watchdog_->kick_policy(ts);
        }
    }

    // 3. FSM command generation
    FsmCommands fcmds{};
    {
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        active_cmd_vel_ = cmd_vel;
        fcmds = fsm_.compute_commands(snap.q_policy, pol_q, kp_s, kd_s, cfg_.servo_mode, ts);
    }

    // 4. Defense #2 Arbiter + Hardware Transmit
    HardwareSnapshot new_snap = snap;
    auto ms_task = fsm_.micro_step();
    if (ms_task.active && ms_task.done && fsm_.state() == DeployState::DAMPING) {
        if (is_real_) {
            dm_can_->emergency_disable_all(3);
            if (servo_) servo_->force_servos_off();
            new_snap = collect_real_snapshot();
            dm_can_->release_inhibit();
            if (servo_) servo_->set_tx_inhibit(false);
        } else if (sim_bridge_.disable_all) {
            new_snap = sim_bridge_.disable_all(3);
        }
        motors_may_be_enabled_.store(false, std::memory_order_release);
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        if (fsm_.state() == DeployState::DAMPING) {
            fsm_.finish_micro_step();
            if (ms_task.passed) micro_passed_.insert(ms_task.joint_name);
        }
    } else if (fcmds.should_disable_hw) {
        if (fsm_state == DeployState::DAMPING_LATCHED) {
            emergency_stop("保护阻尼结束，已请求失能");
            return snap;
        }
        new_snap = read_transport_snapshot();
    } else {
        bool is_pol = (fsm_state == DeployState::RL_POLICY);
        auto ares = arbiter_.filter_commands(
            fcmds.dm_cmds, fcmds.servo_targets, snap, cfg_.torque_scale,
            fcmds.disable_slew, is_pol, bypass_policy_guard_);
        if (!ares.ok) {
            emergency_stop("硬安全仲裁拦截: " + ares.trip_reason);
            return latest_snapshot();
        }
        if (!deploy_state_is_armed(fsm_.state()) || fsm_.state() != fsm_state) {
            return latest_snapshot();
        }
        if (ms_task.active) {
            int p = ms_task.policy_idx;
            const auto& c = ares.safe_dm[p];
            const auto& ms = snap.dm_by_policy[p];
            double est = c.kp * (c.q_des - ms.q) + c.kd * (c.dq_des - ms.dq) + c.tau_ff;
            if (std::max(std::abs(est), std::abs(ms.tau)) > ms_task.max_torque_nm) {
                emergency_stop(ms_task.joint_name + " 微动力矩超限");
                return snap;
            }
            for (int i = 0; i < kNumJoints; ++i) {
                if (i != p) ares.safe_dm[i].active = false;
            }
        }
        std::string eff_sv = (fsm_state == DeployState::DAMPING || fsm_state == DeployState::DAMPING_LATCHED)
                                 ? "readonly" : cfg_.servo_mode;
        if (eff_sv != "full") {
            ares.has_servo.fill(false);
        } else if (cfg_.mask_tail) {
            for (int idx : unmounted_tail_indices_) ares.has_servo[idx] = false;
        }
        int sv_rt_ms = (fsm_state == DeployState::STAND_UP) ? 80 : 25;

        if (is_real_) {
            if (eff_sv == "full" && servo_) {
                servo_->send_targets(ares.safe_servo, ares.has_servo, sv_rt_ms);
            }
            double can_us = dm_can_->send_mit_batch(ares.safe_dm);
            new_snap = collect_real_snapshot();
            std::lock_guard<std::recursive_mutex> lk(state_mtx_);
            timing_.last_can_us = can_us;
            timing_.ema_can_us = (timing_.total_ctrl_ticks == 0)
                                     ? can_us
                                     : (0.9 * timing_.ema_can_us + 0.1 * can_us);
        } else if (sim_bridge_.send_mit_batch) {
            new_snap = sim_bridge_.send_mit_batch(
                ares.safe_dm, ares.safe_servo, ares.has_servo, eff_sv, sv_rt_ms, substeps);
        }

        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        for (const auto& j : cfg_.joints_policy_order) {
            int p = j.policy_idx;
            if (j.is_dm_motor && ares.safe_dm[p].active) {
                last_q_target_sent_[p] = ares.safe_dm[p].q_des;
                last_command_[p] = {ares.safe_dm[p].kp, ares.safe_dm[p].kd, ares.safe_dm[p].dq_des, ares.safe_dm[p].tau_ff};
            } else if (j.is_servo && ares.has_servo[p]) {
                last_q_target_sent_[p] = static_cast<float>(ares.safe_servo[p]);
            }
        }
    }

    if (is_real_ && fsm_.state() == DeployState::IDLE) {
        for (int p : servo_policy_indices_) {
            if (new_snap.servo_by_policy[p].online && new_snap.servo_by_policy[p].torque_enabled) {
                emergency_stop("空闲时检测到舵机扭矩开启");
                return new_snap;
            }
        }
    }

    // 5. Update Defense #3 Watchdog feeds
    double kick_ts = (now_override >= 0.0) ? ts : monotonic_now_s();
    watchdog_->kick_control(kick_ts);
    bool can_ok = (new_snap.dm_online_count == static_cast<int>(dm_policy_indices_.size()));
    std::string worst_name;
    double worst_age = -1.0;
    for (int p : dm_policy_indices_) {
        if (new_snap.dm_by_policy[p].age_ms > worst_age) {
            worst_age = new_snap.dm_by_policy[p].age_ms;
            worst_name = cfg_.joints_policy_order[p].name;
        }
    }
    double can_ts = (now_override >= 0.0) ? ts : new_snap.timestamp_s;
    watchdog_->update_can(can_ok, can_ok ? new_snap.dm_max_age_ms : 999.0, worst_name, can_ts);
    if (deploy_state_is_armed(fsm_.state()) && worst_age > 25.0 && (kick_ts - last_can_warn_ts_) >= 0.5) {
        last_can_warn_ts_ = kick_ts;
        push_log("WARN", "can", "电机反馈延迟升高: " + worst_name);
    }
    double qn = quat_norm(new_snap.imu.quat_wxyz);
    watchdog_->update_imu(
        new_snap.imu.online && new_snap.imu.age_ms <= cfg_.safety.imu_timeout_ms,
        new_snap.imu.quat_wxyz, qn,
        std::min(kick_ts, new_snap.timestamp_s - new_snap.imu.age_ms / 1000.0), kick_ts);
    watchdog_->update_servo(
        new_snap.servo_online_count == static_cast<int>(servo_policy_indices_.size()), false, kick_ts);

    bool servo_passive = (cfg_.servo_mode != "full") ||
                         (fsm_.state() != DeployState::STAND_UP && fsm_.state() != DeployState::RL_POLICY);
    {
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        if (!deploy_state_is_armed(fsm_.state())) {
            for (auto& row : last_command_) row = {0.0f, 0.0f, 0.0f, 0.0f};
            last_q_target_sent_ = new_snap.q_policy;
        }
        for (int p : servo_policy_indices_) {
            bool is_unmounted = cfg_.mask_tail &&
                                (std::find(unmounted_tail_indices_.begin(), unmounted_tail_indices_.end(), p) != unmounted_tail_indices_.end());
            if (servo_passive || is_unmounted) {
                last_q_target_sent_[p] = new_snap.q_policy[p];
            }
        }
    }

    // 6. Push BlackboxFrame into ring buffer (drained off RT thread)
    BlackboxFrame bf{};
    bf.t_s = is_real_ ? new_snap.timestamp_s : new_snap.sim_time_s;
    bf.fsm_state = fsm_.state();
    std::string ap = (fsm_.state() == DeployState::RL_POLICY) ? policy_.active_mode() : "inactive";
    std::strncpy(bf.active_policy, ap.c_str(), sizeof(bf.active_policy) - 1);
    for (int i = 0; i < kNumJoints; ++i) {
        bf.q[i] = new_snap.q_policy[i];
        bf.dq[i] = new_snap.dq_policy[i];
        bf.tau[i] = new_snap.tau_policy[i];
        bf.q_target[i] = last_q_target_sent_[i];
        bf.kp[i] = last_command_[i][0];
        bf.kd[i] = last_command_[i][1];
        bf.dq_target[i] = last_command_[i][2];
        bf.tau_ff[i] = last_command_[i][3];
        bf.t_mos[i] = new_snap.t_mos_policy[i];
        bf.t_rotor[i] = new_snap.t_rotor_policy[i];
        bf.err[i] = new_snap.err_policy[i];
        bf.data_age_ms[i] = static_cast<float>(
            cfg_.joints_policy_order[i].is_dm_motor ? new_snap.dm_by_policy[i].age_ms : new_snap.servo_by_policy[i].age_ms);
    }
    for (int i = 0; i < 4; ++i) bf.imu_quat_wxyz[i] = new_snap.imu.quat_wxyz[i];
    for (int i = 0; i < 3; ++i) {
        bf.imu_gyro_b[i] = new_snap.imu.gyro_rad_s[i];
        bf.imu_acc_b[i] = new_snap.imu.acc_m_s2[i];
        bf.cmd_vel[i] = cmd_vel[i];
    }
    bf.imu_age_ms = new_snap.imu.age_ms;
    for (size_t k = 0; k < servo_policy_indices_.size() && k < kNumServos; ++k) {
        const auto& sf = new_snap.servo_by_policy[servo_policy_indices_[k]];
        bf.servo_ticks[k] = sf.raw_ticks;
        bf.servo_torque[k] = sf.torque_enabled ? 1 : 0;
    }
    bf.servo_passive = servo_passive ? 1 : 0;
    bf.estop_active = (fsm_.state() == DeployState::E_STOP) ? 1 : 0;
    std::strncpy(bf.reason, fsm_.reason().c_str(), sizeof(bf.reason) - 1);
    push_bb_frame(bf);

    bool auto_handoff = false;
    double step_us = static_cast<double>(monotonic_now_ns() - t_step0_ns) * 1e-3;
    {
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        latest_snap_ = new_snap;
        has_latest_snap_ = true;
        auto_handoff = (fsm_.state() == DeployState::STAND_UP && fsm_.ready_for_auto_rl());
        timing_.last_ctrl_us = step_us;
        timing_.ema_ctrl_us = (timing_.total_ctrl_ticks == 0) ? step_us : (0.95 * timing_.ema_ctrl_us + 0.05 * step_us);
        timing_.max_ctrl_us = std::max(timing_.max_ctrl_us, step_us);
        timing_.total_ctrl_ticks += 1;
    }

    if (auto_handoff) {
        try { enter_rl_policy(true, ""); }
        catch (const std::exception& e) { last_error_ = e.what(); }
    }
    return new_snap;
}

void RtDeployEngine::control_loop_thread() {
    try_set_realtime_thread();
    int64_t period_ns = static_cast<int64_t>(std::llround(1e9 / std::max(1.0, cfg_.low_level_freq_hz)));
    int64_t next_ns = monotonic_now_ns();
    int64_t prev_wake_ns = next_ns;

    while (!stop_flag_.load(std::memory_order_acquire)) {
        int64_t wake_ns = monotonic_now_ns();
        double dt_err_us = std::abs(static_cast<double>((wake_ns - prev_wake_ns) - period_ns)) * 1e-3;
        if (timing_.total_ctrl_ticks > 2) {
            std::lock_guard<std::recursive_mutex> lk(state_mtx_);
            timing_.jitter_us = 0.9 * timing_.jitter_us + 0.1 * dt_err_us;
            timing_.max_jitter_us = std::max(timing_.max_jitter_us, dt_err_us);
        }
        prev_wake_ns = wake_ns;

        try {
            step_control_once(1, true, -1.0);
        } catch (const std::exception& e) {
            std::string msg = std::string("底层控制异常: ") + e.what();
            last_error_ = msg;
            if (fsm_.state() != DeployState::E_STOP) {
                push_log("ERROR", "control_loop", msg);
                emergency_stop(msg);
            } else {
                sleep_until_ns(monotonic_now_ns() + 200000000LL);
            }
        }

        ctrl_hz_ticks_ += 1;
        double now_s = monotonic_now_s();
        if (now_s - ctrl_hz_win_t_ >= 1.0) {
            std::lock_guard<std::recursive_mutex> lk(state_mtx_);
            timing_.control_hz = static_cast<double>(ctrl_hz_ticks_) / (now_s - ctrl_hz_win_t_);
            ctrl_hz_ticks_ = 0;
            ctrl_hz_win_t_ = now_s;
        }

        next_ns += period_ns;
        int64_t after_ns = monotonic_now_ns();
        if (after_ns > next_ns) {
            std::lock_guard<std::recursive_mutex> lk(state_mtx_);
            timing_.overrun_count += 1;
            next_ns = after_ns;
        } else {
            sleep_until_ns(next_ns);
        }
    }
}

// ---------------------------------------------------------------------------
// Telemetry JSON & Drain APIs
// ---------------------------------------------------------------------------
HardwareSnapshot RtDeployEngine::latest_snapshot() const {
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    return latest_snap_;
}

std::vector<BlackboxFrame> RtDeployEngine::drain_blackbox_frames(size_t max_frames) {
    std::lock_guard<std::mutex> lk(bb_mtx_);
    std::vector<BlackboxFrame> out;
    size_t n = std::min(max_frames, bb_queue_.size());
    out.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        out.push_back(bb_queue_.front());
        bb_queue_.pop_front();
    }
    return out;
}

std::vector<LogEventCpp> RtDeployEngine::drain_log_events(size_t max_events) {
    std::lock_guard<std::mutex> lk(log_mtx_);
    std::vector<LogEventCpp> out;
    size_t n = std::min(max_events, log_queue_.size());
    out.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        out.push_back(std::move(log_queue_.front()));
        log_queue_.pop_front();
    }
    return out;
}

RtTimingStats RtDeployEngine::timing_stats() const {
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    return timing_;
}

DeployState RtDeployEngine::fsm_state() const {
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    return fsm_.state();
}

std::string RtDeployEngine::disable_error() const {
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    return disable_error_;
}

std::string RtDeployEngine::last_error() const {
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    return last_error_;
}

std::set<std::string> RtDeployEngine::micro_passed() const {
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    return micro_passed_;
}

void RtDeployEngine::clear_micro_passed() {
    std::lock_guard<std::recursive_mutex> lk(state_mtx_);
    micro_passed_.clear();
}

std::string RtDeployEngine::telemetry_json() const {
    HardwareSnapshot snap{};
    bool has_snap = false;
    std::array<float, kNumJoints> q_tgt{};
    std::array<float, 3> cmd_vel{};
    GamepadSnapshotCpp gp{};
    bool gp_armed = false, gp_active = false;
    FsmStatusSnapshot fstat{};
    ArbiterStats astat{};
    RtTimingStats tstat{};
    bool deadman = false;
    std::string dis_err, last_err;
    bool has_estop_lat = false;
    double estop_lat = 0.0;
    std::set<std::string> mp;
    {
        std::lock_guard<std::recursive_mutex> lk(state_mtx_);
        snap = latest_snap_;
        has_snap = has_latest_snap_;
        q_tgt = last_q_target_sent_;
        cmd_vel = active_cmd_vel_;
        gp = last_gp_snap_;
        gp_armed = last_gp_armed_;
        gp_active = last_gp_active_;
        fstat = fsm_.status();
        astat = arbiter_.stats();
        tstat = timing_;
        deadman = deadman_held(false);
        dis_err = disable_error_;
        last_err = last_error_;
        has_estop_lat = has_estop_latency_;
        estop_lat = last_estop_latency_ms_;
        mp = micro_passed_;
    }
    SafetyMonitorSnapshot sstat{};
    ExtendedStatusSnapshot estat{};
    std::string active_pol, pol_note;
    {
        std::lock_guard<std::mutex> plk(policy_mtx_);
        sstat = policy_.safety_snapshot();
        estat = policy_.extended_status();
        active_pol = (fstat.state == DeployState::RL_POLICY) ? policy_.active_mode() : "未接管";
        pol_note = policy_.status_line();
    }
    auto wstat = watchdog_->status();
    auto caps = deploy_mode_caps(cfg_.deploy_mode);

    json joints_rows = json::array();
    if (has_snap) {
        for (const auto& j : cfg_.joints_real_order) {
            int p = j.policy_idx;
            double q_rad = snap.q_policy[p];
            double qd = snap.dq_policy[p];
            double tau = snap.tau_policy[p];
            double q_des_rad = q_tgt[p];
            bool online = j.is_dm_motor ? snap.dm_by_policy[p].online : snap.servo_by_policy[p].online;
            double margin_deg = rad2deg(std::min(q_rad - j.soft_limit_lo, j.soft_limit_hi - q_rad));
            std::ostringstream id_ss;
            if (j.is_servo) id_ss << "S" << j.servo_id;
            else id_ss << "0x" << std::uppercase << std::hex << std::setw(2) << std::setfill('0') << j.tx_id;
            bool unmounted = cfg_.mask_tail && (j.name == "tail_pitch" || j.name == "tail_yaw");
            bool passive = j.is_servo && (cfg_.servo_mode != "full" ||
                                          (fstat.state != DeployState::STAND_UP && fstat.state != DeployState::RL_POLICY));
            json row = {
                {"real_idx", j.real_idx},
                {"policy_idx", p},
                {"name", j.name},
                {"zh_name", j.zh_name},
                {"group", j.group},
                {"actuator", j.actuator_name},
                {"id_label", id_ss.str()},
                {"is_servo", j.is_servo},
                {"passive", passive},
                {"unmounted", unmounted},
                {"online", online},
                {"q_rad", round_n(q_rad, 4)},
                {"q_deg", round_n(rad2deg(q_rad), 2)},
                {"q_des_deg", round_n(rad2deg(q_des_rad), 2)},
                {"err_deg", round_n(rad2deg(q_des_rad - q_rad), 2)},
                {"dq", round_n(qd, 3)},
                {"tau", round_n(tau, 3)},
                {"effort_pct", round_n(std::abs(tau) / std::max(j.effort_limit_nm, 1e-3) * 100.0, 1)},
                {"t_mos", round_n(snap.t_mos_policy[p], 1)},
                {"t_rotor", round_n(snap.t_rotor_policy[p], 1)},
                {"err_code", snap.err_policy[p]},
                {"soft_limit_deg", {round_n(rad2deg(j.soft_limit_lo), 1), round_n(rad2deg(j.soft_limit_hi), 1)}},
                {"jnt_range_deg", {round_n(rad2deg(j.jnt_range_lo), 1), round_n(rad2deg(j.jnt_range_hi), 1)}},
                {"margin_deg", round_n(margin_deg, 1)},
                {"urdf_axis", {j.urdf_axis[0], j.urdf_axis[1], j.urdf_axis[2]}},
                {"direction", j.direction},
                {"verified_direction", j.verified_direction},
                {"verified_zero", j.verified_zero},
                {"servo_ticks", j.is_servo ? json(snap.servo_by_policy[p].raw_ticks) : json(nullptr)},
                {"servo_voltage", j.is_servo ? json(round_n(snap.servo_by_policy[p].voltage, 1)) : json(nullptr)},
                {"servo_torque", j.is_servo ? json(snap.servo_by_policy[p].torque_enabled) : json(nullptr)},
                {"calibrated", j.is_servo ? snap.servo_by_policy[p].calibrated : true},
                {"calibration_error", j.is_servo ? snap.servo_by_policy[p].error : std::string("")},
            };
            joints_rows.push_back(std::move(row));
        }
    }

    json imu_j = {{"online", false}, {"rpy_deg", {0.0, 0.0, 0.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}};
    if (has_snap) {
        const auto& q = snap.imu.quat_wxyz;
        Vec3d rpy = quat_to_euler_rpy(q);
        Vec3d g_b = projected_gravity(q);
        double tilt = rad2deg(std::acos(std::clamp(1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]), -1.0, 1.0)));
        imu_j = {
            {"online", snap.imu.online},
            {"rate_hz", round_n(snap.imu.rate_hz, 1)},
            {"age_ms", round_n(snap.imu.age_ms, 1)},
            {"quat_wxyz", {round_n(q[0], 4), round_n(q[1], 4), round_n(q[2], 4), round_n(q[3], 4)}},
            {"quat_norm", round_n(quat_norm(q), 4)},
            {"rpy_deg", {round_n(rad2deg(rpy[0]), 2), round_n(rad2deg(rpy[1]), 2), round_n(rad2deg(rpy[2]), 2)}},
            {"tilt_deg", round_n(tilt, 2)},
            {"gyro_b", {round_n(snap.imu.gyro_rad_s[0], 3), round_n(snap.imu.gyro_rad_s[1], 3), round_n(snap.imu.gyro_rad_s[2], 3)}},
            {"acc_b", {round_n(snap.imu.acc_m_s2[0], 3), round_n(snap.imu.acc_m_s2[1], 3), round_n(snap.imu.acc_m_s2[2], 3)}},
            {"projected_gravity_b", {round_n(g_b[0], 3), round_n(g_b[1], 3), round_n(g_b[2], 3)}},
        };
    }

    json sp_rows = json::array();
    for (const auto& r : sstat.rows) {
        sp_rows.push_back({
            {"key", r.key},
            {"label", r.label},
            {"unit", r.unit},
            {"value", r.has_value ? json(round_n(r.value, 3)) : json(nullptr)},
            {"warning", r.warning},
            {"trip", r.enabled ? json(r.trip) : json(nullptr)},
            {"hard", r.enabled ? json(r.hard) : json(nullptr)},
            {"duration", r.enabled ? json(r.duration) : json(nullptr)},
            {"elapsed", round_n(r.elapsed, 3)},
            {"joint", r.joint},
        });
    }

    json wd_ch = json::object();
    for (const auto& [k, ch] : wstat.channels) {
        wd_ch[k] = {
            {"name", ch.name},
            {"age_ms", round_n(ch.age_ms, 1)},
            {"timeout_ms", round_n(ch.timeout_ms, 1)},
            {"status", ch.status},
            {"detail", ch.detail},
            {"consecutive_drops", ch.consecutive_drops},
        };
    }

    json fsm_ms = nullptr;
    if (fstat.micro_step.active) {
        fsm_ms = {
            {"joint_name", fstat.micro_step.joint_name},
            {"amp_deg", round_n(rad2deg(fstat.micro_step.amp_rad), 2)},
            {"done", fstat.micro_step.done},
            {"passed", fstat.micro_step.has_passed ? json(fstat.micro_step.passed) : json(nullptr)},
            {"pos_peak_delta_deg", round_n(fstat.micro_step.pos_peak_delta_deg, 2)},
            {"neg_peak_delta_deg", round_n(fstat.micro_step.neg_peak_delta_deg, 2)},
            {"note", fstat.micro_step.note},
        };
    }

    std::string dpad_act = read_dpad_dir(gp);
    json ext_skill = nullptr;
    if (estat.has_active_skill) {
        ext_skill = {
            {"group", estat.active_skill.group},
            {"index", estat.active_skill.index},
            {"code", estat.active_skill.code},
            {"name", estat.active_skill.name},
            {"label_zh", estat.active_skill.label_zh},
            {"clip_steps", estat.active_skill.clip_steps},
        };
    }

    json out = {
        {"backend", "cpp"},
        {"target", cfg_.target},
        {"is_real_hardware", is_real_},
        {"real_limits", cfg_.real_limits},
        {"deadman_held", deadman},
        {"servo_passive", cfg_.servo_mode != "full" || (fstat.state != DeployState::STAND_UP && fstat.state != DeployState::RL_POLICY)},
        {"reverse_mps", cfg_.real_limits ? json(cfg_.biped_reverse_mps) : json(nullptr)},
        {"deploy_mode", cfg_.deploy_mode},
        {"deploy_capabilities", {
            {"key", caps.key},
            {"allow_crawl", caps.allow_crawl},
            {"allow_biped", caps.allow_biped},
            {"allow_down", caps.allow_down},
            {"allow_up", caps.allow_up},
            {"allow_transition", caps.allow_down || caps.allow_up},
            {"allow_power", caps.allow_power},
            {"allow_motion_crawl", caps.allow_motion_crawl},
            {"allow_motion_biped", caps.allow_motion_biped},
            {"allow_motions", caps.allow_motion_crawl || caps.allow_motion_biped},
            {"allow_recovery", caps.allow_recovery},
        }},
        {"extended", {
            {"has_extended_models", estat.has_extended_models},
            {"available_models", estat.available_models},
            {"override", estat.override_mode.empty() ? json(nullptr) : json(estat.override_mode)},
            {"active_mode", estat.active_mode},
            {"is_motion_active", estat.is_motion_active},
            {"is_power_or_recovery_busy", estat.is_power_or_recovery_busy},
            {"is_shutdown_damped", estat.is_shutdown_damped},
            {"suppress_attitude_trip", estat.suppress_attitude_trip},
            {"active_skill", ext_skill},
            {"progress", round_n(estat.progress, 3)},
            {"note", estat.note},
        }},
        {"servo_mode", cfg_.servo_mode},
        {"torque_scale", cfg_.torque_scale},
        {"static_kp_scale", (fstat.state == DeployState::STAND_UP) ? json(fsm_.static_kp_scale()) : json(nullptr)},
        {"bypass_policy_guard", bypass_policy_guard_},
        {"disable_error", dis_err},
        {"micro_passed", std::vector<std::string>(mp.begin(), mp.end())},
        {"active_policy", active_pol},
        {"policy_note", pol_note},
        {"control_hz", round_n(tstat.control_hz, 1)},
        {"policy_hz", round_n(tstat.policy_hz, 1)},
        {"rt_timing", {
            {"last_infer_us", round_n(tstat.last_infer_us, 1)},
            {"ema_infer_us", round_n(tstat.ema_infer_us, 1)},
            {"max_infer_us", round_n(tstat.max_infer_us, 1)},
            {"last_ctrl_us", round_n(tstat.last_ctrl_us, 1)},
            {"ema_ctrl_us", round_n(tstat.ema_ctrl_us, 1)},
            {"max_ctrl_us", round_n(tstat.max_ctrl_us, 1)},
            {"last_can_us", round_n(tstat.last_can_us, 1)},
            {"ema_can_us", round_n(tstat.ema_can_us, 1)},
            {"jitter_us", round_n(tstat.jitter_us, 1)},
            {"max_jitter_us", round_n(tstat.max_jitter_us, 1)},
            {"overrun_count", tstat.overrun_count},
            {"total_ctrl_ticks", tstat.total_ctrl_ticks},
            {"total_policy_ticks", tstat.total_policy_ticks},
        }},
        {"last_estop_latency_ms", has_estop_lat ? json(round_n(estop_lat, 2)) : json(nullptr)},
        {"last_error", last_err},
        {"cmd_vel", {round_n(cmd_vel[0], 3), round_n(cmd_vel[1], 3), round_n(cmd_vel[2], 3)}},
        {"fsm", {
            {"state", deploy_state_name(fstat.state)},
            {"is_armed", fstat.is_armed},
            {"reason", fstat.reason},
            {"pose_name", fstat.pose_name},
            {"stand_progress", fstat.stand_progress},
            {"settle_remaining_s", round_n(fstat.settle_remaining_s, 1)},
            {"auto_enter_rl", fstat.auto_enter_rl},
            {"pose_max_err_deg", round_n(fstat.pose_max_err_deg, 2)},
            {"pose_tol_deg", round_n(fstat.pose_tol_deg, 1)},
            {"rl_blend_progress", round_n(fstat.rl_blend_progress, 3)},
            {"damping_released", fstat.damping_released},
            {"rt_damping_scale", fstat.has_rt_damping_scale ? json(fstat.rt_damping_scale) : json(nullptr)},
            {"micro_step", fsm_ms},
        }},
        {"safety_policy", {
            {"enabled", sstat.enabled},
            {"latched", sstat.latched},
            {"reason", sstat.reason},
            {"stages", sstat.stages},
            {"rows", sp_rows},
        }},
        {"arbiter", {
            {"slew_clamp_count", astat.slew_clamp_count},
            {"mit_reject_count", astat.mit_reject_count},
            {"estop_triggered", astat.estop_triggered},
            {"last_trip_reason", astat.last_trip_reason},
            {"worst_mos_temp_c", round_n(astat.worst_mos_temp_c, 1)},
            {"worst_rotor_temp_c", round_n(astat.worst_rotor_temp_c, 1)},
            {"fault_joints", astat.fault_joints},
        }},
        {"watchdog", {
            {"last_trip_kind", wstat.last_trip_kind},
            {"last_trip_reason", wstat.last_trip_reason},
            {"channels", wd_ch},
            {"disable_on_gamepad_loss", wstat.disable_on_gamepad_loss},
        }},
        {"imu", imu_j},
        {"dm_online", has_snap ? snap.dm_online_count : 0},
        {"servo_online", has_snap ? snap.servo_online_count : 0},
        {"base_z_m", (has_snap && snap.has_base_pos) ? json(round_n(snap.base_pos_w[2], 3)) : json(nullptr)},
        {"contacts_count", has_snap ? snap.contacts_count : 0},
        {"joints", joints_rows},
        {"gamepad", {
            {"connected", gp.connected},
            {"name", gp.name},
            {"battery_percent", gp.battery_percent >= 0 ? json(gp.battery_percent) : json(nullptr)},
            {"axes", gp.axes},
            {"buttons", gp.buttons},
            {"dpad", {
                {"active", dpad_act.empty() ? json(nullptr) : json(dpad_act)},
                {"up", dpad_act == "up"},
                {"down", dpad_act == "down"},
                {"left", dpad_act == "left"},
                {"right", dpad_act == "right"},
            }},
            {"armed", gp_armed},
            {"active", gp_active},
            {"link_healthy", gp_link_ok_},
            {"error", gp.error},
            {"deadzone", round_n(gamepad_ ? gamepad_->mapping().deadzone : 0.12, 3)},
            {"filter_alpha", round_n(gamepad_ ? gamepad_->mapping().filter_alpha : 1.0, 3)},
            {"ramp_seconds", round_n(gamepad_ ? gamepad_->mapping().ramp_seconds : 0.80, 3)},
        }},
    };
    return out.dump();
}

}  // namespace pikachu_rt
