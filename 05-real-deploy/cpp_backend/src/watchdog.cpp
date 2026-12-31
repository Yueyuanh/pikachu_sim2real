#include "pikachu_rt/watchdog.hpp"
#include "pikachu_rt/math_utils.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace pikachu_rt {

MultiChannelWatchdog::MultiChannelWatchdog(
    const SafetyConfig& thresholds,
    EstopFn on_estop,
    SoftTripFn on_soft_trip,
    BoolFn is_armed_fn,
    BoolFn is_policy_active_fn,
    DoubleFn arming_started_fn)
    : th_(thresholds),
      on_estop_(std::move(on_estop)),
      on_soft_trip_(std::move(on_soft_trip)),
      is_armed_(std::move(is_armed_fn)),
      is_policy_active_(std::move(is_policy_active_fn)),
      arming_started_(std::move(arming_started_fn)) {
    channels_["control"] = {"control", 0.0, 0.0, th_.control_heartbeat_timeout_ms, "idle", "", 0};
    channels_["policy"] = {"policy", 0.0, 0.0, th_.policy_heartbeat_timeout_ms, "idle", "", 0};
    channels_["can"] = {"can", 0.0, 0.0, th_.can_timeout_ms, "idle", "", 0};
    channels_["imu"] = {"imu", 0.0, 0.0, th_.imu_timeout_ms, "idle", "", 0};
    channels_["servo"] = {"servo", 0.0, 0.0, th_.servo_timeout_ms, "idle", "", 0};
    channels_["gamepad"] = {"gamepad", 0.0, 0.0, th_.gamepad_timeout_ms, "idle", "", 0};
}

MultiChannelWatchdog::~MultiChannelWatchdog() { stop(); }

void MultiChannelWatchdog::start() {
    if (running_.exchange(true)) return;
    thread_ = std::thread(&MultiChannelWatchdog::run_loop, this);
}

void MultiChannelWatchdog::stop() {
    if (!running_.exchange(false)) return;
    if (thread_.joinable()) thread_.join();
}

void MultiChannelWatchdog::reset_latches() {
    std::lock_guard<std::mutex> lk(mtx_);
    estop_latched_ = false;
    last_trip_reason_.clear();
    last_trip_kind_.clear();
    can_drops_ = 0;
}

void MultiChannelWatchdog::kick_control(double now) {
    std::lock_guard<std::mutex> lk(mtx_);
    control_ts_ = now;
}

void MultiChannelWatchdog::kick_policy(double now) {
    std::lock_guard<std::mutex> lk(mtx_);
    policy_ts_ = now;
}

void MultiChannelWatchdog::update_can(bool ok, double max_age_ms, const std::string& worst_joint, double now) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!worst_joint.empty()) can_worst_joint_ = worst_joint;
    if (ok) {
        can_ts_ = now - std::max(0.0, max_age_ms) / 1000.0;
        can_drops_ = 0;
    } else {
        can_drops_ += 1;
    }
}

void MultiChannelWatchdog::update_imu(
    bool connected, const std::array<double, 4>& quat_wxyz, double quat_norm, double sample_ts, double now) {
    std::lock_guard<std::mutex> lk(mtx_);
    bool qfin = std::isfinite(quat_norm) && std::isfinite(sample_ts) && sample_ts > 0.0 && sample_ts <= now;
    for (double v : quat_wxyz) if (!std::isfinite(v)) qfin = false;
    imu_valid_ = connected && qfin;
    if (imu_valid_) {
        imu_ts_ = std::max(imu_ts_, sample_ts);
        imu_norm_err_ = std::abs(quat_norm - 1.0);
    }
}

void MultiChannelWatchdog::update_servo(bool connected, bool required, double now) {
    std::lock_guard<std::mutex> lk(mtx_);
    servo_required_ = required;
    if (connected) servo_ts_ = now;
}

void MultiChannelWatchdog::update_gamepad(bool connected, bool require_gamepad, double now) {
    bool disconnect_trip = false;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        require_gamepad_ = require_gamepad;
        if (connected) {
            gamepad_ts_ = now;
            gamepad_was_connected_ = true;
            gamepad_connected_ = true;
        } else {
            if (gamepad_was_connected_ && gamepad_connected_) {
                disconnect_trip = true;
            }
            gamepad_connected_ = false;
        }
    }
    if (disconnect_trip && th_.disable_on_gamepad_loss && is_armed_()) {
        fire_estop("遥控器/手柄信号突然断开，已第一时间关闭电机使能");
    }
}

void MultiChannelWatchdog::fire_estop(const std::string& reason) {
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (estop_latched_) return;
        estop_latched_ = true;
        last_trip_reason_ = reason;
        last_trip_kind_ = "estop";
    }
    if (on_estop_) on_estop_(reason);
}

void MultiChannelWatchdog::fire_soft_trip(const std::string& reason) {
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (last_trip_reason_.empty()) {
            last_trip_reason_ = reason;
            last_trip_kind_ = "damping";
        }
    }
    if (on_soft_trip_) on_soft_trip_(reason);
}

std::pair<std::string, std::string> MultiChannelWatchdog::check_once(double now) {
    bool armed = is_armed_ ? is_armed_() : false;
    bool pol_active = is_policy_active_ ? is_policy_active_() : false;
    double arming = arming_started_ ? arming_started_() : 0.0;

    std::lock_guard<std::mutex> lk(mtx_);
    if (arming > 0.0 && (now - arming) * 1000.0 > th_.enable_timeout_ms) {
        return {"estop", "电机使能握手超时"};
    }
    if (armed && (control_ts_ <= 0.0 || can_ts_ <= 0.0)) {
        return {"estop", "使能期间缺少控制/CAN 心跳"};
    }
    if (pol_active && (!imu_valid_ || imu_ts_ <= 0.0)) {
        return {"damping", "IMU 原始帧无效或未收到有效数据"};
    }
    if (armed && require_gamepad_ && !gamepad_connected_) {
        return {"estop", "遥控器链路未确认"};
    }

    auto fmt_ms = [](double v) {
        std::ostringstream o;
        o << std::fixed << std::setprecision(0) << v << "ms";
        return o.str();
    };

    // 1. Control loop
    if (control_ts_ > 0.0) {
        double age = std::max(0.0, (now - control_ts_) * 1000.0);
        auto& ch = channels_["control"];
        ch.last_ts = control_ts_;
        ch.age_ms = age;
        if (armed && age > th_.control_heartbeat_timeout_ms) {
            ch.status = "trip";
            ch.detail = "底层主环超时 " + fmt_ms(age);
            last_trip_kind_ = "estop";
            last_trip_reason_ = "底层控制主环卡死 (" + fmt_ms(age) + " > " + fmt_ms(th_.control_heartbeat_timeout_ms) + ")";
            return {last_trip_kind_, last_trip_reason_};
        }
        ch.status = (age <= th_.control_heartbeat_timeout_ms) ? "ok" : "warn";
        ch.detail = (age <= th_.control_heartbeat_timeout_ms) ? "正常" : fmt_ms(age);
    } else {
        channels_["control"].status = "idle";
    }

    // 2. CAN bus
    if (can_ts_ > 0.0 || can_drops_ > 0) {
        double age = (can_ts_ > 0.0) ? std::max(0.0, (now - can_ts_) * 1000.0) : 9999.0;
        auto& ch = channels_["can"];
        ch.last_ts = can_ts_;
        ch.age_ms = age;
        ch.consecutive_drops = can_drops_;
        if (armed && (age > th_.can_timeout_ms || can_drops_ > th_.can_max_consecutive_drops)) {
            ch.status = "trip";
            std::string who = can_worst_joint_.empty() ? "" : ("worst=" + can_worst_joint_ + ", ");
            ch.detail = who + "age=" + fmt_ms(age) + " drops=" + std::to_string(can_drops_);
            last_trip_kind_ = "estop";
            last_trip_reason_ = "CAN 总线超时/丢帧 (" + who + "age=" + fmt_ms(age) + ", drops=" + std::to_string(can_drops_) + ")";
            return {last_trip_kind_, last_trip_reason_};
        }
        ch.status = (age <= th_.can_timeout_ms && can_drops_ == 0) ? "ok" : "warn";
        ch.detail = ((!can_worst_joint_.empty() && age > 20.0) ? (can_worst_joint_ + " ") : "") + "age=" + fmt_ms(age);
    } else {
        channels_["can"].status = "idle";
    }

    // 3. Gamepad
    auto& gp = channels_["gamepad"];
    bool gp_engaged = gamepad_connected_ || gamepad_was_connected_ || require_gamepad_;
    if (gp_engaged && gamepad_ts_ > 0.0) {
        double age = std::max(0.0, (now - gamepad_ts_) * 1000.0);
        gp.last_ts = gamepad_ts_;
        gp.age_ms = age;
        if (armed && th_.disable_on_gamepad_loss &&
            ((gamepad_was_connected_ && !gamepad_connected_) ||
             (gamepad_was_connected_ && age > th_.gamepad_timeout_ms) ||
             (require_gamepad_ && age > th_.gamepad_timeout_ms))) {
            gp.status = "trip";
            gp.detail = "断连/超时 " + fmt_ms(age);
            last_trip_kind_ = "estop";
            last_trip_reason_ = "遥控器信号丢失/超时 (" + fmt_ms(age) + " > " + fmt_ms(th_.gamepad_timeout_ms) + ")";
            return {last_trip_kind_, last_trip_reason_};
        }
        gp.status = (gamepad_connected_ && age <= th_.gamepad_timeout_ms) ? "ok" : "warn";
        gp.detail = gamepad_connected_ ? "在线" : "未连接";
    } else {
        gp.status = "idle";
        gp.detail = "未接入";
    }

    // 4. Policy
    auto& pol = channels_["policy"];
    if (policy_ts_ > 0.0) {
        double age = std::max(0.0, (now - policy_ts_) * 1000.0);
        pol.last_ts = policy_ts_;
        pol.age_ms = age;
        if (pol_active && age > th_.policy_heartbeat_timeout_ms) {
            pol.status = "trip";
            pol.detail = "策略心跳超时 " + fmt_ms(age);
            last_trip_kind_ = "damping";
            last_trip_reason_ = "策略线程心跳超时 (" + fmt_ms(age) + " > " + fmt_ms(th_.policy_heartbeat_timeout_ms) + ")";
            return {last_trip_kind_, last_trip_reason_};
        }
        pol.status = (age <= th_.policy_heartbeat_timeout_ms) ? "ok" : "warn";
        pol.detail = (age <= th_.policy_heartbeat_timeout_ms) ? "正常" : fmt_ms(age);
    } else {
        pol.status = "idle";
    }

    // 5. IMU
    auto& imu = channels_["imu"];
    if (imu_ts_ > 0.0) {
        double age = std::max(0.0, (now - imu_ts_) * 1000.0);
        imu.last_ts = imu_ts_;
        imu.age_ms = age;
        if (pol_active && age > th_.imu_timeout_ms) {
            imu.status = "trip";
            imu.detail = "IMU 超时 " + fmt_ms(age);
            last_trip_kind_ = "damping";
            last_trip_reason_ = "IMU 通信超时 (" + fmt_ms(age) + " > " + fmt_ms(th_.imu_timeout_ms) + ")";
            return {last_trip_kind_, last_trip_reason_};
        }
        if (pol_active && imu_norm_err_ > th_.imu_quat_norm_tol) {
            imu.status = "trip";
            imu.detail = "四元数模长异常";
            last_trip_kind_ = "damping";
            last_trip_reason_ = "IMU 四元数模长异常";
            return {last_trip_kind_, last_trip_reason_};
        }
        imu.status = (age <= th_.imu_timeout_ms) ? "ok" : "warn";
        imu.detail = (age <= th_.imu_timeout_ms) ? "正常" : fmt_ms(age);
    } else {
        imu.status = "idle";
    }

    // 6. Servo
    auto& sv = channels_["servo"];
    if (servo_ts_ > 0.0) {
        double age = std::max(0.0, (now - servo_ts_) * 1000.0);
        sv.last_ts = servo_ts_;
        sv.age_ms = age;
        if (pol_active && servo_required_ && age > th_.servo_timeout_ms) {
            sv.status = "trip";
            sv.detail = "舵机超时 " + fmt_ms(age);
            last_trip_kind_ = "damping";
            last_trip_reason_ = "DSPower 舵机超时 (" + fmt_ms(age) + ")";
            return {last_trip_kind_, last_trip_reason_};
        }
        sv.status = (age <= th_.servo_timeout_ms) ? "ok" : "warn";
        sv.detail = (age <= th_.servo_timeout_ms) ? "正常" : fmt_ms(age);
    } else {
        sv.status = "idle";
    }

    return {"", ""};
}

void MultiChannelWatchdog::run_loop() {
    int64_t next_ns = monotonic_now_ns();
    constexpr int64_t kPeriodNs = 10000000LL;  // 10 ms = 100 Hz
    while (running_.load(std::memory_order_relaxed)) {
        auto [kind, reason] = check_once(monotonic_now_s());
        if (kind == "estop") {
            fire_estop(reason);
        } else if (kind == "damping") {
            fire_soft_trip(reason);
        }
        next_ns += kPeriodNs;
        int64_t now_ns = monotonic_now_ns();
        if (next_ns < now_ns) next_ns = now_ns;
        sleep_until_ns(next_ns);
    }
}

WatchdogStatusSnapshot MultiChannelWatchdog::status() const {
    std::lock_guard<std::mutex> lk(mtx_);
    WatchdogStatusSnapshot s;
    s.last_trip_kind = last_trip_kind_;
    s.last_trip_reason = last_trip_reason_;
    s.disable_on_gamepad_loss = th_.disable_on_gamepad_loss;
    s.channels = channels_;
    return s;
}

}  // namespace pikachu_rt
