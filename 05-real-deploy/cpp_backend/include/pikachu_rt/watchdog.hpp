#pragma once

#include "pikachu_rt/types.hpp"

#include <atomic>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>

namespace pikachu_rt {

struct ChannelHealth {
    std::string name;
    double last_ts = 0.0;
    double age_ms = 0.0;
    double timeout_ms = 100.0;
    std::string status = "idle";
    std::string detail;
    int consecutive_drops = 0;
};

struct WatchdogStatusSnapshot {
    std::string last_trip_kind;
    std::string last_trip_reason;
    bool disable_on_gamepad_loss = true;
    std::map<std::string, ChannelHealth> channels;
};

class MultiChannelWatchdog {
public:
    using EstopFn = std::function<void(const std::string&)>;
    using SoftTripFn = std::function<void(const std::string&)>;
    using BoolFn = std::function<bool()>;
    using DoubleFn = std::function<double()>;

    MultiChannelWatchdog(
        const SafetyConfig& thresholds,
        EstopFn on_estop,
        SoftTripFn on_soft_trip,
        BoolFn is_armed_fn,
        BoolFn is_policy_active_fn,
        DoubleFn arming_started_fn);
    ~MultiChannelWatchdog();

    void start();
    void stop();
    void reset_latches();

    void kick_control(double now);
    void kick_policy(double now);
    void update_can(bool ok, double max_age_ms, const std::string& worst_joint, double now);
    void update_imu(bool connected, const std::array<double, 4>& quat_wxyz, double quat_norm,
                    double sample_ts, double now);
    void update_servo(bool connected, bool required, double now);
    void update_gamepad(bool connected, bool require_gamepad, double now);

    std::pair<std::string, std::string> check_once(double now);
    WatchdogStatusSnapshot status() const;

private:
    SafetyConfig th_;
    EstopFn on_estop_;
    SoftTripFn on_soft_trip_;
    BoolFn is_armed_;
    BoolFn is_policy_active_;
    DoubleFn arming_started_;

    mutable std::mutex mtx_;
    std::atomic<bool> running_{false};
    std::thread thread_;

    double control_ts_ = 0.0;
    double policy_ts_ = 0.0;
    double can_ts_ = 0.0;
    int can_drops_ = 0;
    std::string can_worst_joint_;
    double imu_ts_ = 0.0;
    bool imu_valid_ = false;
    double imu_norm_err_ = 0.0;
    double servo_ts_ = 0.0;
    bool servo_required_ = false;
    double gamepad_ts_ = 0.0;
    bool gamepad_was_connected_ = false;
    bool gamepad_connected_ = false;
    bool require_gamepad_ = false;
    std::string last_trip_reason_;
    std::string last_trip_kind_;
    bool estop_latched_ = false;

    std::map<std::string, ChannelHealth> channels_;

    void fire_estop(const std::string& reason);
    void fire_soft_trip(const std::string& reason);
    void run_loop();
};

}  // namespace pikachu_rt
