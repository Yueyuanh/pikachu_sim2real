#pragma once

#include "pikachu_rt/types.hpp"

#include <atomic>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace pikachu_rt {

/**
 * Pure C++ POSIX serial DSPower v4.01 half-duplex TTL bus driver (/dev/ds_ttl @ 115200 bps).
 * Runs dedicated background worker thread so UART latency NEVER stalls the 200-500 Hz CAN loop.
 */
class DspowerServoDriver {
public:
    DspowerServoDriver(const std::vector<JointSpec>& servo_joints,
                       const ServoBusConfig& bus_cfg,
                       const SafetyConfig& safety);
    ~DspowerServoDriver();

    void open();
    void close();
    bool is_open() const { return fd_ >= 0; }

    void set_tx_inhibit(bool inhibited) { tx_inhibit_.store(inhibited, std::memory_order_release); }
    void collect_servo_feedback(HardwareSnapshot& snap) const;

    void send_targets(const std::array<double, kNumJoints>& targets_by_policy,
                      const std::array<bool, kNumJoints>& has_target,
                      int runtime_ms);
    void set_torque(const std::vector<int>& servo_ids, bool enabled);
    void request_off_async();
    void force_servos_off();

    double servo_angle_rad(const JointSpec& j, int ticks, std::string& err_out) const;
    int servo_rad_to_ticks(const JointSpec& j, double q_rad) const;

private:
    std::vector<JointSpec> joints_;
    ServoBusConfig bus_cfg_;
    SafetyConfig safety_;
    int fd_ = -1;

    std::atomic<bool> running_{false};
    std::atomic<bool> tx_inhibit_{true};
    std::atomic<bool> emergency_busy_{false};
    std::thread thread_;

    std::mutex io_mtx_;
    mutable std::mutex state_mtx_;
    std::mutex cmd_mtx_;

    std::map<std::string, ServoFeedback> states_;
    std::map<std::string, double> rx_ts_;

    bool cmd_enabled_ = false;
    bool pending_disable_ = false;
    std::set<int> cmd_ids_;
    std::map<std::string, double> cmd_targets_rad_;
    int cmd_runtime_ms_ = 80;
    uint64_t poll_cycle_ = 0;

    static std::vector<uint8_t> build_packet(uint8_t sid, uint8_t op, const std::vector<uint8_t>& params);
    bool send_raw(const std::vector<uint8_t>& frame);
    bool query_raw(uint8_t sid, uint8_t addr, uint8_t size, uint8_t& status_out, std::vector<uint8_t>& data_out);
    void worker_loop();
};

}  // namespace pikachu_rt
