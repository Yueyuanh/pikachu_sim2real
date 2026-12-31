#pragma once

#include "pikachu_rt/types.hpp"

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

struct dmcan_context;
struct dmcan_device_handle;
struct dmcan_subscription;

namespace pikachu_rt {

struct MotorRegisters {
    bool valid = false;
    double ctrl_mode = 0.0;
    double pmax = 0.0;
    double vmax = 0.0;
    double tmax = 0.0;
    uint32_t timeout = 0;
    uint32_t sw_ver = 0;
    uint32_t sn = 0;
    bool has_timeout = false;
};

/**
 * Pure C++ dual-adapter USB2CANFD_D driver calling libdmcan.so directly.
 * Zero GIL, zero ctypes overhead, direct C RX callback decoding into per-motor state slots.
 * Hardware redlines:
 *   - open() NEVER enables any motor (sends 0xFD read-only).
 *   - Strict DM3507 vs DM4310/P MIT limits + external_ratio conversion.
 *   - emergency_disable_all() runs both buses in parallel with tx_inhibit latched.
 */
class DmCanTransport {
public:
    DmCanTransport(const std::vector<JointSpec>& policy_joints,
                   const std::vector<BusConfig>& buses,
                   const SafetyConfig& safety);
    ~DmCanTransport();

    void open();
    void close();
    bool is_open() const { return opened_.load(std::memory_order_acquire); }

    void release_inhibit();
    bool is_tx_inhibited() const { return tx_inhibit_.load(std::memory_order_acquire); }

    void refresh_all();
    void collect_dm_feedback(HardwareSnapshot& snap) const;

    std::vector<std::string> enable_motors(const std::vector<std::string>& joint_names);
    void emergency_disable_all(int repeats = 3);
    void clear_faults(const std::vector<std::string>& joint_names);

    // Returns transmit+receive duration in microseconds
    double send_mit_batch(const std::array<MitCommand, kNumJoints>& cmds_by_policy);

    MotorRegisters read_motor_registers(const std::string& joint_name);
    bool is_motor_enabled(const std::string& joint_name) const;

    // Called from libdmcan RX callback thread
    void handle_rx_frame(int bus_idx, uint8_t channel, uint32_t can_id, const uint8_t* payload, uint8_t dlen);

private:
    struct BusHandle {
        BusConfig cfg;
        int bus_idx = 0;
        dmcan_context* ctx = nullptr;
        dmcan_device_handle* dev = nullptr;
        dmcan_subscription* sub = nullptr;
        std::vector<int> enabled_channels;
        std::mutex tx_mtx;
        bool open = false;
        std::vector<int> motor_policy_indices;
    };

    struct MotorSlot {
        JointSpec spec;
        int bus_idx = -1;
        double q_m = 0.0;
        double dq_m = 0.0;
        double tau_m = 0.0;
        float t_mos = 0.0f;
        float t_rotor = 0.0f;
        int err = 0;
        double last_rx_s = 0.0;
        std::map<uint8_t, std::pair<double, double>> param_cache;  // rid -> (val, rx_s)
        std::map<uint8_t, double> param_req_s;
    };

    std::vector<JointSpec> joints_;
    std::vector<BusConfig> bus_cfgs_;
    SafetyConfig safety_;

    std::vector<std::unique_ptr<BusHandle>> buses_;
    std::array<MotorSlot, kNumJoints> slots_;
    std::unordered_map<std::string, int> name_to_policy_;
    // (bus_idx, channel, rx_id) -> policy_idx
    std::map<std::tuple<int, int, uint32_t>, int> rx_lookup_;
    // (bus_idx, channel, tx_id) -> policy_idx
    std::map<std::tuple<int, int, uint32_t>, int> tx_lookup_;

    mutable std::mutex state_mtx_;
    std::mutex can_mtx_;
    std::mutex disable_mtx_;
    std::atomic<bool> opened_{false};
    std::atomic<bool> tx_inhibit_{true};
    std::atomic<bool> enable_active_{false};
    std::set<std::string> enabled_motors_;

    void send_special_raw(BusHandle& bus, uint8_t ch, uint32_t tx_id, uint8_t cmd);
    void send_mit_raw(BusHandle& bus, const MotorSlot& slot, double kp_m, double kd_m,
                      double q_m, double dq_m, double tau_m);
    bool wait_feedback(const std::vector<int>& policy_indices, bool enabled,
                       const std::map<int, double>& requested_at, double timeout_s);
    bool read_param_raw(int policy_idx, uint8_t rid, double& out_val, double timeout_s = 0.08);
};

}  // namespace pikachu_rt
