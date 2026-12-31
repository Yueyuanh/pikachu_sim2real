#pragma once

#include "pikachu_rt/dmcan_transport.hpp"
#include "pikachu_rt/gamepad_driver.hpp"
#include "pikachu_rt/imu_driver.hpp"
#include "pikachu_rt/policy_stack.hpp"
#include "pikachu_rt/safety_arbiter.hpp"
#include "pikachu_rt/servo_driver.hpp"
#include "pikachu_rt/state_machine.hpp"
#include "pikachu_rt/types.hpp"
#include "pikachu_rt/watchdog.hpp"

#include <atomic>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace pikachu_rt {

struct EngineConfig {
    std::string target = "sim";  // "real" | "sim" | "twin"
    bool real_limits = false;
    bool enable_gamepad = true;
    bool mask_tail = false;
    double policy_freq_hz = 50.0;
    double low_level_freq_hz = 200.0;
    double servo_freq_hz = 50.0;
    std::string deploy_mode = "full";
    std::string servo_mode = "full";
    double torque_scale = 1.0;
    double biped_reverse_mps = 0.20;
    bool auto_flush_on_estop = true;

    std::vector<JointSpec> joints_real_order;
    std::vector<JointSpec> joints_policy_order;
    std::vector<BusConfig> buses;
    ImuConfig imu_cfg;
    ServoBusConfig servo_bus_cfg;
    SafetyConfig safety;
    PostureVelocityLimits vel_biped;
    PostureVelocityLimits vel_crawl;
    GamepadMotionBindings motion_bindings;
    DriveMappingCpp gamepad_mapping;
};

// Optional callbacks for sim / twin targets (unused when target == "real")
struct SimTransportBridge {
    std::function<HardwareSnapshot()> read_snapshot;
    std::function<HardwareSnapshot(const std::array<MitCommand, kNumJoints>&,
                                   const std::array<double, kNumJoints>&,
                                   const std::array<bool, kNumJoints>&,
                                   const std::string& servo_mode,
                                   int servo_runtime_ms,
                                   int substeps)> send_mit_batch;
    std::function<void(const std::vector<std::string>&)> enable_motors;
    std::function<HardwareSnapshot(int repeats)> disable_all;
    std::function<void(bool enabled)> set_servo_torque;
    std::function<HardwareSnapshot(const std::string& posture)> reset_sim;
};

struct LogEventCpp {
    std::string level;
    std::string source;
    std::string message;
};

/**
 * Unified C++ Real-Time Deployment Engine.
 * - Real hardware mode: 100% pure C++ (libdmcan.so + POSIX IMU + POSIX DSPower + Linux Gamepad
 *   + CLOCK_MONOTONIC TIMER_ABSTIME 200-500 Hz loop + 50 Hz AVX2 MLP inference + 100 Hz C++ Watchdog).
 * - Sim/Twin mode: runs exact same C++ inference/FSM/Arbiter/Watchdog with SimTransportBridge.
 */
class RtDeployEngine {
public:
    RtDeployEngine(const EngineConfig& cfg,
                   std::shared_ptr<BundleDataCpp> bundle,
                   SimTransportBridge sim_bridge = SimTransportBridge{});
    ~RtDeployEngine();

    // Lifecycle
    HardwareSnapshot open();
    void start_loops();
    void stop();
    bool is_open() const { return is_open_.load(std::memory_order_acquire); }
    bool is_started() const { return started_.load(std::memory_order_acquire); }
    bool is_real_hardware() const { return is_real_; }

    // Safety & operator heartbeat
    void operator_heartbeat();
    void set_blackbox_healthy(bool healthy);
    double emergency_stop(const std::string& reason);
    void clear_estop();
    void validate_feedback(const HardwareSnapshot& snap, bool require_disabled = false) const;

    // Operator actions
    void enter_damping();
    struct StandUpResult {
        std::string pose_name;
        double duration_s = 0.0;
        bool auto_enter_rl = false;
    };
    StandUpResult enter_stand_up(
        const std::string& pose_name,
        double duration_s,
        bool auto_enter_rl,
        double pose_tol_deg,
        bool static_test,
        bool slow_pd_mode);
    std::string enter_rl_policy(bool require_static_pose, const std::string& posture_req);
    MicroStepTask start_micro_step(const std::string& joint_name);
    HardwareSnapshot reset_simulation(const std::string& posture);

    void set_deploy_mode(const std::string& mode);
    void set_servo_mode(const std::string& mode);
    void set_bypass_policy_guard(bool enabled);
    void set_manual_cmd_vel(float vx, float vy, float wz);
    void walk_briefly(bool reverse);
    void request_posture_switch(const std::string& posture);
    std::string toggle_posture_switch();
    SkillInfoCpp trigger_motion(const std::string& skill_spec, const std::string& source);
    bool stop_motion(const std::string& source);
    std::string trigger_power(const std::string& command, const std::string& source);
    std::string trigger_recovery(const std::string& source);

    void set_velocity_limits(const PostureVelocityLimits& biped, const PostureVelocityLimits& crawl);
    void update_gamepad_tuning(double deadzone, double filter_alpha, double ramp_seconds);
    GamepadSnapshotCpp refresh_gamepad();
    void set_imu_mount_rpy_deg(double r, double p, double y);
    void zero_imu_yaw();
    void set_servo_torque(bool enabled);
    void clear_faults();
    MotorRegisters read_motor_registers(const std::string& joint_name);

    // Deterministic single step (used by RT thread and headless tests)
    PolicyStepOutput step_policy_once(const HardwareSnapshot* snap_override = nullptr,
                                      const std::array<float, 3>* cmd_override = nullptr);
    HardwareSnapshot step_control_once(int substeps = 1, bool sync_policy = true, double now_override = -1.0);

    // Telemetry & blackbox drain (called by Web UI / recorder off the RT path)
    HardwareSnapshot latest_snapshot() const;
    std::string telemetry_json() const;
    std::vector<BlackboxFrame> drain_blackbox_frames(size_t max_frames = 512);
    std::vector<LogEventCpp> drain_log_events(size_t max_events = 128);
    RtTimingStats timing_stats() const;
    DeployState fsm_state() const;
    std::string disable_error() const;
    std::string last_error() const;
    std::set<std::string> micro_passed() const;
    void clear_micro_passed();

    static DeployModeCaps deploy_mode_caps(const std::string& mode);

private:
    EngineConfig cfg_;
    std::shared_ptr<BundleDataCpp> bundle_;
    SimTransportBridge sim_bridge_;
    bool is_real_ = false;

    std::unique_ptr<DmCanTransport> dm_can_;
    std::unique_ptr<HipnucImuDriver> imu_;
    std::unique_ptr<DspowerServoDriver> servo_;
    std::unique_ptr<LinuxGamepadDriver> gamepad_;

    PolicyStack policy_;
    DeployStateMachine fsm_;
    SafetyArbiter arbiter_;
    std::unique_ptr<MultiChannelWatchdog> watchdog_;

    mutable std::recursive_mutex state_mtx_;
    mutable std::mutex policy_mtx_;
    std::mutex arming_mtx_;
    mutable std::mutex bb_mtx_;
    mutable std::mutex log_mtx_;

    std::atomic<bool> is_open_{false};
    std::atomic<bool> started_{false};
    std::atomic<bool> stop_flag_{false};
    std::atomic<bool> motors_may_be_enabled_{false};
    std::atomic<bool> blackbox_healthy_{true};
    std::atomic<double> arming_started_s_{0.0};
    std::atomic<double> operator_ts_s_{0.0};
    std::atomic<int> stop_count_{0};
    std::atomic<int> stop_in_progress_{0};

    std::thread control_thread_;

    HardwareSnapshot latest_snap_{};
    bool has_latest_snap_ = false;
    std::array<float, kNumJoints> policy_target_q_{};
    float policy_kp_scale_ = 1.0f;
    float policy_kd_scale_ = 1.0f;
    int policy_step_index_ = 0;
    int policy_decimation_ = 4;
    int policy_tick_counter_ = 0;

    std::array<float, 3> manual_cmd_vel_{0.0f, 0.0f, 0.0f};
    std::array<float, 3> active_cmd_vel_{0.0f, 0.0f, 0.0f};
    double walk_until_s_ = 0.0;
    bool bypass_policy_guard_ = false;
    bool sim_suspended_ = false;

    std::array<float, kNumJoints> last_q_target_sent_{};
    std::array<std::array<float, 4>, kNumJoints> last_command_{};  // kp, kd, dq, tau_ff

    GamepadSnapshotCpp last_gp_snap_{};
    bool last_gp_armed_ = false;
    bool last_gp_active_ = false;
    bool gp_link_ok_ = false;
    bool gp_prev_a_ = false, gp_a_armed_ = false;
    double gp_a_pressed_at_ = -1.0;
    bool gp_prev_y_ = false, gp_y_armed_ = false;
    double gp_y_pressed_at_ = -1.0;
    bool gp_prev_x_ = false, gp_x_ready_ = false;
    bool gp_prev_b_ = false, gp_b_ready_ = false;
    std::string gp_prev_dpad_;
    bool gp_dpad_ready_ = false;

    std::vector<int> dm_policy_indices_;
    std::vector<int> servo_policy_indices_;
    std::vector<int> unmounted_tail_indices_;
    std::set<std::string> micro_passed_;

    bool has_estop_latency_ = false;
    double last_estop_latency_ms_ = 0.0;
    std::string disable_error_;
    std::string last_error_;

    RtTimingStats timing_{};
    double ctrl_hz_win_t_ = 0.0;
    int ctrl_hz_ticks_ = 0;
    double pol_hz_win_t_ = 0.0;
    int pol_hz_ticks_ = 0;
    double last_can_warn_ts_ = 0.0;
    double last_soft_bypass_log_ts_ = 0.0;

    std::deque<BlackboxFrame> bb_queue_;
    static constexpr size_t kMaxBbQueue = 4096;
    std::deque<LogEventCpp> log_queue_;
    static constexpr size_t kMaxLogQueue = 512;

    void push_log(const std::string& level, const std::string& source, const std::string& msg);
    void push_bb_frame(const BlackboxFrame& fr);
    HardwareSnapshot collect_real_snapshot();
    HardwareSnapshot read_transport_snapshot();
    void handle_watchdog_estop(const std::string& reason);
    void handle_watchdog_damping(const std::string& reason);
    bool deadman_held(bool allow_rt = false) const;
    void check_generation(int gen) const;
    int guard_motion(const std::string& action);
    void enable_hw(int gen, const std::vector<std::string>& names, bool enable_servos);
    bool poll_rb_short_button(const GamepadSnapshotCpp& gp, double now, int btn_idx,
                              bool& prev, double& pressed_at, bool& armed);
    bool poll_x_toggle(const GamepadSnapshotCpp& gp);
    bool poll_b_toggle(const GamepadSnapshotCpp& gp);
    std::string read_dpad_dir(const GamepadSnapshotCpp& gp) const;
    std::string poll_dpad(const GamepadSnapshotCpp& gp);
    bool try_enter_rl_from_gamepad(const std::string& posture);
    void control_loop_thread();
};

}  // namespace pikachu_rt
