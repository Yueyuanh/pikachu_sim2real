#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

namespace pikachu_rt {

static constexpr int kNumJoints = 23;
static constexpr int kNumDmMotors = 20;
static constexpr int kNumServos = 3;

enum class ActuatorKind : uint8_t {
    DM4310 = 0,
    DM4310P = 1,
    DM3507 = 2,
    DSPOWER_SERVO = 3,
};

enum class DeployState : uint8_t {
    IDLE = 0,
    ZERO_CHECK = 1,
    DAMPING = 2,
    STAND_UP = 3,
    RL_POLICY = 4,
    DAMPING_LATCHED = 5,
    E_STOP = 6,
};

inline const char* deploy_state_name(DeployState s) {
    switch (s) {
        case DeployState::IDLE: return "IDLE";
        case DeployState::ZERO_CHECK: return "ZERO_CHECK";
        case DeployState::DAMPING: return "DAMPING";
        case DeployState::STAND_UP: return "STAND_UP";
        case DeployState::RL_POLICY: return "RL_POLICY";
        case DeployState::DAMPING_LATCHED: return "DAMPING_LATCHED";
        case DeployState::E_STOP: return "E_STOP";
    }
    return "IDLE";
}

inline bool deploy_state_is_armed(DeployState s) {
    return s == DeployState::DAMPING || s == DeployState::STAND_UP ||
           s == DeployState::RL_POLICY || s == DeployState::DAMPING_LATCHED;
}

struct MitLimits {
    double p_max = 12.5;
    double v_max = 30.0;
    double t_max = 10.0;
    double kp_min = 0.0;
    double kp_max = 500.0;
    double kd_min = 0.0;
    double kd_max = 5.0;
};

struct JointSpec {
    int real_idx = 0;
    int policy_idx = 0;
    std::string name;
    std::string mjcf_name;
    std::string zh_name;
    std::string group;
    std::string bus;
    int channel = 0;
    ActuatorKind actuator = ActuatorKind::DM4310;
    std::string actuator_name;
    bool is_dm_motor = true;
    bool is_servo = false;
    int tx_id = 0;
    int rx_id = 0;
    int servo_id = 0;
    int direction = 1;
    double motor_zero_rad = 0.0;
    double external_ratio = 1.0;
    double counts_per_turn = 4096.0;
    bool verified_direction = false;
    bool verified_zero = false;
    MitLimits mit_limits;
    double soft_limit_lo = -3.14;
    double soft_limit_hi = 3.14;
    double jnt_range_lo = -3.14;
    double jnt_range_hi = 3.14;
    double default_pos_biped = 0.0;
    double default_pos_crawl = 0.0;
    double default_pos_prone = 0.0;
    double kp_nom = 8.709;
    double kd_nom = 0.554;
    double effort_limit_nm = 10.0;
    double damping_kd = 1.5;
    std::array<double, 3> urdf_axis{0.0, 1.0, 0.0};
    // DSPower calibration
    bool servo_cal_valid = false;
    double servo_anchor_ticks = 2048.0;
    double servo_offset_deg = 0.0;
};

struct BusConfig {
    std::string name;
    std::string serial;
    int device_index = 0;
    std::vector<int> channels;
    bool canfd = false;
    bool brs = false;
    uint32_t can_bitrate = 1000000;
    uint32_t data_bitrate = 5000000;
    bool enable_termination = true;
    bool low_latency = true;
};

struct ImuConfig {
    std::string port = "/dev/usb_imu";
    int baudrate = 921600;
    std::array<double, 3> mount_rpy_deg{0.0, 0.0, 0.0};
};

struct ServoBusConfig {
    std::string port = "/dev/ds_ttl";
    int baudrate = 115200;
    double freq_hz = 50.0;
};

struct SafetyConfig {
    double initial_torque_scale = 1.0;
    double static_kp_scale = 0.5;
    double max_tilt_deg = 55.0;
    double max_joint_pos_err_rad = 1.2;
    double max_target_step_rad = 0.35;
    double max_mos_temp_c = 70.0;
    double max_rotor_temp_c = 80.0;
    int hw_error_estop_threshold = 8;
    double policy_heartbeat_timeout_ms = 80.0;
    double control_heartbeat_timeout_ms = 150.0;
    double enable_timeout_ms = 200.0;
    double disable_timeout_ms = 60.0;
    double firmware_stop_max_ms = 100.0;
    double can_timeout_ms = 150.0;
    int can_max_consecutive_drops = 8;
    double imu_timeout_ms = 120.0;
    double imu_quat_norm_tol = 0.05;
    double servo_timeout_ms = 250.0;
    double gamepad_timeout_ms = 300.0;
    bool disable_on_gamepad_loss = true;
    bool require_deadman = false;
    double stand_up_transition_s = 3.0;
    double rl_blend_in_s = 0.30;
    double damping_release_s = 1.50;
    double damping_protection_scale = 1.5;
    double micro_step_kp = 4.0;
    double micro_step_kd = 0.5;
    double micro_step_max_torque_nm = 1.5;
    double micro_step_amp_deg = 4.0;
    double micro_step_duration_s = 1.5;
    double rl_dm3507_kp_max = 7.0;
    double rl_dm3507_kd_max = 0.35;
};

struct PostureVelocityLimits {
    double vx_fwd = 0.30;
    double vx_rev = 0.20;
    double vy_max = 0.20;
    double wz_max = 0.30;
    double ramp_seconds = 0.80;
};

struct GamepadMotionBindings {
    int dpad_x_axis = 6;
    int dpad_y_axis = 7;
    double dpad_threshold = 0.5;
    std::string biped_up, biped_down, biped_left, biped_right;
    std::string crawl_up, crawl_down, crawl_left, crawl_right;
};

struct DeployModeCaps {
    std::string key = "full";
    bool allow_crawl = true;
    bool allow_biped = true;
    bool allow_down = true;
    bool allow_up = true;
    bool allow_power = true;
    bool allow_motion_crawl = true;
    bool allow_motion_biped = true;
    bool allow_recovery = true;
};

struct DmMotorFeedback {
    double q = 0.0;
    double dq = 0.0;
    double tau = 0.0;
    float t_mos = 0.0f;
    float t_rotor = 0.0f;
    int err = 0;
    bool online = false;
    bool enabled = false;
    double age_ms = 9999.0;
};

struct ServoFeedback {
    int servo_id = 0;
    double q = 0.0;
    double dq = 0.0;
    int raw_ticks = 2048;
    float voltage = 0.0f;
    float temp = 0.0f;
    int status = 0;
    bool torque_enabled = false;
    bool online = false;
    double age_ms = 9999.0;
    bool calibrated = true;
    std::string error;
};

struct ImuFeedback {
    std::array<double, 4> quat_wxyz{1.0, 0.0, 0.0, 0.0};
    std::array<double, 3> gyro_rad_s{0.0, 0.0, 0.0};
    std::array<double, 3> acc_m_s2{0.0, 0.0, 9.81};
    double rate_hz = 0.0;
    bool online = false;
    double age_ms = 9999.0;
};

struct HardwareSnapshot {
    double timestamp_s = 0.0;
    double sim_time_s = 0.0;
    std::array<float, kNumJoints> q_policy{};
    std::array<float, kNumJoints> dq_policy{};
    std::array<float, kNumJoints> tau_policy{};
    std::array<float, kNumJoints> t_mos_policy{};
    std::array<float, kNumJoints> t_rotor_policy{};
    std::array<int32_t, kNumJoints> err_policy{};
    std::array<uint8_t, kNumJoints> online_policy{};
    std::array<DmMotorFeedback, kNumJoints> dm_by_policy{};
    std::array<ServoFeedback, kNumJoints> servo_by_policy{};
    ImuFeedback imu;
    bool has_base_pos = false;
    std::array<double, 3> base_pos_w{0.0, 0.0, 0.225};
    int contacts_count = 0;
    int dm_online_count = 0;
    double dm_max_age_ms = 9999.0;
    int servo_online_count = 0;
    std::string source = "sim";
};

struct MitCommand {
    float kp = 0.0f;
    float kd = 0.0f;
    float q_des = 0.0f;
    float dq_des = 0.0f;
    float tau_ff = 0.0f;
    bool active = false;
};

struct RtTimingStats {
    double control_hz = 0.0;
    double policy_hz = 0.0;
    double last_infer_us = 0.0;
    double ema_infer_us = 0.0;
    double max_infer_us = 0.0;
    double last_ctrl_us = 0.0;
    double ema_ctrl_us = 0.0;
    double max_ctrl_us = 0.0;
    double last_can_us = 0.0;
    double ema_can_us = 0.0;
    double jitter_us = 0.0;
    double max_jitter_us = 0.0;
    uint64_t total_ctrl_ticks = 0;
    uint64_t total_policy_ticks = 0;
    uint64_t overrun_count = 0;
};

struct BlackboxFrame {
    double t_s = 0.0;
    DeployState fsm_state = DeployState::IDLE;
    char active_policy[32]{};
    float q[kNumJoints]{};
    float dq[kNumJoints]{};
    float tau[kNumJoints]{};
    float q_target[kNumJoints]{};
    float kp[kNumJoints]{};
    float kd[kNumJoints]{};
    float dq_target[kNumJoints]{};
    float tau_ff[kNumJoints]{};
    float t_mos[kNumJoints]{};
    float t_rotor[kNumJoints]{};
    int32_t err[kNumJoints]{};
    float data_age_ms[kNumJoints]{};
    double imu_quat_wxyz[4]{1.0, 0.0, 0.0, 0.0};
    double imu_gyro_b[3]{};
    double imu_acc_b[3]{0.0, 0.0, 9.81};
    double imu_age_ms = 0.0;
    float cmd_vel[3]{};
    int32_t servo_ticks[kNumServos]{};
    uint8_t servo_torque[kNumServos]{};
    uint8_t servo_passive = 1;
    uint8_t estop_active = 0;
    char reason[128]{};
};

// BUG-017 helper: exact parity with hardware_io.py motor_state_matches
inline bool motor_state_matches(int err, int tx_id, bool enabled) {
    int hi = tx_id >> 4;
    if (err < 0 || err >= 8) {
        return false;
    }
    if (enabled) {
        return err == 1 || err == (hi | 1);
    }
    return err == 0 || err == hi;
}

}  // namespace pikachu_rt
