#pragma once

#include "pikachu_rt/math_utils.hpp"
#include "pikachu_rt/types.hpp"

#include <atomic>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace pikachu_rt {

/**
 * Pure C++ POSIX serial HiPNUC HI13/HI91 IMU reader (921600 bps, 500 Hz, 0x5A 0xA5 CRC16-CCITT).
 * Zero GIL, zero pyserial dependency, mount_rpy_deg & zero_yaw() support.
 */
class HipnucImuDriver {
public:
    explicit HipnucImuDriver(const ImuConfig& cfg, bool zero_yaw_on_connect = true);
    ~HipnucImuDriver();

    bool start();
    void stop();

    void set_mount_rpy_deg(double roll_deg, double pitch_deg, double yaw_deg);
    void zero_yaw();
    ImuFeedback get_latest() const;

private:
    ImuConfig cfg_;
    bool zero_yaw_on_connect_ = true;
    int fd_ = -1;
    std::atomic<bool> running_{false};
    std::thread thread_;

    mutable std::mutex mtx_;
    std::array<double, 3> mount_rpy_deg_{0.0, 0.0, 0.0};
    Quatd q_mount_{1.0, 0.0, 0.0, 0.0};
    double yaw_offset_rad_ = 0.0;
    bool yaw_initialized_ = false;
    Quatd raw_quat_wxyz_{1.0, 0.0, 0.0, 0.0};

    ImuFeedback latest_{};
    double latest_ts_s_ = 0.0;
    std::string last_error_;

    void run_loop();
    bool transform_sample(const Quatd& q_raw, const Vec3d& gyro_raw, const Vec3d& acc_raw,
                          Quatd& q_b, Vec3d& gyro_b, Vec3d& acc_b);
};

}  // namespace pikachu_rt
