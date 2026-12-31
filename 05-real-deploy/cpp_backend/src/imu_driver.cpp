#include "pikachu_rt/imu_driver.hpp"

#include <cmath>
#include <cstring>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace pikachu_rt {

namespace {

speed_t to_baud(int baud) {
    switch (baud) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        case 921600: return B921600;
        default: return B921600;
    }
}

// CRC16-CCITT (XMODEM, poly 0x1021, matching Python binascii.crc_hqx)
uint16_t crc16_hqx(const uint8_t* data, size_t len, uint16_t crc = 0) {
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000) crc = static_cast<uint16_t>((crc << 1) ^ 0x1021);
            else crc = static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

inline uint16_t read_u16_le(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline uint32_t read_u32_le(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

inline float read_f32_le(const uint8_t* p) {
    float v = 0.0f;
    std::memcpy(&v, p, sizeof(float));
    return v;
}

}  // namespace

HipnucImuDriver::HipnucImuDriver(const ImuConfig& cfg, bool zero_yaw_on_connect)
    : cfg_(cfg), zero_yaw_on_connect_(zero_yaw_on_connect), mount_rpy_deg_(cfg.mount_rpy_deg) {
    q_mount_ = euler_rpy_to_quat(
        deg2rad(mount_rpy_deg_[0]), deg2rad(mount_rpy_deg_[1]), deg2rad(mount_rpy_deg_[2]));
}

HipnucImuDriver::~HipnucImuDriver() { stop(); }

bool HipnucImuDriver::start() {
    if (running_.load(std::memory_order_acquire)) return true;
    int fd = ::open(cfg_.port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        std::lock_guard<std::mutex> lk(mtx_);
        latest_.online = false;
        last_error_ = "无法打开 IMU 串口 " + cfg_.port;
        return false;
    }
    struct termios attrs {};
    if (tcgetattr(fd, &attrs) != 0) {
        ::close(fd);
        return false;
    }
    attrs.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
    attrs.c_oflag &= ~OPOST;
    attrs.c_cflag &= ~(CSIZE | PARENB);
    attrs.c_cflag |= (CS8 | CLOCAL | CREAD);
    attrs.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    speed_t spd = to_baud(cfg_.baudrate);
    cfsetispeed(&attrs, spd);
    cfsetospeed(&attrs, spd);
    attrs.c_cc[VMIN] = 0;
    attrs.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &attrs) != 0) {
        ::close(fd);
        return false;
    }
    tcflush(fd, TCIFLUSH);

    fd_ = fd;
    running_.store(true, std::memory_order_release);
    thread_ = std::thread(&HipnucImuDriver::run_loop, this);
    return true;
}

void HipnucImuDriver::stop() {
    running_.store(false, std::memory_order_release);
    if (thread_.joinable()) thread_.join();
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    std::lock_guard<std::mutex> lk(mtx_);
    latest_.online = false;
}

void HipnucImuDriver::set_mount_rpy_deg(double roll_deg, double pitch_deg, double yaw_deg) {
    std::lock_guard<std::mutex> lk(mtx_);
    mount_rpy_deg_ = {roll_deg, pitch_deg, yaw_deg};
    q_mount_ = euler_rpy_to_quat(deg2rad(roll_deg), deg2rad(pitch_deg), deg2rad(yaw_deg));
}

void HipnucImuDriver::zero_yaw() {
    std::lock_guard<std::mutex> lk(mtx_);
    Quatd q_body = quat_mul(raw_quat_wxyz_, q_mount_);
    Vec3d rpy = quat_to_euler_rpy(q_body);
    yaw_offset_rad_ = rpy[2];
    yaw_initialized_ = true;
}

ImuFeedback HipnucImuDriver::get_latest() const {
    std::lock_guard<std::mutex> lk(mtx_);
    ImuFeedback out = latest_;
    double now = monotonic_now_s();
    out.age_ms = (latest_ts_s_ > 0.0) ? std::max(0.0, (now - latest_ts_s_) * 1000.0) : 9999.0;
    out.online = latest_.online && out.age_ms < 250.0;
    return out;
}

bool HipnucImuDriver::transform_sample(
    const Quatd& q_raw_in, const Vec3d& gyro_raw, const Vec3d& acc_raw,
    Quatd& q_b, Vec3d& gyro_b, Vec3d& acc_b) {
    for (double v : q_raw_in) if (!std::isfinite(v)) return false;
    for (double v : gyro_raw) if (!std::isfinite(v)) return false;
    for (double v : acc_raw) if (!std::isfinite(v)) return false;
    if (std::abs(quat_norm(q_raw_in) - 1.0) > 0.05) return false;

    Quatd q_raw = quat_normalize(q_raw_in);
    raw_quat_wxyz_ = q_raw;
    Quatd q_body_abs = quat_normalize(quat_mul(q_raw, q_mount_));
    if (zero_yaw_on_connect_ && !yaw_initialized_) {
        Vec3d rpy0 = quat_to_euler_rpy(q_body_abs);
        yaw_offset_rad_ = rpy0[2];
        yaw_initialized_ = true;
    }
    Quatd q_yaw_inv = euler_rpy_to_quat(0.0, 0.0, -yaw_offset_rad_);
    q_b = quat_normalize(quat_mul(q_yaw_inv, q_body_abs));
    Quatd q_m_inv = quat_inv(q_mount_);
    gyro_b = quat_apply(q_m_inv, gyro_raw);
    acc_b = quat_apply(q_m_inv, acc_raw);
    return true;
}

void HipnucImuDriver::run_loop() {
    std::vector<uint8_t> buf;
    buf.reserve(2048);
    uint8_t rx[512];

    double rate_t0 = monotonic_now_s();
    int rate_cnt = 0;
    double rate_hz = 0.0;
    bool has_dev_time = false;
    uint32_t last_dev_time = 0;

    while (running_.load(std::memory_order_acquire) && fd_ >= 0) {
        struct pollfd pfd {};
        pfd.fd = fd_;
        pfd.events = POLLIN;
        int pr = ::poll(&pfd, 1, 50);
        if (pr <= 0) continue;

        ssize_t n = ::read(fd_, rx, sizeof(rx));
        if (n <= 0) {
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) continue;
            std::lock_guard<std::mutex> lk(mtx_);
            latest_.online = false;
            last_error_ = "IMU 读取中断";
            break;
        }
        buf.insert(buf.end(), rx, rx + n);
        double now = monotonic_now_s();

        // Parse HiPNUC 0x5A 0xA5 binary frames (tag 0x91 = HI91)
        size_t pos = 0;
        while (buf.size() - pos >= 8) {
            // Find sync header 0x5A 0xA5
            size_t sync = pos;
            bool found = false;
            while (sync + 1 < buf.size()) {
                if (buf[sync] == 0x5A && buf[sync + 1] == 0xA5) {
                    found = true;
                    break;
                }
                ++sync;
            }
            if (!found) {
                pos = (buf.back() == 0x5A) ? (buf.size() - 1) : buf.size();
                break;
            }
            pos = sync;
            if (buf.size() - pos < 6) break;
            uint16_t plen = read_u16_le(&buf[pos + 2]);
            uint16_t crc_rx = read_u16_le(&buf[pos + 4]);
            if (plen > 512) {
                pos += 2;
                continue;
            }
            size_t total = 6 + static_cast<size_t>(plen);
            if (buf.size() - pos < total) break;

            uint16_t crc_calc = crc16_hqx(&buf[pos + 6], plen, crc16_hqx(&buf[pos], 4, 0));
            if (crc_calc != crc_rx) {
                pos += 2;
                continue;
            }

            const uint8_t* payload = &buf[pos + 6];
            pos += total;

            if (plen >= 76 && payload[0] == 0x91) {
                uint32_t dev_time_ms = read_u32_le(payload + 8);
                if (has_dev_time && dev_time_ms == last_dev_time) {
                    continue;  // Ignore replayed frame
                }
                has_dev_time = true;
                last_dev_time = dev_time_ms;

                Vec3d acc_raw{
                    static_cast<double>(read_f32_le(payload + 12)) * 9.8,
                    static_cast<double>(read_f32_le(payload + 16)) * 9.8,
                    static_cast<double>(read_f32_le(payload + 20)) * 9.8,
                };
                Vec3d gyro_raw{
                    deg2rad(static_cast<double>(read_f32_le(payload + 24))),
                    deg2rad(static_cast<double>(read_f32_le(payload + 28))),
                    deg2rad(static_cast<double>(read_f32_le(payload + 32))),
                };
                Quatd q_raw{
                    static_cast<double>(read_f32_le(payload + 60)),
                    static_cast<double>(read_f32_le(payload + 64)),
                    static_cast<double>(read_f32_le(payload + 68)),
                    static_cast<double>(read_f32_le(payload + 72)),
                };

                rate_cnt += 1;
                double dt_r = now - rate_t0;
                if (dt_r >= 0.5) {
                    rate_hz = static_cast<double>(rate_cnt) / dt_r;
                    rate_t0 = now;
                    rate_cnt = 0;
                }

                std::lock_guard<std::mutex> lk(mtx_);
                Quatd q_b{};
                Vec3d gyro_b{}, acc_b{};
                if (transform_sample(q_raw, gyro_raw, acc_raw, q_b, gyro_b, acc_b)) {
                    latest_.quat_wxyz = q_b;
                    latest_.gyro_rad_s = gyro_b;
                    latest_.acc_m_s2 = acc_b;
                    latest_.rate_hz = rate_hz;
                    latest_.online = true;
                    latest_.age_ms = 0.0;
                    latest_ts_s_ = now;
                    last_error_.clear();
                }
            }
        }
        if (pos > 0) {
            buf.erase(buf.begin(), buf.begin() + static_cast<ptrdiff_t>(pos));
        }
    }
}

}  // namespace pikachu_rt
