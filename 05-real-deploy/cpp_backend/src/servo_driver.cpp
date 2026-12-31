#include "pikachu_rt/servo_driver.hpp"
#include "pikachu_rt/math_utils.hpp"

#include <algorithm>
#include <cmath>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace pikachu_rt {

namespace {

constexpr double kServoWriteAckWaitS = 0.008;

speed_t to_baud_servo(int baud) {
    switch (baud) {
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        case 921600: return B921600;
        case 1000000: return B1000000;
        default: return B115200;
    }
}

void sleep_ms(double ms) {
    if (ms <= 0.0) return;
    sleep_until_ns(monotonic_now_ns() + static_cast<int64_t>(ms * 1e6));
}

}  // namespace

DspowerServoDriver::DspowerServoDriver(
    const std::vector<JointSpec>& servo_joints,
    const ServoBusConfig& bus_cfg,
    const SafetyConfig& safety)
    : joints_(servo_joints), bus_cfg_(bus_cfg), safety_(safety) {
    for (const auto& j : joints_) {
        ServoFeedback sf;
        sf.servo_id = j.servo_id;
        sf.calibrated = j.servo_cal_valid;
        states_[j.name] = sf;
    }
}

DspowerServoDriver::~DspowerServoDriver() { close(); }

std::vector<uint8_t> DspowerServoDriver::build_packet(
    uint8_t sid, uint8_t op, const std::vector<uint8_t>& params) {
    std::vector<uint8_t> pkt;
    pkt.reserve(6 + params.size());
    pkt.push_back(0xFF);
    pkt.push_back(0xFF);
    uint8_t len = static_cast<uint8_t>(params.size() + 2);
    pkt.push_back(sid);
    pkt.push_back(len);
    pkt.push_back(op);
    uint32_t sum = sid + len + op;
    for (uint8_t b : params) {
        pkt.push_back(b);
        sum += b;
    }
    pkt.push_back(static_cast<uint8_t>((~sum) & 0xFF));
    return pkt;
}

void DspowerServoDriver::open() {
    if (fd_ >= 0) return;
    int fd = ::open(bus_cfg_.port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        throw std::runtime_error("无法打开舵机串口 " + bus_cfg_.port);
    }
    ioctl(fd, TIOCEXCL);
    struct termios attrs {};
    if (tcgetattr(fd, &attrs) != 0) {
        ::close(fd);
        throw std::runtime_error("tcgetattr 失败: " + bus_cfg_.port);
    }
    attrs.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
    attrs.c_oflag &= ~OPOST;
    attrs.c_cflag &= ~(CSIZE | PARENB);
    attrs.c_cflag |= (CS8 | CLOCAL | CREAD);
    attrs.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    speed_t spd = to_baud_servo(bus_cfg_.baudrate);
    cfsetispeed(&attrs, spd);
    cfsetospeed(&attrs, spd);
    attrs.c_cc[VMIN] = 0;
    attrs.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &attrs) != 0) {
        ::close(fd);
        throw std::runtime_error("tcsetattr 失败: " + bus_cfg_.port);
    }
    tcflush(fd, TCIOFLUSH);
    fd_ = fd;
    sleep_ms(20.0);  // CH340 half-duplex settle
    force_servos_off();
    running_.store(true, std::memory_order_release);
    thread_ = std::thread(&DspowerServoDriver::worker_loop, this);
}

void DspowerServoDriver::close() {
    running_.store(false, std::memory_order_release);
    if (thread_.joinable()) thread_.join();
    if (fd_ >= 0) {
        try {
            force_servos_off();
        } catch (...) {
        }
        ::close(fd_);
        fd_ = -1;
    }
}

bool DspowerServoDriver::send_raw(const std::vector<uint8_t>& frame) {
    if (fd_ < 0) return false;
    tcflush(fd_, TCIFLUSH);
    size_t written = 0;
    double deadline = monotonic_now_s() + 0.05;
    while (written < frame.size()) {
        ssize_t n = ::write(fd_, frame.data() + written, frame.size() - written);
        if (n > 0) {
            written += static_cast<size_t>(n);
        } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            if (monotonic_now_s() >= deadline) return false;
            sleep_ms(0.2);
        } else {
            return false;
        }
    }
    tcdrain(fd_);
    return true;
}

bool DspowerServoDriver::query_raw(
    uint8_t sid, uint8_t addr, uint8_t size, uint8_t& status_out, std::vector<uint8_t>& data_out) {
    auto req = build_packet(sid, 0x02, {addr, size});
    if (!send_raw(req)) return false;

    double deadline = monotonic_now_s() + 0.05;
    std::vector<uint8_t> buf;
    buf.reserve(32);

    auto read_byte = [&](uint8_t& b) -> bool {
        while (true) {
            double rem = deadline - monotonic_now_s();
            if (rem <= 0.0) return false;
            struct pollfd pfd {};
            pfd.fd = fd_;
            pfd.events = POLLIN;
            int pr = ::poll(&pfd, 1, std::max(1, static_cast<int>(rem * 1000.0)));
            if (pr <= 0) continue;
            ssize_t n = ::read(fd_, &b, 1);
            if (n == 1) return true;
        }
    };

    // Sync to 0xFF 0xF5 skipping half-duplex echo of request
    bool synced = false;
    while (monotonic_now_s() < deadline) {
        uint8_t b = 0;
        if (!read_byte(b)) break;
        buf.push_back(b);
        if (buf == req) {
            buf.clear();
            continue;
        }
        bool prefix = (buf.size() <= req.size() && std::equal(buf.begin(), buf.end(), req.begin()));
        if (prefix) continue;
        if (buf.size() >= 2 && buf[buf.size() - 2] == 0xFF && buf[buf.size() - 1] == 0xF5) {
            synced = true;
            break;
        }
    }
    if (!synced) return false;

    std::vector<uint8_t> reply;
    reply.reserve(static_cast<size_t>(size) + 6);
    reply.push_back(0xFF);
    reply.push_back(0xF5);
    for (int i = 0; i < static_cast<int>(size) + 4; ++i) {
        uint8_t b = 0;
        if (!read_byte(b)) return false;
        reply.push_back(b);
    }
    if (reply[2] != sid || reply[3] != static_cast<uint8_t>(size + 2)) return false;
    uint32_t sum = 0;
    for (size_t i = 2; i < reply.size(); ++i) sum += reply[i];
    if ((sum & 0xFF) != 0xFF) return false;

    status_out = reply[4];
    data_out.assign(reply.begin() + 5, reply.end() - 1);
    return true;
}

double DspowerServoDriver::servo_angle_rad(const JointSpec& j, int ticks, std::string& err_out) const {
    if (!j.servo_cal_valid || j.servo_anchor_ticks < 0.0 || j.servo_anchor_ticks > 4095.0 ||
        !std::isfinite(j.servo_offset_deg) || ticks < 0 || ticks > 4095) {
        err_out = j.name + " 缺少有效舵机零位标定";
        return 0.0;
    }
    err_out.clear();
    return deg2rad(j.servo_offset_deg + j.direction * (ticks - j.servo_anchor_ticks) * 360.0 / j.counts_per_turn);
}

int DspowerServoDriver::servo_rad_to_ticks(const JointSpec& j, double q_rad) const {
    if (!j.servo_cal_valid || !std::isfinite(q_rad)) {
        throw std::runtime_error(j.name + " 缺少有效舵机零位标定或目标无效");
    }
    double qc = std::clamp(q_rad, j.jnt_range_lo, j.jnt_range_hi);
    double ticks = std::round(
        j.servo_anchor_ticks + j.direction * (rad2deg(qc) - j.servo_offset_deg) * j.counts_per_turn / 360.0);
    return std::clamp(static_cast<int>(ticks), 0, 4095);
}

void DspowerServoDriver::request_off_async() {
    std::lock_guard<std::mutex> lk(cmd_mtx_);
    cmd_enabled_ = false;
    cmd_targets_rad_.clear();
    cmd_ids_.clear();
    pending_disable_ = true;
}

void DspowerServoDriver::force_servos_off() {
    {
        std::lock_guard<std::mutex> lk(cmd_mtx_);
        cmd_enabled_ = false;
        cmd_targets_rad_.clear();
        cmd_ids_.clear();
        pending_disable_ = false;
    }
    if (fd_ < 0) return;
    emergency_busy_.store(true, std::memory_order_release);
    std::vector<std::string> failed;
    {
        std::lock_guard<std::mutex> lk(io_mtx_);
        for (const auto& j : joints_) {
            bool ok = false;
            for (int attempt = 0; attempt < 2; ++attempt) {
                auto pkt = build_packet(static_cast<uint8_t>(j.servo_id), 0x03, {0x28, 0x00});
                if (send_raw(pkt)) {
                    sleep_ms(kServoWriteAckWaitS * 1000.0);
                    uint8_t st = 0;
                    std::vector<uint8_t> dat;
                    if (query_raw(static_cast<uint8_t>(j.servo_id), 0x28, 1, st, dat) &&
                        st == 0 && dat.size() == 1 && dat[0] == 0) {
                        ok = true;
                        break;
                    }
                }
                sleep_ms(5.0);
            }
            if (!ok) failed.push_back(j.name);
        }
    }
    emergency_busy_.store(false, std::memory_order_release);
    if (!failed.empty()) {
        std::string msg = "舵机关扭矩发送失败: ";
        for (size_t i = 0; i < failed.size(); ++i) {
            if (i > 0) msg += ", ";
            msg += failed[i];
        }
        throw std::runtime_error(msg);
    }
}

void DspowerServoDriver::set_torque(const std::vector<int>& servo_ids, bool enabled) {
    if (!enabled) {
        force_servos_off();
        return;
    }
    if (tx_inhibit_.load(std::memory_order_acquire)) {
        throw std::runtime_error("急停锁存中，禁止使能舵机");
    }
    std::set<int> wanted(servo_ids.begin(), servo_ids.end());
    std::vector<JointSpec> targets;
    for (const auto& j : joints_) {
        if (wanted.empty() || wanted.count(j.servo_id)) {
            servo_rad_to_ticks(j, 0.0);
            targets.push_back(j);
        }
    }
    if (fd_ >= 0) {
        std::vector<std::string> failed;
        {
            std::lock_guard<std::mutex> lk(io_mtx_);
            for (const auto& j : targets) {
                bool ok = false;
                for (int attempt = 0; attempt < 2; ++attempt) {
                    auto pkt = build_packet(static_cast<uint8_t>(j.servo_id), 0x03, {0x28, 0x01});
                    if (send_raw(pkt)) {
                        sleep_ms(kServoWriteAckWaitS * 1000.0);
                        uint8_t st = 0;
                        std::vector<uint8_t> dat;
                        if (query_raw(static_cast<uint8_t>(j.servo_id), 0x28, 1, st, dat) &&
                            st == 0 && dat.size() == 1 && dat[0] == 1) {
                            ok = true;
                            break;
                        }
                    }
                    sleep_ms(5.0);
                }
                if (!ok) failed.push_back(j.name);
            }
        }
        if (!failed.empty()) {
            try { force_servos_off(); } catch (...) {}
            throw std::runtime_error("舵机使能确认失败");
        }
    }

    double now = monotonic_now_s();
    std::map<std::string, double> seed;
    {
        std::lock_guard<std::mutex> lk(state_mtx_);
        for (const auto& j : targets) {
            seed[j.name] = states_[j.name].q;
            states_[j.name].torque_enabled = true;
            if (fd_ >= 0) {
                rx_ts_[j.name] = now;
                states_[j.name].online = true;
                states_[j.name].age_ms = 0.0;
            }
        }
    }
    std::lock_guard<std::mutex> lk(cmd_mtx_);
    cmd_ids_.clear();
    for (const auto& j : targets) cmd_ids_.insert(j.servo_id);
    cmd_targets_rad_ = std::move(seed);
    cmd_runtime_ms_ = 80;
    cmd_enabled_ = true;
    pending_disable_ = false;
}

void DspowerServoDriver::send_targets(
    const std::array<double, kNumJoints>& targets_by_policy,
    const std::array<bool, kNumJoints>& has_target,
    int runtime_ms) {
    if (tx_inhibit_.load(std::memory_order_acquire)) {
        throw std::runtime_error("急停锁存中，禁止下发舵机位置");
    }
    std::lock_guard<std::mutex> lk(cmd_mtx_);
    for (const auto& j : joints_) {
        if (!has_target[j.policy_idx]) continue;
        servo_rad_to_ticks(j, targets_by_policy[j.policy_idx]);
        cmd_targets_rad_[j.name] = targets_by_policy[j.policy_idx];
    }
    cmd_runtime_ms_ = std::clamp(runtime_ms, 0, 5000);
}

void DspowerServoDriver::collect_servo_feedback(HardwareSnapshot& snap) const {
    double now = monotonic_now_s();
    std::lock_guard<std::mutex> lk(state_mtx_);
    int online_cnt = 0;
    for (const auto& j : joints_) {
        auto it = states_.find(j.name);
        ServoFeedback sf = (it != states_.end()) ? it->second : ServoFeedback{};
        auto tit = rx_ts_.find(j.name);
        double age = (tit != rx_ts_.end() && tit->second > 0.0) ? std::max(0.0, (now - tit->second) * 1000.0) : 9999.0;
        sf.age_ms = age;
        sf.online = sf.online && (age <= safety_.servo_timeout_ms);
        if (sf.online) online_cnt += 1;
        int p = j.policy_idx;
        snap.servo_by_policy[p] = sf;
        snap.q_policy[p] = static_cast<float>(sf.q);
        snap.dq_policy[p] = static_cast<float>(sf.dq);
        snap.tau_policy[p] = 0.0f;
        snap.t_mos_policy[p] = sf.temp;
        snap.err_policy[p] = sf.status;
        snap.online_policy[p] = sf.online ? 1 : 0;
    }
    snap.servo_online_count = online_cnt;
}

void DspowerServoDriver::worker_loop() {
    double period = 1.0 / std::max(1.0, bus_cfg_.freq_hz);
    while (running_.load(std::memory_order_acquire)) {
        double t0 = monotonic_now_s();
        bool pend_dis = false;
        bool cmd_en = false;
        std::set<int> ids;
        std::map<std::string, double> targets;
        int rt_ms = 80;
        {
            std::lock_guard<std::mutex> lk(cmd_mtx_);
            pend_dis = pending_disable_;
            cmd_en = cmd_enabled_ && !tx_inhibit_.load(std::memory_order_acquire);
            if (cmd_en) {
                ids = cmd_ids_;
                targets = cmd_targets_rad_;
                rt_ms = cmd_runtime_ms_;
            }
        }
        if (pend_dis && !emergency_busy_.load(std::memory_order_acquire)) {
            {
                std::lock_guard<std::mutex> lk(cmd_mtx_);
                pending_disable_ = false;
            }
            try { force_servos_off(); } catch (...) {}
            cmd_en = false;
            targets.clear();
        }
        poll_cycle_ += 1;
        bool full_diag = (!cmd_en) || (poll_cycle_ % 10 == 1);

        for (const auto& j : joints_) {
            if (!running_.load(std::memory_order_acquire) || emergency_busy_.load(std::memory_order_acquire)) break;
            uint8_t sid = static_cast<uint8_t>(j.servo_id);
            bool ok = false;
            try {
                if (cmd_en && ids.count(j.servo_id) && targets.count(j.name) &&
                    !tx_inhibit_.load(std::memory_order_acquire) && !emergency_busy_.load(std::memory_order_acquire)) {
                    int ticks = servo_rad_to_ticks(j, targets[j.name]);
                    std::vector<uint8_t> params = {
                        0x2A,
                        static_cast<uint8_t>((ticks >> 8) & 0xFF),
                        static_cast<uint8_t>(ticks & 0xFF),
                        static_cast<uint8_t>((rt_ms >> 8) & 0xFF),
                        static_cast<uint8_t>(rt_ms & 0xFF),
                    };
                    auto frame = build_packet(sid, 0x03, params);
                    std::lock_guard<std::mutex> iolk(io_mtx_);
                    send_raw(frame);
                    sleep_ms(kServoWriteAckWaitS * 1000.0);
                }
                if (!running_.load(std::memory_order_acquire) || emergency_busy_.load(std::memory_order_acquire)) break;

                uint8_t st = 0;
                std::vector<uint8_t> pos_b;
                {
                    std::lock_guard<std::mutex> iolk(io_mtx_);
                    ok = query_raw(sid, 0x38, 2, st, pos_b) && pos_b.size() == 2;
                }
                if (ok) {
                    float volt = 0.0f, temp = 0.0f;
                    bool torque_en = false;
                    {
                        std::lock_guard<std::mutex> slk(state_mtx_);
                        volt = states_[j.name].voltage;
                        temp = states_[j.name].temp;
                        torque_en = states_[j.name].torque_enabled;
                    }
                    if (full_diag && !emergency_busy_.load(std::memory_order_acquire)) {
                        uint8_t vst = 0, tst = 0, tqst = 0;
                        std::vector<uint8_t> vb, tb, tqb;
                        std::lock_guard<std::mutex> iolk(io_mtx_);
                        if (query_raw(sid, 0x3E, 1, vst, vb) && vb.size() == 1 &&
                            query_raw(sid, 0x3F, 1, tst, tb) && tb.size() == 1 &&
                            query_raw(sid, 0x28, 1, tqst, tqb) && tqb.size() == 1) {
                            st |= vst | tst | tqst;
                            volt = static_cast<float>(vb[0]) / 10.0f;
                            temp = static_cast<float>(tb[0]);
                            torque_en = (tqb[0] != 0);
                        }
                    }
                    int ticks = (static_cast<int>(pos_b[0]) << 8) | static_cast<int>(pos_b[1]);
                    std::string cal_err;
                    double q_rad = servo_angle_rad(j, ticks, cal_err);
                    double now = monotonic_now_s();
                    std::lock_guard<std::mutex> slk(state_mtx_);
                    auto& prev = states_[j.name];
                    double prev_t = rx_ts_.count(j.name) ? rx_ts_[j.name] : t0;
                    double dt = std::max(1e-3, now - prev_t);
                    double dq = prev.online ? ((q_rad - prev.q) / dt) : 0.0;
                    rx_ts_[j.name] = now;
                    prev.servo_id = j.servo_id;
                    prev.q = q_rad;
                    prev.dq = dq;
                    prev.raw_ticks = ticks;
                    prev.voltage = volt;
                    prev.temp = temp;
                    prev.status = static_cast<int>(st);
                    prev.torque_enabled = torque_en;
                    prev.online = true;
                    prev.age_ms = 0.0;
                    prev.calibrated = cal_err.empty();
                    prev.error = cal_err;
                }
            } catch (...) {
                ok = false;
            }
            if (!ok) {
                std::lock_guard<std::mutex> slk(state_mtx_);
                states_[j.name].online = false;
                states_[j.name].age_ms = std::min(9999.0, states_[j.name].age_ms + period * 1000.0);
            }
        }
        double rem = period - (monotonic_now_s() - t0);
        if (rem > 0.0 && running_.load(std::memory_order_acquire)) {
            sleep_ms(rem * 1000.0);
        }
    }
}

}  // namespace pikachu_rt
