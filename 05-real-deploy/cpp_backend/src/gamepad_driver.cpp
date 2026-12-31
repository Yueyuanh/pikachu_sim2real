#include "pikachu_rt/gamepad_driver.hpp"
#include "pikachu_rt/math_utils.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <errno.h>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <linux/joystick.h>
#include <set>
#include <sys/ioctl.h>
#include <unistd.h>

namespace pikachu_rt {

namespace fs = std::filesystem;

LinuxGamepadDriver::LinuxGamepadDriver(const DriveMappingCpp& mapping) : mapping_(mapping) {}

LinuxGamepadDriver::~LinuxGamepadDriver() { close(); }

void LinuxGamepadDriver::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    axes_.clear();
    buttons_.clear();
    battery_ = -1;
}

void LinuxGamepadDriver::reset_gate() {
    gate_armed_ = false;
    gate_active_ = false;
    filtered_target_ = {0.0, 0.0, 0.0};
    speed_ = {0.0, 0.0, 0.0};
}

void LinuxGamepadDriver::refresh() {
    reset_gate();
    close();
    error_.clear();
    next_probe_s_ = 0.0;
}

void LinuxGamepadDriver::update_tuning(double deadzone, double filter_alpha, double ramp_seconds) {
    if (std::isfinite(deadzone) && deadzone >= 0.0) {
        mapping_.deadzone = std::clamp(deadzone, 0.0, 0.45);
    }
    if (std::isfinite(filter_alpha) && filter_alpha > 0.0) {
        mapping_.filter_alpha = std::clamp(filter_alpha, 0.05, 1.0);
    }
    if (std::isfinite(ramp_seconds) && ramp_seconds > 0.0) {
        mapping_.ramp_seconds = std::clamp(ramp_seconds, 0.05, 5.0);
    }
}

void LinuxGamepadDriver::set_mock_snapshot(const GamepadSnapshotCpp& snap, bool use_mock) {
    use_mock_ = use_mock;
    mock_snap_ = snap;
}

void LinuxGamepadDriver::try_open() {
    std::vector<std::string> candidates;
    std::set<std::string> seen;

    auto add_cand = [&](const fs::path& p) {
        std::error_code ec;
        auto real = fs::canonical(p, ec);
        if (ec) return;
        if (real.filename().string().rfind("js", 0) != 0) return;
        if (seen.insert(real.string()).second) {
            candidates.push_back(p.string());
        }
    };

    std::error_code ec;
    if (fs::is_directory("/dev/input/by-id", ec)) {
        std::vector<fs::path> entries;
        for (const auto& e : fs::directory_iterator("/dev/input/by-id", ec)) {
            std::string fn = e.path().filename().string();
            if (fn.size() > 9 && fn.substr(fn.size() - 9) == "-joystick" &&
                (fn.size() < 15 || fn.substr(fn.size() - 15) != "-event-joystick")) {
                entries.push_back(e.path());
            }
        }
        std::sort(entries.begin(), entries.end());
        for (const auto& p : entries) add_cand(p);
    }
    if (fs::is_directory("/dev/input", ec)) {
        std::vector<fs::path> entries;
        for (const auto& e : fs::directory_iterator("/dev/input", ec)) {
            std::string fn = e.path().filename().string();
            if (fn.rfind("js", 0) == 0) entries.push_back(e.path());
        }
        std::sort(entries.begin(), entries.end());
        for (const auto& p : entries) add_cand(p);
    }

    if (candidates.empty()) {
        error_ = "未检测到手柄接收机";
        return;
    }

    for (const auto& path : candidates) {
        int fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK);
        if (fd < 0) continue;
        uint8_t n_axes = 0, n_btns = 0;
        char name_buf[128]{};
        if (ioctl(fd, JSIOCGAXES, &n_axes) < 0 || ioctl(fd, JSIOCGBUTTONS, &n_btns) < 0) {
            ::close(fd);
            continue;
        }
        if (ioctl(fd, JSIOCGNAME(sizeof(name_buf)), name_buf) < 0) {
            std::strncpy(name_buf, "Gamepad", sizeof(name_buf) - 1);
        }
        if (n_axes < 3 || n_btns < 4) {
            ::close(fd);
            continue;
        }
        fd_ = fd;
        path_ = path;
        name_ = name_buf;
        axes_.assign(n_axes, 0.0f);
        buttons_.assign(n_btns, false);
        error_.clear();
        next_battery_s_ = 0.0;
        return;
    }
    error_ = "未检测到兼容的手柄设备";
}

int LinuxGamepadDriver::read_battery_percent() const {
    if (path_.empty()) return -1;
    std::error_code ec;
    auto real = fs::canonical(path_, ec);
    if (ec) return -1;
    auto sys_dev = fs::canonical(fs::path("/sys/class/input") / real.filename() / "device", ec);
    if (ec) return -1;
    fs::path usb_dev;
    for (fs::path cur = sys_dev; !cur.empty() && cur != cur.root_path(); cur = cur.parent_path()) {
        if (fs::exists(cur / "idVendor", ec) && fs::exists(cur / "idProduct", ec)) {
            usb_dev = cur;
            break;
        }
    }
    if (usb_dev.empty()) return -1;
    for (const auto& entry : fs::directory_iterator("/sys/class/power_supply", ec)) {
        auto sup = fs::canonical(entry.path(), ec);
        if (ec) continue;
        std::string sup_s = sup.string();
        std::string usb_s = usb_dev.string();
        if (sup_s.rfind(usb_s, 0) != 0) continue;
        std::ifstream ft(sup / "type");
        std::string typ;
        if (!(ft >> typ) || typ != "Battery") continue;
        std::ifstream fc(sup / "capacity");
        int cap = -1;
        if (fc >> cap && cap >= 0 && cap <= 100) return cap;
    }
    return -1;
}

GamepadSnapshotCpp LinuxGamepadDriver::poll_raw(double now) {
    if (use_mock_) return mock_snap_;
    if (fd_ < 0) {
        if (now >= next_probe_s_) {
            next_probe_s_ = now + 1.0;
            try_open();
        }
        if (fd_ < 0) {
            GamepadSnapshotCpp s;
            s.connected = false;
            s.error = error_;
            return s;
        }
    }
    struct js_event ev {};
    while (true) {
        ssize_t n = ::read(fd_, &ev, sizeof(ev));
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            close();
            error_ = "手柄读取断开";
            GamepadSnapshotCpp s;
            s.connected = false;
            s.error = error_;
            return s;
        }
        if (n != sizeof(ev)) break;
        uint8_t type = ev.type & ~JS_EVENT_INIT;
        if (type == JS_EVENT_AXIS && ev.number < axes_.size()) {
            axes_[ev.number] = std::clamp(static_cast<float>(ev.value) / 32767.0f, -1.0f, 1.0f);
        } else if (type == JS_EVENT_BUTTON && ev.number < buttons_.size()) {
            buttons_[ev.number] = (ev.value != 0);
        }
    }
    if (now >= next_battery_s_) {
        next_battery_s_ = now + 10.0;
        battery_ = read_battery_percent();
    }
    GamepadSnapshotCpp s;
    s.connected = true;
    s.name = name_;
    s.path = path_;
    s.axes = axes_;
    s.buttons = buttons_;
    s.battery_percent = battery_;
    return s;
}

GamepadCommandCpp LinuxGamepadDriver::poll_command(
    bool enabled, bool blocked, const PostureVelocityLimits& limits, double dt, double now) {
    GamepadCommandCpp out{};
    out.snapshot = poll_raw(now);

    // 1. GamepadActions (LT=8 stop, RT=9 shutdown, LB=6 posture, B=1 reset, RB=7 hold 1.5s startup)
    const auto& btns = out.snapshot.buttons;
    if (!out.snapshot.connected || btns.size() <= 9) {
        prev_buttons_.clear();
        actions_ready_ = false;
        has_rb_started_ = false;
        rb_fired_ = false;
    } else {
        if (prev_buttons_.size() != btns.size()) prev_buttons_.assign(btns.size(), false);
        auto prev = prev_buttons_;
        prev_buttons_ = btns;
        if (btns[8] && !prev[8]) {
            actions_ready_ = false;
            has_rb_started_ = false;
            rb_fired_ = false;
            out.action = "stop";
        } else if (!enabled) {
            actions_ready_ = false;
            has_rb_started_ = false;
            rb_fired_ = false;
        } else if (!actions_ready_) {
            if (!btns[1] && !btns[6] && !btns[7] && !btns[8] && !btns[9]) actions_ready_ = true;
        } else if (btns[9] && !prev[9]) {
            has_rb_started_ = false;
            out.action = "shutdown";
        } else if (btns[6] && !prev[6]) {
            out.action = "posture";
        } else if (btns[1] && !prev[1]) {
            out.action = "reset";
        } else if (btns[7]) {
            if (!has_rb_started_) {
                has_rb_started_ = true;
                rb_started_s_ = now;
            }
            if (!rb_fired_ && (now - rb_started_s_) >= 1.5) {
                rb_fired_ = true;
                out.action = "startup";
            }
        } else {
            has_rb_started_ = false;
            rb_fired_ = false;
        }
    }

    // 2. DriveGate
    if (out.action == "stop") {
        reset_gate();
        out.has_velocity_cmd = true;
        out.velocity_cmd = {0.0f, 0.0f, 0.0f};
        out.armed = gate_armed_;
        out.active = gate_active_;
        return out;
    }

    const auto& m = mapping_;
    int max_axis = std::max({m.forward_axis, m.lateral_axis, m.turn_axis});
    bool valid = out.snapshot.connected && max_axis < static_cast<int>(out.snapshot.axes.size());
    if (!enabled || blocked || !valid) {
        bool was_active = gate_active_;
        reset_gate();
        if (was_active) {
            out.has_velocity_cmd = true;
            out.velocity_cmd = {0.0f, 0.0f, 0.0f};
        }
        out.armed = gate_armed_;
        out.active = gate_active_;
        return out;
    }

    std::array<double, 3> ax{
        -static_cast<double>(out.snapshot.axes[m.forward_axis]),
        -static_cast<double>(out.snapshot.axes[m.lateral_axis]),
        -static_cast<double>(out.snapshot.axes[m.turn_axis]),
    };
    double dz = std::clamp(m.deadzone, 0.0, 0.45);
    double alpha = std::clamp(m.filter_alpha, 0.05, 1.0);
    double eff_alpha = (alpha >= 1.0 || dt <= 0.0) ? 1.0 : (1.0 - std::pow(1.0 - alpha, dt / 0.02));
    bool all_dead = (std::abs(ax[0]) <= dz && std::abs(ax[1]) <= dz && std::abs(ax[2]) <= dz);
    if (!gate_armed_) {
        if (all_dead) gate_armed_ = true;
        out.armed = gate_armed_;
        out.active = gate_active_;
        return out;
    }
    if (!gate_active_ && all_dead) {
        out.armed = gate_armed_;
        out.active = gate_active_;
        return out;
    }
    gate_active_ = true;
    std::array<std::pair<double, double>, 3> lims = {{
        {-limits.vx_rev, limits.vx_fwd},
        {-limits.vy_max, limits.vy_max},
        {-limits.wz_max, limits.wz_max},
    }};
    std::array<double, 3> fracs{m.fraction, m.fraction, m.turn_fraction};
    for (int i = 0; i < 3; ++i) {
        double raw = ax[i];
        double mag = (dz >= 1.0) ? 0.0 : std::max(0.0, (std::abs(raw) - dz) / (1.0 - dz));
        double norm = (raw > 0.0) ? mag : -mag;
        double lo = lims[i].first, hi = lims[i].second;
        double frac = fracs[i];
        double raw_target = frac * ((norm >= 0.0) ? (hi * norm) : (-lo * norm));
        double ft = filtered_target_[i] + eff_alpha * (raw_target - filtered_target_[i]);
        if (raw_target == 0.0 && std::abs(ft) < 1e-4) ft = 0.0;
        filtered_target_[i] = ft;
        double rate = frac * std::max(std::abs(lo), std::abs(hi)) / std::max(0.05, m.ramp_seconds);
        speed_[i] += std::clamp(ft - speed_[i], -rate * dt, rate * dt);
        speed_[i] = std::clamp(speed_[i], lo, hi);
    }
    out.has_velocity_cmd = true;
    out.velocity_cmd = {static_cast<float>(speed_[0]), static_cast<float>(speed_[1]), static_cast<float>(speed_[2])};
    if (speed_[0] == 0.0 && speed_[1] == 0.0 && speed_[2] == 0.0 &&
        filtered_target_[0] == 0.0 && filtered_target_[1] == 0.0 && filtered_target_[2] == 0.0) {
        gate_active_ = false;
    }
    out.armed = gate_armed_;
    out.active = gate_active_;
    return out;
}

}  // namespace pikachu_rt
