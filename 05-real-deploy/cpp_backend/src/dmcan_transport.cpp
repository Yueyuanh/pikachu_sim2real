#include "pikachu_rt/dmcan_transport.hpp"
#include "pikachu_rt/math_utils.hpp"
#include "pikachu_rt/safety_arbiter.hpp"

#include <dmcan/dmcan.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <set>
#include <stdexcept>
#include <thread>

namespace pikachu_rt {

namespace {

inline uint16_t float_to_uint(double x, double x_min, double x_max, int bits) {
    double span = x_max - x_min;
    double xc = std::clamp(x, x_min, x_max);
    double max_val = static_cast<double>((1U << bits) - 1U);
    return static_cast<uint16_t>((xc - x_min) * max_val / span);
}

inline double uint_to_float(uint32_t x_int, double x_min, double x_max, int bits) {
    double span = x_max - x_min;
    double max_val = static_cast<double>((1U << bits) - 1U);
    return static_cast<double>(x_int) * span / max_val + x_min;
}

inline bool is_uint32_rid(uint8_t rid) {
    switch (rid) {
        case 7: case 8: case 9: case 10: case 13: case 14: case 15: case 16:
        case 17: case 18: case 19: case 20: case 35: case 36: case 54: case 55: case 56:
            return true;
        default:
            return false;
    }
}

void encode_mit_payload(const MitLimits& lim, double kp, double kd, double q, double dq, double tau, uint8_t out[8]) {
    uint16_t q_u = float_to_uint(q, -lim.p_max, lim.p_max, 16);
    uint16_t dq_u = float_to_uint(dq, -lim.v_max, lim.v_max, 12);
    uint16_t kp_u = float_to_uint(kp, 0.0, 500.0, 12);
    uint16_t kd_u = float_to_uint(kd, 0.0, 5.0, 12);
    uint16_t tau_u = float_to_uint(tau, -lim.t_max, lim.t_max, 12);
    out[0] = static_cast<uint8_t>((q_u >> 8) & 0xFF);
    out[1] = static_cast<uint8_t>(q_u & 0xFF);
    out[2] = static_cast<uint8_t>((dq_u >> 4) & 0xFF);
    out[3] = static_cast<uint8_t>(((dq_u & 0xF) << 4) | ((kp_u >> 8) & 0xF));
    out[4] = static_cast<uint8_t>(kp_u & 0xFF);
    out[5] = static_cast<uint8_t>((kd_u >> 4) & 0xFF);
    out[6] = static_cast<uint8_t>(((kd_u & 0xF) << 4) | ((tau_u >> 8) & 0xF));
    out[7] = static_cast<uint8_t>(tau_u & 0xFF);
}

struct CallbackCtx {
    DmCanTransport* transport = nullptr;
    int bus_idx = 0;
};

void dmcan_rx_trampoline(dmcan_device_handle* /*dev*/, const dmcan_event_t* ev, void* user_data) {
    if (!ev || !user_data) return;
    auto* ctx = static_cast<CallbackCtx*>(user_data);
    if (ev->type == DMCAN_EVENT_RX_FRAME && ev->frame) {
        const dmcan_rx_frame_t* fr = ev->frame;
        ctx->transport->handle_rx_frame(ctx->bus_idx, fr->channel, fr->can_id, fr->payload, fr->dlen);
    }
}

void sleep_us(double us) {
    if (us <= 0.0) return;
    sleep_until_ns(monotonic_now_ns() + static_cast<int64_t>(us * 1e3));
}

}  // namespace

DmCanTransport::DmCanTransport(
    const std::vector<JointSpec>& policy_joints,
    const std::vector<BusConfig>& buses,
    const SafetyConfig& safety)
    : joints_(policy_joints), bus_cfgs_(buses), safety_(safety) {
    std::map<std::string, int> bus_name_to_idx;
    for (size_t i = 0; i < bus_cfgs_.size(); ++i) {
        auto bh = std::make_unique<BusHandle>();
        bh->cfg = bus_cfgs_[i];
        bh->bus_idx = static_cast<int>(i);
        bus_name_to_idx[bh->cfg.name] = static_cast<int>(i);
        buses_.push_back(std::move(bh));
    }

    for (const auto& j : joints_) {
        name_to_policy_[j.name] = j.policy_idx;
        if (!j.is_dm_motor) continue;
        auto& slot = slots_[j.policy_idx];
        slot.spec = j;
        auto bit = bus_name_to_idx.find(j.bus);
        if (bit != bus_name_to_idx.end()) {
            slot.bus_idx = bit->second;
            buses_[bit->second]->motor_policy_indices.push_back(j.policy_idx);
            rx_lookup_[{bit->second, j.channel, static_cast<uint32_t>(j.rx_id)}] = j.policy_idx;
            tx_lookup_[{bit->second, j.channel, static_cast<uint32_t>(j.tx_id)}] = j.policy_idx;
        }
    }
}

DmCanTransport::~DmCanTransport() { close(); }

void DmCanTransport::open() {
    if (opened_.load(std::memory_order_acquire)) return;
    std::lock_guard<std::mutex> lk(can_mtx_);
    if (opened_.load(std::memory_order_acquire)) return;

    dmcan_set_log_level(4);  // error only

    try {
        for (auto& bus : buses_) {
            if (bus->motor_policy_indices.empty()) continue;
            dmcan_context_create(&bus->ctx);
            if (!bus->ctx) {
                throw std::runtime_error("dmcan_context_create 失败: " + bus->cfg.name);
            }
            int count = dmcan_find_devices(bus->ctx);
            if (count <= 0) {
                throw std::runtime_error("未检测到在线达妙 USB2CANFD 设备: " + bus->cfg.name);
            }

            dmcan_device_handle* chosen = nullptr;
            for (int idx = 0; idx < count; ++idx) {
                dmcan_device_handle* h = nullptr;
                if (!dmcan_device_get(bus->ctx, &h, idx) || !h) continue;
                bool present = false;
                if (!dmcan_device_is_present(h, &present) || !present) continue;
                dmcan_device_type_t dtype = UNKNOWN;
                int pid = 0, vid = 0;
                unsigned char* sn_ptr = nullptr;
                dmcan_device_get_info(h, &dtype, &pid, &vid, &sn_ptr);
                std::string sn = sn_ptr ? reinterpret_cast<const char*>(sn_ptr) : "";
                if (!bus->cfg.serial.empty()) {
                    if (sn != bus->cfg.serial) continue;
                } else if (idx != bus->cfg.device_index) {
                    continue;
                }
                chosen = h;
                break;
            }
            if (!chosen) {
                throw std::runtime_error("未找到匹配的 USB2CANFD 设备 (" + bus->cfg.name + " / " + bus->cfg.serial + ")");
            }
            bus->dev = chosen;
            dmcan_device_set_uart_auto_open(chosen, false);

            std::set<int> ch_set(bus->cfg.channels.begin(), bus->cfg.channels.end());
            for (int pidx : bus->motor_policy_indices) ch_set.insert(slots_[pidx].spec.channel);

            uint32_t mask = 0;
            for (int ch : ch_set) mask |= (1u << ch);

            // Callback context lives for bus lifetime (freed on close via raw pointer stored? Better: use static vector)
            auto* cb_ctx = new CallbackCtx{this, bus->bus_idx};
            dmcan_subscribe_config_t sub_cfg{};
            sub_cfg.events = DMCAN_EVENT_RX_FRAME | DMCAN_EVENT_CHANNEL_ERROR;
            sub_cfg.channel_mask = mask;
            sub_cfg.callback = &dmcan_rx_trampoline;
            sub_cfg.user_data = cb_ctx;
            if (!dmcan_device_subscribe(chosen, &sub_cfg, &bus->sub)) {
                delete cb_ctx;
                throw std::runtime_error("dmcan_device_subscribe 失败: " + bus->cfg.name);
            }
            if (!dmcan_device_open(chosen)) {
                throw std::runtime_error("dmcan_device_open 失败: " + bus->cfg.name);
            }
            bus->open = true;

            bool need_settle = false;
            uint32_t data_baud = bus->cfg.canfd ? bus->cfg.data_bitrate : bus->cfg.can_bitrate;
            for (int ch : ch_set) {
                dmcan_channel_can_info_t cur{};
                bool cur_ok = dmcan_device_get_channel_baudrate(chosen, static_cast<uint8_t>(ch), &cur);
                bool matches = cur_ok && cur.canfd == bus->cfg.canfd &&
                               cur.can_baudrate == bus->cfg.can_bitrate &&
                               (!bus->cfg.canfd || cur.canfd_baudrate == data_baud) &&
                               cur.retrans;
                if (!matches) {
                    dmcan_channel_can_info_t info{};
                    info.canfd = bus->cfg.canfd;
                    info.non_iso = false;
                    info.retrans = true;
                    info.can_baudrate = bus->cfg.can_bitrate;
                    info.canfd_baudrate = data_baud;
                    info.can_sp = 0.75f;
                    info.canfd_sp = 0.75f;
                    if (!dmcan_device_set_channel_baudrate(chosen, static_cast<uint8_t>(ch), &info)) {
                        throw std::runtime_error("set_channel_baudrate 失败: " + bus->cfg.name);
                    }
                    need_settle = true;
                }
            }
            if (need_settle) {
                sleep_us(1200000.0);
            }
            for (int ch : ch_set) {
                if (!dmcan_device_enable_channel(chosen, static_cast<uint8_t>(ch))) {
                    throw std::runtime_error("enable_channel 失败: " + bus->cfg.name);
                }
                bus->enabled_channels.push_back(ch);
            }
            if (bus->cfg.enable_termination) {
                uint16_t feats = 0;
                if (dmcan_device_get_module_features(chosen, &feats) && (feats & DMCAN_MODULE_FEATURE_CAN_RES_SW)) {
                    for (int ch : bus->enabled_channels) {
                        dmcan_device_enable_can_res(chosen, static_cast<uint8_t>(ch), true);
                    }
                }
            }
            if (bus->cfg.low_latency) {
                dmcan_device_set_send_profile(chosen, DMCAN_SEND_PROFILE_LOW_LATENCY);
            }

            // Strictly read-only disable (0xFD) on open — NEVER enable!
            for (int pidx : bus->motor_policy_indices) {
                const auto& j = slots_[pidx].spec;
                send_special_raw(*bus, static_cast<uint8_t>(j.channel), static_cast<uint32_t>(j.tx_id), 0xFD);
            }
        }
        opened_.store(true, std::memory_order_release);
    } catch (...) {
        close();
        throw;
    }
}

void DmCanTransport::close() {
    if (opened_.load(std::memory_order_acquire)) {
        try {
            emergency_disable_all(3);
        } catch (...) {
        }
    }
    std::lock_guard<std::mutex> lk(can_mtx_);
    for (auto& bus : buses_) {
        if (bus->dev) {
            if (bus->sub) {
                dmcan_device_unsubscribe(bus->dev, bus->sub);
                bus->sub = nullptr;
            }
            for (int ch : bus->enabled_channels) {
                dmcan_device_disable_channel(bus->dev, static_cast<uint8_t>(ch));
            }
            bus->enabled_channels.clear();
            if (bus->open) {
                dmcan_device_close(bus->dev);
            }
            bus->dev = nullptr;
            bus->open = false;
        }
        if (bus->ctx) {
            dmcan_context_destroy(bus->ctx);
            bus->ctx = nullptr;
        }
    }
    enabled_motors_.clear();
    opened_.store(false, std::memory_order_release);
}

void DmCanTransport::release_inhibit() {
    std::lock_guard<std::mutex> lk(can_mtx_);
    if (!enabled_motors_.empty() || enable_active_.load(std::memory_order_acquire)) {
        throw std::runtime_error("电机使能或失能操作尚未完成");
    }
    tx_inhibit_.store(false, std::memory_order_release);
}

void DmCanTransport::handle_rx_frame(
    int bus_idx, uint8_t channel, uint32_t can_id, const uint8_t* payload, uint8_t dlen) {
    if (!payload || dlen < 6) return;
    double now = monotonic_now_s();

    // Check parameter reply (0x33 read / 0x55 write)
    if (dlen >= 8 && (payload[2] == 0x33 || payload[2] == 0x55)) {
        uint32_t slave_id = static_cast<uint32_t>(payload[0]) | (static_cast<uint32_t>(payload[1]) << 8);
        auto it = tx_lookup_.find({bus_idx, static_cast<int>(channel), slave_id});
        if (it != tx_lookup_.end()) {
            uint8_t rid = payload[3];
            double val = 0.0;
            if (is_uint32_rid(rid)) {
                uint32_t u = static_cast<uint32_t>(payload[4]) |
                             (static_cast<uint32_t>(payload[5]) << 8) |
                             (static_cast<uint32_t>(payload[6]) << 16) |
                             (static_cast<uint32_t>(payload[7]) << 24);
                val = static_cast<double>(u);
            } else {
                float f = 0.0f;
                std::memcpy(&f, payload + 4, sizeof(float));
                val = static_cast<double>(f);
            }
            std::lock_guard<std::mutex> slk(state_mtx_);
            auto& slot = slots_[it->second];
            double req_t = slot.param_req_s.count(rid) ? slot.param_req_s[rid] : 0.0;
            if (now >= req_t) {
                slot.param_cache[rid] = {val, now};
            }
            return;
        }
    }

    auto it = rx_lookup_.find({bus_idx, static_cast<int>(channel), can_id});
    if (it == rx_lookup_.end()) {
        it = tx_lookup_.find({bus_idx, static_cast<int>(channel), static_cast<uint32_t>(payload[0] & 0x0F)});
    }
    if (it == rx_lookup_.end()) return;

    int pidx = it->second;
    const auto& lim = slots_[pidx].spec.mit_limits;
    int err = (payload[0] >> 4) & 0x0F;
    uint32_t q_u = (static_cast<uint32_t>(payload[1]) << 8) | static_cast<uint32_t>(payload[2]);
    uint32_t dq_u = (static_cast<uint32_t>(payload[3]) << 4) | (static_cast<uint32_t>(payload[4]) >> 4);
    uint32_t tau_u = ((static_cast<uint32_t>(payload[4]) & 0x0F) << 8) | static_cast<uint32_t>(payload[5]);
    float t_mos = (dlen > 6) ? static_cast<float>(payload[6]) : 0.0f;
    float t_rot = (dlen > 7) ? static_cast<float>(payload[7]) : 0.0f;

    double q_m = uint_to_float(q_u, -lim.p_max, lim.p_max, 16);
    double dq_m = uint_to_float(dq_u, -lim.v_max, lim.v_max, 12);
    double tau_m = uint_to_float(tau_u, -lim.t_max, lim.t_max, 12);

    std::lock_guard<std::mutex> slk(state_mtx_);
    auto& slot = slots_[pidx];
    slot.q_m = q_m;
    slot.dq_m = dq_m;
    slot.tau_m = tau_m;
    slot.t_mos = t_mos;
    slot.t_rotor = t_rot;
    slot.err = err;
    slot.last_rx_s = now;
}

void DmCanTransport::send_special_raw(BusHandle& bus, uint8_t ch, uint32_t tx_id, uint8_t cmd) {
    if (!bus.open || !bus.dev) return;
    if (cmd != 0xFD && tx_inhibit_.load(std::memory_order_acquire)) {
        throw std::runtime_error("Motion transmission inhibited");
    }
    uint8_t payload[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, cmd};
    std::lock_guard<std::mutex> lk(bus.tx_mtx);
    bool ok = dmcan_device_send_can(bus.dev, ch, tx_id, bus.cfg.canfd, false, false, bus.cfg.brs, 8, payload);
    if (!ok) {
        throw std::runtime_error("dmcan_device_send_can 失败 (" + bus.cfg.name + ")");
    }
}

void DmCanTransport::send_mit_raw(
    BusHandle& bus, const MotorSlot& slot, double kp_m, double kd_m, double q_m, double dq_m, double tau_m) {
    if (!bus.open || !bus.dev) return;
    if (tx_inhibit_.load(std::memory_order_acquire)) {
        throw std::runtime_error("Motion transmission inhibited");
    }
    uint8_t payload[8]{};
    encode_mit_payload(slot.spec.mit_limits, kp_m, kd_m, q_m, dq_m, tau_m, payload);
    std::lock_guard<std::mutex> lk(bus.tx_mtx);
    bool ok = dmcan_device_send_can(
        bus.dev, static_cast<uint8_t>(slot.spec.channel), static_cast<uint32_t>(slot.spec.tx_id),
        bus.cfg.canfd, false, false, bus.cfg.brs, 8, payload);
    if (!ok) {
        throw std::runtime_error("dmcan_device_send_can MIT 失败 (" + slot.spec.name + ")");
    }
}

void DmCanTransport::refresh_all() {
    std::lock_guard<std::mutex> lk(can_mtx_);
    for (auto& bus : buses_) {
        if (!bus->open || !bus->dev) continue;
        std::map<int, std::vector<dmcan_frame_t>> by_ch;
        for (int pidx : bus->motor_policy_indices) {
            const auto& j = slots_[pidx].spec;
            dmcan_frame_t fr{};
            fr.can_id = 0x7FF;
            fr.canfd = bus->cfg.canfd;
            fr.brs = bus->cfg.brs;
            fr.dlen = 8;
            fr.payload[0] = static_cast<uint8_t>(j.tx_id & 0xFF);
            fr.payload[1] = static_cast<uint8_t>((j.tx_id >> 8) & 0xFF);
            fr.payload[2] = 0xCC;
            by_ch[j.channel].push_back(fr);
        }
        std::lock_guard<std::mutex> tlk(bus->tx_mtx);
        for (auto& [ch, frames] : by_ch) {
            if (!frames.empty()) {
                dmcan_device_send_can_batch(
                    bus->dev, static_cast<uint8_t>(ch), frames.data(), static_cast<uint32_t>(frames.size()));
            }
        }
    }
}

void DmCanTransport::collect_dm_feedback(HardwareSnapshot& snap) const {
    double now = monotonic_now_s();
    std::lock_guard<std::mutex> slk(state_mtx_);
    int online_cnt = 0;
    double max_age = 0.0;
    bool any_dm = false;

    for (const auto& j : joints_) {
        if (!j.is_dm_motor) continue;
        any_dm = true;
        int p = j.policy_idx;
        const auto& slot = slots_[p];
        double r = j.external_ratio;
        double q_r = j.direction * (slot.q_m - j.motor_zero_rad) / r;
        double dq_r = j.direction * slot.dq_m / r;
        double tau_r = j.direction * slot.tau_m * r;
        double age_ms = (slot.last_rx_s > 0.0) ? std::max(0.0, (now - slot.last_rx_s) * 1000.0) : 9999.0;
        bool is_on = age_ms < 250.0;
        int hi = j.tx_id >> 4;
        bool ambig = ((hi & 1) != 0) && (slot.err == hi);
        bool en = ambig ? (enabled_motors_.count(j.name) > 0) : motor_state_matches(slot.err, j.tx_id, true);

        DmMotorFeedback mf{};
        mf.q = q_r;
        mf.dq = dq_r;
        mf.tau = tau_r;
        mf.t_mos = slot.t_mos;
        mf.t_rotor = slot.t_rotor;
        mf.err = slot.err;
        mf.online = is_on;
        mf.enabled = en;
        mf.age_ms = age_ms;

        snap.dm_by_policy[p] = mf;
        snap.q_policy[p] = static_cast<float>(q_r);
        snap.dq_policy[p] = static_cast<float>(dq_r);
        snap.tau_policy[p] = static_cast<float>(tau_r);
        snap.t_mos_policy[p] = slot.t_mos;
        snap.t_rotor_policy[p] = slot.t_rotor;
        snap.err_policy[p] = slot.err;
        snap.online_policy[p] = is_on ? 1 : 0;

        if (is_on) online_cnt += 1;
        max_age = std::max(max_age, age_ms);
    }
    snap.dm_online_count = online_cnt;
    snap.dm_max_age_ms = any_dm ? max_age : 9999.0;
}

bool DmCanTransport::wait_feedback(
    const std::vector<int>& policy_indices, bool enabled,
    const std::map<int, double>& requested_at, double timeout_s) {
    double deadline = monotonic_now_s() + std::max(0.005, timeout_s);
    std::set<int> pending(policy_indices.begin(), policy_indices.end());
    while (!pending.empty()) {
        double now = monotonic_now_s();
        {
            std::lock_guard<std::mutex> slk(state_mtx_);
            for (auto it = pending.begin(); it != pending.end();) {
                const auto& slot = slots_[*it];
                double req_t = requested_at.count(*it) ? requested_at.at(*it) : 0.0;
                double age_ms = (slot.last_rx_s > 0.0) ? (now - slot.last_rx_s) * 1000.0 : 9999.0;
                if (slot.last_rx_s >= req_t && age_ms >= 0.0 && age_ms <= safety_.can_timeout_ms &&
                    motor_state_matches(slot.err, slot.spec.tx_id, enabled)) {
                    it = pending.erase(it);
                } else {
                    ++it;
                }
            }
        }
        if (pending.empty()) return true;
        if (monotonic_now_s() >= deadline || (enabled && tx_inhibit_.load(std::memory_order_acquire))) {
            return false;
        }
        sleep_us(200.0);
    }
    return true;
}

std::vector<std::string> DmCanTransport::enable_motors(const std::vector<std::string>& joint_names) {
    if (enable_active_.exchange(true)) {
        throw std::runtime_error("使能请求正在进行");
    }
    struct Guard {
        std::atomic<bool>& flag;
        ~Guard() { flag.store(false, std::memory_order_release); }
    } g{enable_active_};

    std::lock_guard<std::mutex> lk(can_mtx_);
    if (!opened_.load(std::memory_order_acquire)) {
        throw std::runtime_error("实机未连接");
    }
    if (tx_inhibit_.load(std::memory_order_acquire)) {
        throw std::runtime_error("失能锁存未解除");
    }

    std::vector<int> targets;
    if (joint_names.empty()) {
        for (const auto& j : joints_) if (j.is_dm_motor) targets.push_back(j.policy_idx);
    } else {
        for (const auto& n : joint_names) {
            auto it = name_to_policy_.find(n);
            if (it == name_to_policy_.end() || !slots_[it->second].spec.is_dm_motor) {
                throw std::runtime_error("无效使能对象: " + n);
            }
            targets.push_back(it->second);
        }
    }

    // Verify all targets are currently confirmed disabled & fresh
    double now = monotonic_now_s();
    {
        std::lock_guard<std::mutex> slk(state_mtx_);
        for (int pidx : targets) {
            const auto& slot = slots_[pidx];
            double age_ms = (slot.last_rx_s > 0.0) ? (now - slot.last_rx_s) * 1000.0 : 9999.0;
            if (!motor_state_matches(slot.err, slot.spec.tx_id, false) || age_ms > safety_.can_timeout_ms) {
                throw std::runtime_error(slot.spec.name + " 失能状态无法确认");
            }
        }
    }

    std::map<int, double> req_at;
    for (int pidx : targets) {
        if (tx_inhibit_.load(std::memory_order_acquire)) {
            throw std::runtime_error("使能已被急停中断");
        }
        const auto& slot = slots_[pidx];
        auto& bus = *buses_[slot.bus_idx];
        double r = slot.spec.external_ratio;
        double kd_damp_m = slot.spec.damping_kd / (r * r);
        send_mit_raw(bus, slot, 0.0, kd_damp_m, 0.0, 0.0, 0.0);
        if (tx_inhibit_.load(std::memory_order_acquire)) {
            throw std::runtime_error("使能已被急停中断");
        }
        req_at[pidx] = monotonic_now_s();
        send_special_raw(bus, static_cast<uint8_t>(slot.spec.channel), static_cast<uint32_t>(slot.spec.tx_id), 0xFC);
        send_mit_raw(bus, slot, 0.0, kd_damp_m, 0.0, 0.0, 0.0);
        std::lock_guard<std::mutex> slk(state_mtx_);
        enabled_motors_.insert(slot.spec.name);
    }

    if (!wait_feedback(targets, true, req_at, safety_.can_timeout_ms / 1000.0)) {
        throw std::runtime_error("未确认全部电机使能反馈");
    }
    std::lock_guard<std::mutex> slk(state_mtx_);
    return std::vector<std::string>(enabled_motors_.begin(), enabled_motors_.end());
}

void DmCanTransport::emergency_disable_all(int repeats) {
    tx_inhibit_.store(true, std::memory_order_release);
    std::lock_guard<std::mutex> dlk(disable_mtx_);

    int reps = std::clamp(repeats, 1, 3);
    double deadline = monotonic_now_s() + safety_.disable_timeout_ms / 1000.0;
    std::vector<std::string> errors;
    std::mutex err_mtx;
    std::vector<std::thread> workers;

    for (auto& bus : buses_) {
        if (!bus->open || !bus->dev || bus->motor_policy_indices.empty()) continue;
        workers.emplace_back([&, b = bus.get()]() {
            std::map<int, double> req_at;
            std::string send_err;
            for (int r = 0; r < reps; ++r) {
                for (int pidx : b->motor_policy_indices) {
                    const auto& j = slots_[pidx].spec;
                    try {
                        req_at[pidx] = monotonic_now_s();
                        send_special_raw(*b, static_cast<uint8_t>(j.channel), static_cast<uint32_t>(j.tx_id), 0xFD);
                    } catch (const std::exception& e) {
                        if (send_err.empty()) send_err = e.what();
                    }
                }
            }
            if (opened_.load(std::memory_order_acquire)) {
                double rem = std::max(0.005, deadline - monotonic_now_s() - 0.003);
                if (!wait_feedback(b->motor_policy_indices, false, req_at, rem)) {
                    std::lock_guard<std::mutex> elk(err_mtx);
                    errors.push_back(b->cfg.name + ": 失能反馈未全部确认");
                }
            }
            if (!send_err.empty()) {
                std::lock_guard<std::mutex> elk(err_mtx);
                errors.push_back(b->cfg.name + ": " + send_err);
            }
        });
    }
    for (auto& w : workers) if (w.joinable()) w.join();

    if (!errors.empty()) {
        std::string msg = "失能未确认，请立即使用物理急停！";
        for (size_t i = 0; i < errors.size(); ++i) {
            if (i > 0) msg += " / ";
            msg += errors[i];
        }
        throw std::runtime_error(msg);
    }
    std::lock_guard<std::mutex> slk(state_mtx_);
    enabled_motors_.clear();
}

void DmCanTransport::clear_faults(const std::vector<std::string>& joint_names) {
    std::lock_guard<std::mutex> lk(can_mtx_);
    std::vector<int> targets;
    if (joint_names.empty()) {
        for (const auto& j : joints_) if (j.is_dm_motor) targets.push_back(j.policy_idx);
    } else {
        for (const auto& n : joint_names) {
            auto it = name_to_policy_.find(n);
            if (it != name_to_policy_.end() && slots_[it->second].spec.is_dm_motor) targets.push_back(it->second);
        }
    }
    for (int pidx : targets) {
        const auto& slot = slots_[pidx];
        auto& bus = *buses_[slot.bus_idx];
        if (!bus.open || !bus.dev) continue;
        uint8_t payload[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};
        std::lock_guard<std::mutex> tlk(bus.tx_mtx);
        dmcan_device_send_can(bus.dev, static_cast<uint8_t>(slot.spec.channel),
                              static_cast<uint32_t>(slot.spec.tx_id), bus.cfg.canfd, false, false, bus.cfg.brs, 8, payload);
    }
}

double DmCanTransport::send_mit_batch(const std::array<MitCommand, kNumJoints>& cmds_by_policy) {
    int64_t t0_ns = monotonic_now_ns();
    // Pre-validate all MIT limits before taking bus lock
    for (const auto& j : joints_) {
        if (!j.is_dm_motor || !cmds_by_policy[j.policy_idx].active) continue;
        const auto& c = cmds_by_policy[j.policy_idx];
        std::string err = SafetyArbiter::validate_mit_limits(j, c.kp, c.kd, c.q_des, c.dq_des, c.tau_ff);
        if (!err.empty()) throw std::runtime_error(err);
    }

    std::lock_guard<std::mutex> lk(can_mtx_);
    if (tx_inhibit_.load(std::memory_order_acquire)) {
        throw std::runtime_error("实机已失能");
    }
    bool any_enabled = false;
    {
        std::lock_guard<std::mutex> slk(state_mtx_);
        any_enabled = !enabled_motors_.empty();
    }
    if (!any_enabled) {
        throw std::runtime_error("实机已失能");
    }

    // Build per-(bus, channel) batches and submit cleanly
    for (auto& bus : buses_) {
        if (!bus->open || !bus->dev) continue;
        if (tx_inhibit_.load(std::memory_order_acquire)) {
            throw std::runtime_error("急停中断控制帧");
        }
        std::map<int, std::vector<dmcan_frame_t>> by_ch;
        {
            std::lock_guard<std::mutex> slk(state_mtx_);
            for (int pidx : bus->motor_policy_indices) {
                const auto& slot = slots_[pidx];
                const auto& j = slot.spec;
                bool is_en = enabled_motors_.count(j.name) > 0;
                const auto& c = cmds_by_policy[pidx];
                if (is_en && c.active) {
                    if (!motor_state_matches(slot.err, j.tx_id, true)) {
                        throw std::runtime_error(j.name + " 运行中丢失使能反馈");
                    }
                    double r = j.external_ratio;
                    double r2 = r * r;
                    double q_m = j.motor_zero_rad + j.direction * static_cast<double>(c.q_des) * r;
                    double dq_m = j.direction * static_cast<double>(c.dq_des) * r;
                    double tau_m = j.direction * static_cast<double>(c.tau_ff) / r;
                    double kp_m = static_cast<double>(c.kp) / r2;
                    double kd_m = static_cast<double>(c.kd) / r2;
                    dmcan_frame_t fr{};
                    fr.can_id = static_cast<uint32_t>(j.tx_id);
                    fr.canfd = bus->cfg.canfd;
                    fr.brs = bus->cfg.brs;
                    fr.dlen = 8;
                    encode_mit_payload(j.mit_limits, kp_m, kd_m, q_m, dq_m, tau_m, fr.payload);
                    by_ch[j.channel].push_back(fr);
                } else {
                    // Refresh idle motor status
                    dmcan_frame_t fr{};
                    fr.can_id = 0x7FF;
                    fr.canfd = bus->cfg.canfd;
                    fr.brs = bus->cfg.brs;
                    fr.dlen = 8;
                    fr.payload[0] = static_cast<uint8_t>(j.tx_id & 0xFF);
                    fr.payload[1] = static_cast<uint8_t>((j.tx_id >> 8) & 0xFF);
                    fr.payload[2] = 0xCC;
                    by_ch[j.channel].push_back(fr);
                }
            }
        }
        std::lock_guard<std::mutex> tlk(bus->tx_mtx);
        for (auto& [ch, frames] : by_ch) {
            if (!frames.empty()) {
                if (tx_inhibit_.load(std::memory_order_acquire)) {
                    throw std::runtime_error("急停中断控制帧");
                }
                if (!dmcan_device_send_can_batch(
                        bus->dev, static_cast<uint8_t>(ch), frames.data(), static_cast<uint32_t>(frames.size()))) {
                    throw std::runtime_error("send_can_batch 失败 (" + bus->cfg.name + ")");
                }
            }
        }
    }

    return static_cast<double>(monotonic_now_ns() - t0_ns) * 1e-3;
}

bool DmCanTransport::read_param_raw(int policy_idx, uint8_t rid, double& out_val, double timeout_s) {
    auto& slot = slots_[policy_idx];
    if (slot.bus_idx < 0) return false;
    auto& bus = *buses_[slot.bus_idx];
    if (!bus.open || !bus.dev) return false;

    uint8_t payload[8] = {
        static_cast<uint8_t>(slot.spec.tx_id & 0xFF),
        static_cast<uint8_t>((slot.spec.tx_id >> 8) & 0xFF),
        0x33, rid, 0, 0, 0, 0
    };
    for (int attempt = 0; attempt < 2; ++attempt) {
        double req_t = monotonic_now_s();
        {
            std::lock_guard<std::mutex> slk(state_mtx_);
            slot.param_cache.erase(rid);
            slot.param_req_s[rid] = req_t;
        }
        {
            std::lock_guard<std::mutex> tlk(bus.tx_mtx);
            dmcan_device_send_can(bus.dev, static_cast<uint8_t>(slot.spec.channel), 0x7FF,
                                  bus.cfg.canfd, false, false, bus.cfg.brs, 8, payload);
        }
        double deadline = monotonic_now_s() + timeout_s;
        while (monotonic_now_s() < deadline) {
            {
                std::lock_guard<std::mutex> slk(state_mtx_);
                auto it = slot.param_cache.find(rid);
                if (it != slot.param_cache.end() && it->second.second >= req_t) {
                    out_val = it->second.first;
                    return true;
                }
            }
            sleep_us(300.0);
        }
    }
    return false;
}

MotorRegisters DmCanTransport::read_motor_registers(const std::string& joint_name) {
    MotorRegisters r{};
    auto it = name_to_policy_.find(joint_name);
    if (it == name_to_policy_.end()) return r;
    std::lock_guard<std::mutex> lk(can_mtx_);
    double v = 0.0;
    if (read_param_raw(it->second, 10, v)) { r.ctrl_mode = v; r.valid = true; }
    if (read_param_raw(it->second, 21, v)) r.pmax = v;
    if (read_param_raw(it->second, 22, v)) r.vmax = v;
    if (read_param_raw(it->second, 23, v)) r.tmax = v;
    if (read_param_raw(it->second, 9, v)) { r.timeout = static_cast<uint32_t>(v); r.has_timeout = true; }
    if (read_param_raw(it->second, 14, v)) r.sw_ver = static_cast<uint32_t>(v);
    if (read_param_raw(it->second, 15, v)) r.sn = static_cast<uint32_t>(v);
    return r;
}

bool DmCanTransport::is_motor_enabled(const std::string& joint_name) const {
    std::lock_guard<std::mutex> slk(state_mtx_);
    return enabled_motors_.count(joint_name) > 0;
}

}  // namespace pikachu_rt
