#include "pikachu_rt/c_api.h"
#include "pikachu_rt/math_utils.hpp"
#include "pikachu_rt/rt_engine.hpp"

#include <nlohmann/json.hpp>

#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

using json = nlohmann::json;
using namespace pikachu_rt;

struct PikachuBundleHandle {
    std::shared_ptr<BundleDataCpp> data;
};

struct PikachuEngineHandle {
    std::unique_ptr<RtDeployEngine> engine;
    std::shared_ptr<BundleDataCpp> bundle;
};

namespace {

thread_local std::string g_last_error;

void set_error(const std::string& msg) { g_last_error = msg; }
void clear_error() { g_last_error.clear(); }

char* alloc_cstr(const std::string& s) {
    char* p = static_cast<char*>(std::malloc(s.size() + 1));
    if (!p) return nullptr;
    std::memcpy(p, s.c_str(), s.size() + 1);
    return p;
}

FastMlpModel* find_model(BundleDataCpp& b, const std::string& key) {
    if (key == "biped") return &b.biped.model;
    if (key == "crawl") return &b.crawl.model;
    if (key == "transition_down") return &b.transition_down.model;
    if (key == "transition_up") return &b.transition_up.model;
    if (key == "motion_biped" && b.motion_biped) return &b.motion_biped->model;
    if (key == "motion_crawl" && b.motion_crawl) return &b.motion_crawl->model;
    if (key == "getup_getdown" && b.getup_getdown) return &b.getup_getdown->model;
    if (key == "getup" && b.getup) return &b.getup->model;
    if (key == "recovery" && b.recovery) return &b.recovery->model;
    return nullptr;
}

double jnum(const json& obj, const char* key, double fallback) {
    if (!obj.contains(key)) return fallback;
    if (obj[key].is_null()) return std::numeric_limits<double>::quiet_NaN();
    return obj[key].get<double>();
}

HardwareSnapshot parse_snapshot_json(const std::string& s, const EngineConfig& cfg) {
    auto j = json::parse(s);
    HardwareSnapshot snap{};
    snap.timestamp_s = j.value("timestamp_s", monotonic_now_s());
    snap.sim_time_s = j.value("sim_time_s", 0.0);
    snap.source = j.value("source", "sim");
    snap.contacts_count = j.value("contacts_count", 0);
    if (j.contains("base_pos_w") && j["base_pos_w"].is_array() && j["base_pos_w"].size() == 3) {
        snap.has_base_pos = true;
        for (int i = 0; i < 3; ++i) {
            snap.base_pos_w[i] = j["base_pos_w"][i].is_null() ? std::numeric_limits<double>::quiet_NaN()
                                                              : j["base_pos_w"][i].get<double>();
        }
    }
    const auto& dm_obj = j.value("dm_motors", json::object());
    const auto& sv_obj = j.value("servos", json::object());
    int dm_on = 0, sv_on = 0;
    double dm_max_age = 0.0;
    bool any_dm = false;
    for (const auto& js : cfg.joints_policy_order) {
        int p = js.policy_idx;
        if (js.is_dm_motor) {
            any_dm = true;
            DmMotorFeedback mf{};
            if (dm_obj.contains(js.name)) {
                const auto& e = dm_obj[js.name];
                mf.q = jnum(e, "q", 0.0);
                mf.dq = jnum(e, "dq", 0.0);
                mf.tau = jnum(e, "tau", 0.0);
                mf.t_mos = static_cast<float>(jnum(e, "t_mos", 0.0));
                mf.t_rotor = static_cast<float>(jnum(e, "t_rotor", 0.0));
                mf.err = e.value("err", 0);
                mf.online = e.value("online", false);
                mf.enabled = e.value("enabled", false);
                mf.age_ms = jnum(e, "age_ms", mf.online ? 0.0 : 9999.0);
            }
            snap.dm_by_policy[p] = mf;
            snap.q_policy[p] = static_cast<float>(mf.q);
            snap.dq_policy[p] = static_cast<float>(mf.dq);
            snap.tau_policy[p] = static_cast<float>(mf.tau);
            snap.t_mos_policy[p] = mf.t_mos;
            snap.t_rotor_policy[p] = mf.t_rotor;
            snap.err_policy[p] = mf.err;
            snap.online_policy[p] = mf.online ? 1 : 0;
            if (mf.online) dm_on += 1;
            dm_max_age = std::max(dm_max_age, mf.age_ms);
        } else {
            ServoFeedback sf{};
            sf.servo_id = js.servo_id;
            if (sv_obj.contains(js.name)) {
                const auto& e = sv_obj[js.name];
                sf.q = jnum(e, "q", 0.0);
                sf.dq = jnum(e, "dq", 0.0);
                sf.raw_ticks = e.value("raw_ticks", 2048);
                sf.voltage = static_cast<float>(jnum(e, "voltage", 0.0));
                sf.temp = static_cast<float>(jnum(e, "temp", 0.0));
                sf.status = e.value("status", 0);
                sf.torque_enabled = e.value("torque_enabled", false);
                sf.online = e.value("online", false);
                sf.age_ms = jnum(e, "age_ms", sf.online ? 0.0 : 9999.0);
                sf.calibrated = e.value("calibrated", true);
                sf.error = e.value("error", "");
            }
            snap.servo_by_policy[p] = sf;
            snap.q_policy[p] = static_cast<float>(sf.q);
            snap.dq_policy[p] = static_cast<float>(sf.dq);
            snap.tau_policy[p] = 0.0f;
            snap.t_mos_policy[p] = sf.temp;
            snap.err_policy[p] = sf.status;
            snap.online_policy[p] = sf.online ? 1 : 0;
            if (sf.online) sv_on += 1;
        }
    }
    snap.dm_online_count = dm_on;
    snap.dm_max_age_ms = any_dm ? dm_max_age : 9999.0;
    snap.servo_online_count = sv_on;

    if (j.contains("imu") && j["imu"].is_object()) {
        const auto& im = j["imu"];
        snap.imu.online = im.value("online", false);
        snap.imu.rate_hz = jnum(im, "rate_hz", 0.0);
        snap.imu.age_ms = jnum(im, "age_ms", snap.imu.online ? 0.0 : 9999.0);
        if (im.contains("quat_wxyz") && im["quat_wxyz"].size() == 4) {
            for (int i = 0; i < 4; ++i) {
                snap.imu.quat_wxyz[i] = im["quat_wxyz"][i].is_null() ? std::numeric_limits<double>::quiet_NaN()
                                                                     : im["quat_wxyz"][i].get<double>();
            }
        }
        if (im.contains("gyro_rad_s") && im["gyro_rad_s"].size() == 3) {
            for (int i = 0; i < 3; ++i) {
                snap.imu.gyro_rad_s[i] = im["gyro_rad_s"][i].is_null() ? std::numeric_limits<double>::quiet_NaN()
                                                                       : im["gyro_rad_s"][i].get<double>();
            }
        }
        if (im.contains("acc_m_s2") && im["acc_m_s2"].size() == 3) {
            for (int i = 0; i < 3; ++i) {
                snap.imu.acc_m_s2[i] = im["acc_m_s2"][i].is_null() ? std::numeric_limits<double>::quiet_NaN()
                                                                   : im["acc_m_s2"][i].get<double>();
            }
        }
    }
    return snap;
}

EngineConfig parse_engine_config(const json& j) {
    EngineConfig c{};
    c.target = j.value("target", "sim");
    c.real_limits = j.value("real_limits", false);
    c.enable_gamepad = j.value("enable_gamepad", true);
    c.mask_tail = j.value("mask_tail", false);
    c.policy_freq_hz = j.value("policy_freq_hz", 50.0);
    c.low_level_freq_hz = j.value("low_level_freq_hz", 200.0);
    c.servo_freq_hz = j.value("servo_freq_hz", 50.0);
    c.deploy_mode = j.value("deploy_mode", "full");
    c.servo_mode = j.value("servo_mode", "full");
    c.torque_scale = j.value("torque_scale", 1.0);
    c.biped_reverse_mps = j.value("biped_reverse_mps", 0.20);
    c.auto_flush_on_estop = j.value("auto_flush_on_estop", true);

    c.joints_policy_order.resize(kNumJoints);
    for (const auto& rj : j.at("joints")) {
        JointSpec js{};
        js.real_idx = rj.at("real_idx").get<int>();
        js.policy_idx = rj.at("policy_idx").get<int>();
        js.name = rj.at("name").get<std::string>();
        js.mjcf_name = rj.value("mjcf_name", js.name);
        js.zh_name = rj.value("zh_name", js.name);
        js.group = rj.value("group", "");
        js.bus = rj.value("bus", "");
        js.channel = rj.value("channel", 0);
        js.actuator_name = rj.value("actuator", "DM4310");
        if (js.actuator_name == "DM4310P") js.actuator = ActuatorKind::DM4310P;
        else if (js.actuator_name == "DM3507") js.actuator = ActuatorKind::DM3507;
        else if (js.actuator_name == "DSPOWER_SERVO") js.actuator = ActuatorKind::DSPOWER_SERVO;
        else js.actuator = ActuatorKind::DM4310;
        js.is_dm_motor = rj.value("is_dm_motor", true);
        js.is_servo = rj.value("is_servo", false);
        js.tx_id = rj.value("tx_id", 0);
        js.rx_id = rj.value("rx_id", 0);
        js.servo_id = rj.value("servo_id", 0);
        js.direction = rj.value("direction", 1);
        js.motor_zero_rad = rj.value("motor_zero_rad", 0.0);
        js.external_ratio = rj.value("external_ratio", 1.0);
        js.counts_per_turn = rj.value("counts_per_turn", 4096.0);
        js.verified_direction = rj.value("verified_direction", false);
        js.verified_zero = rj.value("verified_zero", false);
        if (rj.contains("mit_limits") && rj["mit_limits"].is_object()) {
            const auto& ml = rj["mit_limits"];
            js.mit_limits.p_max = ml.value("p_max", 12.5);
            js.mit_limits.v_max = ml.value("v_max", 30.0);
            js.mit_limits.t_max = ml.value("t_max", 10.0);
            js.mit_limits.kp_min = ml.value("kp_min", 0.0);
            js.mit_limits.kp_max = ml.value("kp_max", 500.0);
            js.mit_limits.kd_min = ml.value("kd_min", 0.0);
            js.mit_limits.kd_max = ml.value("kd_max", 5.0);
        }
        js.soft_limit_lo = rj["soft_limit_rad"][0].get<double>();
        js.soft_limit_hi = rj["soft_limit_rad"][1].get<double>();
        js.jnt_range_lo = rj["jnt_range_rad"][0].get<double>();
        js.jnt_range_hi = rj["jnt_range_rad"][1].get<double>();
        js.default_pos_biped = rj.value("default_pos_biped", 0.0);
        js.default_pos_crawl = rj.value("default_pos_crawl", 0.0);
        js.default_pos_prone = rj.value("default_pos_prone", 0.0);
        js.kp_nom = rj.value("kp_nom", 8.709);
        js.kd_nom = rj.value("kd_nom", 0.554);
        js.effort_limit_nm = rj.value("effort_limit_nm", 10.0);
        js.damping_kd = rj.value("damping_kd", 1.5);
        if (rj.contains("urdf_axis") && rj["urdf_axis"].size() == 3) {
            for (int i = 0; i < 3; ++i) js.urdf_axis[i] = rj["urdf_axis"][i].get<double>();
        }
        js.servo_cal_valid = rj.value("servo_cal_valid", false);
        js.servo_anchor_ticks = rj.value("servo_anchor_ticks", 2048.0);
        js.servo_offset_deg = rj.value("servo_offset_deg", 0.0);

        c.joints_real_order.push_back(js);
        c.joints_policy_order[js.policy_idx] = js;
    }

    if (j.contains("buses") && j["buses"].is_array()) {
        for (const auto& bj : j["buses"]) {
            BusConfig bc{};
            bc.name = bj.value("name", "");
            bc.serial = bj.value("serial", "");
            bc.device_index = bj.value("device_index", 0);
            if (bj.contains("channels")) bc.channels = bj["channels"].get<std::vector<int>>();
            bc.canfd = bj.value("canfd", false);
            bc.brs = bj.value("brs", false);
            bc.can_bitrate = bj.value("can_bitrate", 1000000u);
            bc.data_bitrate = bj.value("data_bitrate", 5000000u);
            bc.enable_termination = bj.value("enable_termination", true);
            bc.low_latency = bj.value("low_latency", true);
            c.buses.push_back(std::move(bc));
        }
    }

    if (j.contains("imu") && j["imu"].is_object()) {
        const auto& im = j["imu"];
        c.imu_cfg.port = im.value("port", "/dev/usb_imu");
        c.imu_cfg.baudrate = im.value("baudrate", 921600);
        if (im.contains("mount_rpy_deg") && im["mount_rpy_deg"].size() == 3) {
            for (int i = 0; i < 3; ++i) c.imu_cfg.mount_rpy_deg[i] = im["mount_rpy_deg"][i].get<double>();
        }
    }
    if (j.contains("servo_bus") && j["servo_bus"].is_object()) {
        const auto& sb = j["servo_bus"];
        c.servo_bus_cfg.port = sb.value("port", "/dev/ds_ttl");
        c.servo_bus_cfg.baudrate = sb.value("baudrate", 115200);
        c.servo_bus_cfg.freq_hz = sb.value("freq_hz", 50.0);
    }
    if (j.contains("safety") && j["safety"].is_object()) {
        const auto& sf = j["safety"];
        c.safety.initial_torque_scale = sf.value("initial_torque_scale", 1.0);
        c.safety.static_kp_scale = sf.value("static_kp_scale", 0.5);
        c.safety.max_tilt_deg = sf.value("max_tilt_deg", 55.0);
        c.safety.max_joint_pos_err_rad = sf.value("max_joint_pos_err_rad", 1.2);
        c.safety.max_target_step_rad = sf.value("max_target_step_rad", 0.35);
        c.safety.max_mos_temp_c = sf.value("max_mos_temp_c", 70.0);
        c.safety.max_rotor_temp_c = sf.value("max_rotor_temp_c", 80.0);
        c.safety.hw_error_estop_threshold = sf.value("hw_error_estop_threshold", 8);
        c.safety.policy_heartbeat_timeout_ms = sf.value("policy_heartbeat_timeout_ms", 80.0);
        c.safety.control_heartbeat_timeout_ms = sf.value("control_heartbeat_timeout_ms", 150.0);
        c.safety.enable_timeout_ms = sf.value("enable_timeout_ms", 200.0);
        c.safety.disable_timeout_ms = sf.value("disable_timeout_ms", 60.0);
        c.safety.firmware_stop_max_ms = sf.value("firmware_stop_max_ms", 100.0);
        c.safety.can_timeout_ms = sf.value("can_timeout_ms", 150.0);
        c.safety.can_max_consecutive_drops = sf.value("can_max_consecutive_drops", 8);
        c.safety.imu_timeout_ms = sf.value("imu_timeout_ms", 120.0);
        c.safety.imu_quat_norm_tol = sf.value("imu_quat_norm_tol", 0.05);
        c.safety.servo_timeout_ms = sf.value("servo_timeout_ms", 250.0);
        c.safety.gamepad_timeout_ms = sf.value("gamepad_timeout_ms", 300.0);
        c.safety.disable_on_gamepad_loss = sf.value("disable_on_gamepad_loss", true);
        c.safety.require_deadman = sf.value("require_deadman", false);
        c.safety.stand_up_transition_s = sf.value("stand_up_transition_s", 3.0);
        c.safety.rl_blend_in_s = sf.value("rl_blend_in_s", 0.30);
        c.safety.damping_release_s = sf.value("damping_release_s", 1.50);
        c.safety.damping_protection_scale = sf.value("damping_protection_scale", 1.5);
        c.safety.micro_step_kp = sf.value("micro_step_kp", 4.0);
        c.safety.micro_step_kd = sf.value("micro_step_kd", 0.5);
        c.safety.micro_step_max_torque_nm = sf.value("micro_step_max_torque_nm", 1.5);
        c.safety.micro_step_amp_deg = sf.value("micro_step_amp_deg", 4.0);
        c.safety.micro_step_duration_s = sf.value("micro_step_duration_s", 1.5);
        c.safety.rl_dm3507_kp_max = sf.value("rl_dm3507_kp_max", 7.0);
        c.safety.rl_dm3507_kd_max = sf.value("rl_dm3507_kd_max", 0.35);
    }
    auto parse_vel = [](const json& vj, PostureVelocityLimits& dst) {
        dst.vx_fwd = vj.value("vx_fwd", dst.vx_fwd);
        dst.vx_rev = vj.value("vx_rev", dst.vx_rev);
        dst.vy_max = vj.value("vy_max", dst.vy_max);
        dst.wz_max = vj.value("wz_max", dst.wz_max);
        dst.ramp_seconds = vj.value("ramp_seconds", dst.ramp_seconds);
    };
    if (j.contains("vel_biped")) parse_vel(j["vel_biped"], c.vel_biped);
    if (j.contains("vel_crawl")) parse_vel(j["vel_crawl"], c.vel_crawl);
    if (j.contains("motion_bindings")) {
        const auto& mb = j["motion_bindings"];
        if (mb.contains("dpad")) {
            c.motion_bindings.dpad_x_axis = mb["dpad"].value("x_axis", 6);
            c.motion_bindings.dpad_y_axis = mb["dpad"].value("y_axis", 7);
            c.motion_bindings.dpad_threshold = mb["dpad"].value("threshold", 0.5);
        }
        if (mb.contains("biped")) {
            c.motion_bindings.biped_up = mb["biped"].value("up", "");
            c.motion_bindings.biped_down = mb["biped"].value("down", "");
            c.motion_bindings.biped_left = mb["biped"].value("left", "");
            c.motion_bindings.biped_right = mb["biped"].value("right", "");
        }
        if (mb.contains("crawl")) {
            c.motion_bindings.crawl_up = mb["crawl"].value("up", "");
            c.motion_bindings.crawl_down = mb["crawl"].value("down", "");
            c.motion_bindings.crawl_left = mb["crawl"].value("left", "");
            c.motion_bindings.crawl_right = mb["crawl"].value("right", "");
        }
    }
    if (j.contains("gamepad_mapping")) {
        const auto& gm = j["gamepad_mapping"];
        c.gamepad_mapping.forward_axis = gm.value("forward_axis", 1);
        c.gamepad_mapping.lateral_axis = gm.value("lateral_axis", 0);
        c.gamepad_mapping.turn_axis = gm.value("turn_axis", 2);
        c.gamepad_mapping.deadzone = gm.value("deadzone", 0.12);
        c.gamepad_mapping.filter_alpha = gm.value("filter_alpha", 1.0);
        c.gamepad_mapping.ramp_seconds = gm.value("ramp_seconds", 0.80);
    }
    return c;
}

}  // namespace

extern "C" {

const char* pikachu_rt_last_error(void) {
    return g_last_error.c_str();
}

void pikachu_rt_free_string(char* s) {
    std::free(s);
}

PikachuBundleHandle* pikachu_bundle_create(const char* meta_json) {
    clear_error();
    try {
        auto j = json::parse(meta_json);
        auto b = std::make_shared<BundleDataCpp>();
        b->bundle_id = j.value("bundle_id", "");
        b->pace_version = j.value("pace_version", "");
        b->step_dt = j.value("step_dt", 0.02);
        b->biped_stand_height_m = j.value("biped_stand_height_m", 0.225);
        b->crawl_period_s = j.value("crawl_period_s", 0.66);
        b->crawl_moving_threshold = j.value("crawl_moving_threshold", 0.04);

        auto jnames = j.at("joint_names").get<std::vector<std::string>>();
        for (int i = 0; i < kNumJoints && i < static_cast<int>(jnames.size()); ++i) b->joint_names[i] = jnames[i];
        auto eff = j.at("effort_limits_policy").get<std::vector<float>>();
        for (int i = 0; i < kNumJoints && i < static_cast<int>(eff.size()); ++i) b->effort_limits_policy[i] = eff[i];
        const auto& jlim = j.at("jnt_limits_policy");
        for (int i = 0; i < kNumJoints && i < static_cast<int>(jlim.size()); ++i) {
            b->jnt_limits_policy[i] = {jlim[i][0].get<float>(), jlim[i][1].get<float>()};
        }

        auto load_vec23 = [](const json& arr, std::array<float, kNumJoints>& dst) {
            for (int i = 0; i < kNumJoints && i < static_cast<int>(arr.size()); ++i) dst[i] = arr[i].get<float>();
        };
        if (j.contains("init_biped_pos")) load_vec23(j["init_biped_pos"], b->init_biped_pos);
        if (j.contains("init_crawl_pos")) load_vec23(j["init_crawl_pos"], b->init_crawl_pos);
        if (j.contains("init_prone_pos") && !j["init_prone_pos"].is_null()) {
            b->has_prone_init = true;
            load_vec23(j["init_prone_pos"], b->init_prone_pos);
        }
        if (j.contains("init_crawl_rot_wxyz")) {
            for (int i = 0; i < 4; ++i) b->init_crawl_rot_wxyz[i] = j["init_crawl_rot_wxyz"][i].get<double>();
        }
        if (j.contains("init_prone_rot_wxyz") && !j["init_prone_rot_wxyz"].is_null()) {
            for (int i = 0; i < 4; ++i) b->init_prone_rot_wxyz[i] = j["init_prone_rot_wxyz"][i].get<double>();
        }

        auto load_ctrl = [&](const std::string& key, ControllerMetaCpp& dst) {
            const auto& cj = j.at("controllers").at(key);
            dst.name = key;
            dst.obs_dim = cj.at("obs_dim").get<int>();
            dst.action_dim = cj.value("action_dim", kNumJoints);
            dst.history_length = cj.value("history_length", 1);
            dst.obs_terms = cj.at("obs_terms").get<std::vector<std::string>>();
            load_vec23(cj.at("default_joint_pos"), dst.default_joint_pos);
            load_vec23(cj.at("action_scale"), dst.action_scale);
        };
        load_ctrl("biped", b->biped);
        load_ctrl("crawl", b->crawl);
        load_ctrl("transition_down", b->transition_down);
        load_ctrl("transition_up", b->transition_up);

        if (j.contains("extended_controllers") && j["extended_controllers"].is_object()) {
            for (auto& [ek, ej] : j["extended_controllers"].items()) {
                auto ec = std::make_unique<ExtendedControllerMetaCpp>();
                ec->name = ek;
                ec->kind = ej.at("kind").get<std::string>();
                ec->group = ej.value("group", "");
                ec->obs_dim = ej.at("obs_dim").get<int>();
                ec->action_dim = ej.value("action_dim", kNumJoints);
                ec->duration_s = ej.value("duration_s", 3.5);
                ec->time_constant_s = ej.value("time_constant_s", 0.14);
                ec->max_vel_rad_s = ej.value("max_vel_rad_s", 2.0);
                if (ej.contains("default_joint_pos")) load_vec23(ej["default_joint_pos"], ec->default_joint_pos);
                if (ek == "motion_biped") b->motion_biped = std::move(ec);
                else if (ek == "motion_crawl") b->motion_crawl = std::move(ec);
                else if (ek == "getup_getdown") b->getup_getdown = std::move(ec);
                else if (ek == "getup") b->getup = std::move(ec);
                else if (ek == "recovery") b->recovery = std::move(ec);
            }
        }

        if (j.contains("gate") && j["gate"].is_object()) {
            const auto& g = j["gate"];
            b->gate.up_playback_speed = g.value("up_playback_speed", 1.0);
            b->gate.match_reference_duration = g.value("match_reference_duration", true);
            b->gate.slew_rate = g.value("slew_rate", 0.25);
            b->gate.endpoint_mix = g.value("endpoint_mix", 0.10);
            b->gate.endpoint_sharpness = g.value("endpoint_sharpness", 2);
            b->gate.zero_twist_in_interior = g.value("zero_twist_in_interior", true);
            b->gate.handoff_blend_steps = g.value("handoff_blend_steps", 15);
            b->gate.settle_min_s = g.value("settle_min_s", 0.6);
            b->gate.settle_stable_s = g.value("settle_stable_s", 0.3);
            b->gate.settle_timeout_s = g.value("settle_timeout_s", 5.0);
            b->gate.settle_speed = g.value("settle_speed", 0.06);
            b->gate.settle_angular_speed = g.value("settle_angular_speed", 0.2);
            b->gate.settle_tilt_deg = g.value("settle_tilt_deg", 20.0);
            if (g.contains("up_endpoint_mix") && !g["up_endpoint_mix"].is_null()) {
                b->gate.has_up_endpoint_mix = true;
                b->gate.up_endpoint_mix = g["up_endpoint_mix"].get<double>();
            }
            if (g.contains("up_handoff_blend_steps") && !g["up_handoff_blend_steps"].is_null()) {
                b->gate.has_up_handoff_blend_steps = true;
                b->gate.up_handoff_blend_steps = g["up_handoff_blend_steps"].get<int>();
            }
            b->gate.crawl_align_enabled = g.value("crawl_align_enabled", false);
            b->gate.crawl_align_max_ang_vel = g.value("crawl_align_max_ang_vel", 0.25);
            b->gate.crawl_align_hip_trigger_deg = g.value("crawl_align_hip_trigger_deg", 6.0);
            b->gate.crawl_align_hip_ok_deg = g.value("crawl_align_hip_ok_deg", 3.5);
            b->gate.crawl_align_max_lat_deg = g.value("crawl_align_max_lat_deg", 8.0);
            b->gate.crawl_align_lat_ok_deg = g.value("crawl_align_lat_ok_deg", 6.0);
            b->gate.crawl_align_vx_mps = g.value("crawl_align_vx_mps", 0.15);
            b->gate.crawl_align_min_step_s = g.value("crawl_align_min_step_s", 0.16);
            b->gate.crawl_align_max_step_s = g.value("crawl_align_max_step_s", 0.65);
            b->gate.crawl_align_settle_s = g.value("crawl_align_settle_s", 0.30);
            b->gate.crawl_align_timeout_s = g.value("crawl_align_timeout_s", 2.0);
        }

        // SafetyPolicy rules
        auto parse_rule = [](const json& rj) {
            SafetyRule r;
            r.label = rj.value("label", "");
            r.warning = rj.value("warning", 0.0);
            r.trip = rj.value("trip", 0.0);
            r.hard = rj.value("hard", 0.0);
            r.duration = rj.value("duration", 0.1);
            r.unit = rj.value("unit", "");
            r.enabled = rj.value("enabled", true);
            return r;
        };
        if (j.contains("safety_rules") && j["safety_rules"].is_object()) {
            for (auto& [rk, rj] : j["safety_rules"].items()) {
                b->safety_rules[rk] = parse_rule(rj);
            }
        }
        if (j.contains("biped_attitude_rule") && j["biped_attitude_rule"].is_object()) {
            b->biped_attitude_rule = parse_rule(j["biped_attitude_rule"]);
        } else {
            b->biped_attitude_rule = {"姿态偏差", 12.0, 15.0, 70.0, 0.12, "°", true};
        }
        b->protection_damping_scale = j.value("protection_damping_scale", 1.5);
        b->imu_quat_norm_tol = j.value("imu_quat_norm_tol", 0.05);

        auto* h = new PikachuBundleHandle();
        h->data = std::move(b);
        return h;
    } catch (const std::exception& e) {
        set_error(e.what());
        return nullptr;
    }
}

void pikachu_bundle_destroy(PikachuBundleHandle* h) { delete h; }

int pikachu_bundle_set_model_header(
    PikachuBundleHandle* h, const char* model_key, int obs_dim, int action_dim,
    const float* norm_mean, const float* norm_inv_std) {
    clear_error();
    try {
        if (!h || !model_key) throw std::invalid_argument("null handle/key");
        auto* m = find_model(*h->data, model_key);
        if (!m) throw std::invalid_argument(std::string("unknown model_key: ") + model_key);
        m->configure(model_key, obs_dim, action_dim, norm_mean, norm_inv_std);
        return 0;
    } catch (const std::exception& e) {
        set_error(e.what());
        return -1;
    }
}

int pikachu_bundle_add_model_layer(
    PikachuBundleHandle* h, const char* model_key, int in_dim, int out_dim,
    const float* weight_row_major, const float* bias, int act_type, float act_alpha) {
    clear_error();
    try {
        if (!h || !model_key) throw std::invalid_argument("null handle/key");
        auto* m = find_model(*h->data, model_key);
        if (!m) throw std::invalid_argument(std::string("unknown model_key: ") + model_key);
        m->add_layer(in_dim, out_dim, weight_row_major, bias, static_cast<ActivationType>(act_type), act_alpha);
        return 0;
    } catch (const std::exception& e) {
        set_error(e.what());
        return -1;
    }
}

int pikachu_bundle_finalize_model(PikachuBundleHandle* h, const char* model_key) {
    clear_error();
    try {
        if (!h || !model_key) throw std::invalid_argument("null handle/key");
        auto* m = find_model(*h->data, model_key);
        if (!m) throw std::invalid_argument(std::string("unknown model_key: ") + model_key);
        m->finalize();
        return 0;
    } catch (const std::exception& e) {
        set_error(e.what());
        return -1;
    }
}

int pikachu_bundle_set_motion_clip(
    PikachuBundleHandle* h, const char* clip_key, int total_frames, int num_bodies, int anchor_idx,
    const float* joint_pos, const float* joint_vel,
    const double* body_pos_w, const double* body_quat_w,
    const double* body_lin_vel_w, const double* body_ang_vel_w) {
    clear_error();
    try {
        if (!h || !clip_key) throw std::invalid_argument("null handle/clip_key");
        MotionClipData& dst = (std::string(clip_key) == "down") ? h->data->motion_down : h->data->motion_up;
        dst.total_frames = total_frames;
        dst.num_bodies = num_bodies;
        dst.anchor_idx = anchor_idx;
        size_t jn = static_cast<size_t>(total_frames) * kNumJoints;
        size_t b3 = static_cast<size_t>(total_frames) * num_bodies * 3;
        size_t b4 = static_cast<size_t>(total_frames) * num_bodies * 4;
        dst.joint_pos.assign(joint_pos, joint_pos + jn);
        dst.joint_vel.assign(joint_vel, joint_vel + jn);
        dst.base_body_pos_w.assign(body_pos_w, body_pos_w + b3);
        dst.base_body_quat_w.assign(body_quat_w, body_quat_w + b4);
        dst.base_body_lin_vel_w.assign(body_lin_vel_w, body_lin_vel_w + b3);
        dst.base_body_ang_vel_w.assign(body_ang_vel_w, body_ang_vel_w + b3);
        return 0;
    } catch (const std::exception& e) {
        set_error(e.what());
        return -1;
    }
}

int pikachu_bundle_infer_model(
    PikachuBundleHandle* h, const char* model_key,
    const float* obs, int obs_len, float* out_action, int action_len, double* out_infer_us) {
    clear_error();
    try {
        if (!h || !model_key || !obs || !out_action) throw std::invalid_argument("null arg");
        auto* m = find_model(*h->data, model_key);
        if (!m || !m->is_ready()) throw std::invalid_argument(std::string("model not ready: ") + model_key);
        if (obs_len != m->obs_dim() || action_len != m->action_dim()) {
            throw std::invalid_argument("dim mismatch");
        }
        int64_t t0 = monotonic_now_ns();
        m->infer(obs, out_action);
        int64_t t1 = monotonic_now_ns();
        if (out_infer_us) *out_infer_us = static_cast<double>(t1 - t0) * 1e-3;
        return 0;
    } catch (const std::exception& e) {
        set_error(e.what());
        return -1;
    }
}

PikachuEngineHandle* pikachu_engine_create(
    const char* config_json, PikachuBundleHandle* bundle, const PikachuSimCallbacks* sim_cbs) {
    clear_error();
    try {
        if (!config_json || !bundle) throw std::invalid_argument("null config/bundle");
        auto j = json::parse(config_json);
        auto cfg = parse_engine_config(j);

        SimTransportBridge bridge{};
        if (sim_cbs != nullptr && cfg.target != "real") {
            PikachuSimCallbacks cbs = *sim_cbs;
            if (cbs.read_snapshot) {
                bridge.read_snapshot = [cbs, cfg]() {
                    const char* out_s = nullptr;
                    if (cbs.read_snapshot(cbs.user_data, &out_s) != 0 || !out_s) {
                        throw std::runtime_error("sim read_snapshot failed");
                    }
                    return parse_snapshot_json(out_s, cfg);
                };
            }
            if (cbs.send_mit_batch) {
                bridge.send_mit_batch = [cbs, cfg](
                    const std::array<MitCommand, kNumJoints>& dm_cmds,
                    const std::array<double, kNumJoints>& sv_tgts,
                    const std::array<bool, kNumJoints>& has_sv,
                    const std::string& servo_mode, int servo_runtime_ms, int substeps) {
                    json dm_j = json::object();
                    json sv_j = json::object();
                    for (const auto& js : cfg.joints_policy_order) {
                        int p = js.policy_idx;
                        if (js.is_dm_motor && dm_cmds[p].active) {
                            const auto& c = dm_cmds[p];
                            dm_j[js.name] = {c.kp, c.kd, c.q_des, c.dq_des, c.tau_ff};
                        } else if (js.is_servo && has_sv[p]) {
                            sv_j[js.name] = sv_tgts[p];
                        }
                    }
                    json req = {
                        {"dm_commands", dm_j},
                        {"servo_targets", sv_j},
                        {"servo_mode", servo_mode},
                        {"servo_runtime_ms", servo_runtime_ms},
                        {"substeps", substeps},
                    };
                    std::string req_s = req.dump();
                    const char* out_s = nullptr;
                    if (cbs.send_mit_batch(cbs.user_data, req_s.c_str(), &out_s) != 0 || !out_s) {
                        throw std::runtime_error("sim send_mit_batch failed");
                    }
                    return parse_snapshot_json(out_s, cfg);
                };
            }
            if (cbs.enable_motors) {
                bridge.enable_motors = [cbs](const std::vector<std::string>& names) {
                    json req = {{"joint_names", names}};
                    std::string req_s = req.dump();
                    const char* out_s = nullptr;
                    if (cbs.enable_motors(cbs.user_data, req_s.c_str(), &out_s) != 0) {
                        throw std::runtime_error("sim enable_motors failed");
                    }
                };
            }
            if (cbs.disable_all) {
                bridge.disable_all = [cbs, cfg](int repeats) {
                    json req = {{"repeats", repeats}};
                    std::string req_s = req.dump();
                    const char* out_s = nullptr;
                    if (cbs.disable_all(cbs.user_data, req_s.c_str(), &out_s) != 0 || !out_s) {
                        throw std::runtime_error("sim disable_all failed");
                    }
                    return parse_snapshot_json(out_s, cfg);
                };
            }
            if (cbs.set_servo_torque) {
                bridge.set_servo_torque = [cbs](bool enabled) {
                    json req = {{"enabled", enabled}};
                    std::string req_s = req.dump();
                    const char* out_s = nullptr;
                    cbs.set_servo_torque(cbs.user_data, req_s.c_str(), &out_s);
                };
            }
            if (cbs.reset_sim) {
                bridge.reset_sim = [cbs, cfg](const std::string& posture) {
                    json req = {{"posture", posture}};
                    std::string req_s = req.dump();
                    const char* out_s = nullptr;
                    if (cbs.reset_sim(cbs.user_data, req_s.c_str(), &out_s) != 0 || !out_s) {
                        throw std::runtime_error("sim reset_sim failed");
                    }
                    return parse_snapshot_json(out_s, cfg);
                };
            }
        }

        auto* h = new PikachuEngineHandle();
        h->bundle = bundle->data;
        h->engine = std::make_unique<RtDeployEngine>(cfg, bundle->data, std::move(bridge));
        return h;
    } catch (const std::exception& e) {
        set_error(e.what());
        return nullptr;
    }
}

void pikachu_engine_destroy(PikachuEngineHandle* eng) { delete eng; }

int pikachu_engine_open(PikachuEngineHandle* eng) {
    clear_error();
    try {
        if (!eng) throw std::invalid_argument("null engine");
        eng->engine->open();
        return 0;
    } catch (const std::exception& e) {
        set_error(e.what());
        return -1;
    }
}

int pikachu_engine_start_loops(PikachuEngineHandle* eng) {
    clear_error();
    try {
        if (!eng) throw std::invalid_argument("null engine");
        eng->engine->start_loops();
        return 0;
    } catch (const std::exception& e) {
        set_error(e.what());
        return -1;
    }
}

int pikachu_engine_stop(PikachuEngineHandle* eng) {
    clear_error();
    try {
        if (!eng) throw std::invalid_argument("null engine");
        eng->engine->stop();
        return 0;
    } catch (const std::exception& e) {
        set_error(e.what());
        return -1;
    }
}

void pikachu_engine_operator_heartbeat(PikachuEngineHandle* eng) {
    if (eng) eng->engine->operator_heartbeat();
}

void pikachu_engine_set_blackbox_healthy(PikachuEngineHandle* eng, int healthy) {
    if (eng) eng->engine->set_blackbox_healthy(healthy != 0);
}

double pikachu_engine_emergency_stop(PikachuEngineHandle* eng, const char* reason) {
    clear_error();
    if (!eng) return -1.0;
    try {
        return eng->engine->emergency_stop(reason ? reason : "紧急急停");
    } catch (const std::exception& e) {
        set_error(e.what());
        return -1.0;
    }
}

char* pikachu_engine_command(PikachuEngineHandle* eng, const char* cmd_json) {
    clear_error();
    try {
        if (!eng || !cmd_json) throw std::invalid_argument("null arg");
        auto j = json::parse(cmd_json);
        std::string op = j.at("op").get<std::string>();
        auto& e = *eng->engine;
        json resp = {{"ok", true}};

        if (op == "clear_estop") {
            e.clear_estop();
        } else if (op == "enter_damping") {
            e.enter_damping();
        } else if (op == "enter_stand_up") {
            auto r = e.enter_stand_up(
                j.value("pose_name", "biped"),
                j.value("duration_s", 0.0),
                j.value("auto_enter_rl", false),
                j.value("pose_tol_deg", 5.0),
                j.value("static_test", false),
                j.value("slow_pd_mode", false));
            resp["pose_name"] = r.pose_name;
            resp["duration_s"] = r.duration_s;
            resp["auto_enter_rl"] = r.auto_enter_rl;
        } else if (op == "enter_rl_policy") {
            std::string sp = e.enter_rl_policy(j.value("require_static_pose", true), j.value("posture", ""));
            resp["start_posture"] = sp;
        } else if (op == "start_micro_step") {
            auto t = e.start_micro_step(j.at("joint").get<std::string>());
            resp["joint_name"] = t.joint_name;
            resp["amp_deg"] = rad2deg(t.amp_rad);
            resp["duration_s"] = t.duration_s;
        } else if (op == "reset_sim") {
            e.reset_simulation(j.value("posture", "biped"));
        } else if (op == "set_deploy_mode") {
            e.set_deploy_mode(j.at("mode").get<std::string>());
        } else if (op == "set_servo_mode") {
            e.set_servo_mode(j.at("mode").get<std::string>());
        } else if (op == "set_bypass_policy_guard") {
            e.set_bypass_policy_guard(j.at("enabled").get<bool>());
        } else if (op == "set_manual_cmd_vel") {
            e.set_manual_cmd_vel(j.value("vx", 0.0f), j.value("vy", 0.0f), j.value("wz", 0.0f));
        } else if (op == "walk_briefly") {
            e.walk_briefly(j.value("reverse", false));
        } else if (op == "request_posture") {
            e.request_posture_switch(j.at("posture").get<std::string>());
        } else if (op == "toggle_posture") {
            resp["target"] = e.toggle_posture_switch();
        } else if (op == "trigger_motion") {
            auto sk = e.trigger_motion(j.at("skill").get<std::string>(), j.value("source", "上位机"));
            resp["code"] = sk.code;
            resp["name"] = sk.name;
            resp["label_zh"] = sk.label_zh;
            resp["group"] = sk.group;
        } else if (op == "stop_motion") {
            resp["stopped"] = e.stop_motion(j.value("source", "上位机"));
        } else if (op == "trigger_power") {
            resp["phase"] = e.trigger_power(j.value("command", "toggle"), j.value("source", "上位机"));
        } else if (op == "trigger_recovery") {
            resp["phase"] = e.trigger_recovery(j.value("source", "上位机"));
        } else if (op == "set_velocity_limits") {
            PostureVelocityLimits bi, cr;
            const auto& bj = j.at("biped");
            bi = {bj.value("vx_fwd", 0.3), bj.value("vx_rev", 0.2), bj.value("vy_max", 0.2), bj.value("wz_max", 0.3), bj.value("ramp_seconds", 0.8)};
            const auto& cj = j.at("crawl");
            cr = {cj.value("vx_fwd", 0.3), cj.value("vx_rev", 0.3), cj.value("vy_max", 0.2), cj.value("wz_max", 0.3), cj.value("ramp_seconds", 0.8)};
            e.set_velocity_limits(bi, cr);
        } else if (op == "gamepad_tuning") {
            e.update_gamepad_tuning(j.value("deadzone", -1.0), j.value("filter_alpha", -1.0), j.value("ramp_seconds", -1.0));
        } else if (op == "gamepad_refresh") {
            auto gp = e.refresh_gamepad();
            resp["connected"] = gp.connected;
            resp["name"] = gp.name;
            resp["error"] = gp.error;
        } else if (op == "set_imu_mount") {
            e.set_imu_mount_rpy_deg(j.value("roll_deg", 0.0), j.value("pitch_deg", 0.0), j.value("yaw_deg", 0.0));
        } else if (op == "zero_imu_yaw") {
            e.zero_imu_yaw();
        } else if (op == "set_servo_torque") {
            e.set_servo_torque(j.at("enabled").get<bool>());
        } else if (op == "clear_faults") {
            e.clear_faults();
        } else if (op == "clear_micro_passed") {
            e.clear_micro_passed();
        } else if (op == "read_registers") {
            auto r = e.read_motor_registers(j.at("joint").get<std::string>());
            if (r.valid) {
                resp["registers"] = {
                    {"CTRL_MODE", r.ctrl_mode}, {"PMAX", r.pmax}, {"VMAX", r.vmax},
                    {"TMAX", r.tmax}, {"TIMEOUT", r.timeout}, {"sw_ver", r.sw_ver}, {"SN", r.sn},
                };
            } else {
                resp["registers"] = json::object();
            }
        } else {
            throw std::invalid_argument("Unknown op: " + op);
        }
        return alloc_cstr(resp.dump());
    } catch (const std::exception& e) {
        set_error(e.what());
        return nullptr;
    }
}

char* pikachu_engine_get_telemetry_json(PikachuEngineHandle* eng) {
    clear_error();
    try {
        if (!eng) throw std::invalid_argument("null engine");
        return alloc_cstr(eng->engine->telemetry_json());
    } catch (const std::exception& e) {
        set_error(e.what());
        return nullptr;
    }
}

char* pikachu_engine_get_snapshot_json(PikachuEngineHandle* eng) {
    clear_error();
    try {
        if (!eng) throw std::invalid_argument("null engine");
        auto snap = eng->engine->latest_snapshot();
        // Rebuild lightweight JSON for HardwareSnapshot reconstruction on Python side
        json dm = json::object();
        json sv = json::object();
        // Note: telemetry already provides joints; here we expose raw policy arrays + imu + dm/servo arrays
        json out = {
            {"timestamp_s", snap.timestamp_s},
            {"sim_time_s", snap.sim_time_s},
            {"source", snap.source},
            {"contacts_count", snap.contacts_count},
            {"base_pos_w", snap.has_base_pos ? json(snap.base_pos_w) : json(nullptr)},
            {"q_policy", snap.q_policy},
            {"dq_policy", snap.dq_policy},
            {"tau_policy", snap.tau_policy},
            {"t_mos_policy", snap.t_mos_policy},
            {"t_rotor_policy", snap.t_rotor_policy},
            {"err_policy", snap.err_policy},
            {"online_policy", snap.online_policy},
            {"dm_online_count", snap.dm_online_count},
            {"dm_max_age_ms", snap.dm_max_age_ms},
            {"servo_online_count", snap.servo_online_count},
            {"imu", {
                {"quat_wxyz", snap.imu.quat_wxyz},
                {"gyro_rad_s", snap.imu.gyro_rad_s},
                {"acc_m_s2", snap.imu.acc_m_s2},
                {"rate_hz", snap.imu.rate_hz},
                {"online", snap.imu.online},
                {"age_ms", snap.imu.age_ms},
            }},
        };
        json dm_arr = json::array();
        json sv_arr = json::array();
        for (int p = 0; p < kNumJoints; ++p) {
            const auto& m = snap.dm_by_policy[p];
            dm_arr.push_back({
                {"q", m.q}, {"dq", m.dq}, {"tau", m.tau}, {"t_mos", m.t_mos},
                {"t_rotor", m.t_rotor}, {"err", m.err}, {"online", m.online},
                {"enabled", m.enabled}, {"age_ms", m.age_ms},
            });
            const auto& s = snap.servo_by_policy[p];
            sv_arr.push_back({
                {"id", s.servo_id}, {"q", s.q}, {"dq", s.dq}, {"raw_ticks", s.raw_ticks},
                {"voltage", s.voltage}, {"temp", s.temp}, {"status", s.status},
                {"torque_enabled", s.torque_enabled}, {"online", s.online},
                {"age_ms", s.age_ms}, {"calibrated", s.calibrated}, {"error", s.error},
            });
        }
        out["dm_by_policy"] = std::move(dm_arr);
        out["servo_by_policy"] = std::move(sv_arr);
        return alloc_cstr(out.dump());
    } catch (const std::exception& e) {
        set_error(e.what());
        return nullptr;
    }
}

char* pikachu_engine_drain_blackbox_json(PikachuEngineHandle* eng, int max_frames) {
    clear_error();
    try {
        if (!eng) throw std::invalid_argument("null engine");
        auto frames = eng->engine->drain_blackbox_frames(static_cast<size_t>(std::max(1, max_frames)));
        json arr = json::array();
        for (const auto& f : frames) {
            arr.push_back({
                {"t_s", f.t_s},
                {"fsm_state", deploy_state_name(f.fsm_state)},
                {"active_policy", std::string(f.active_policy)},
                {"q", std::vector<float>(f.q, f.q + kNumJoints)},
                {"dq", std::vector<float>(f.dq, f.dq + kNumJoints)},
                {"tau", std::vector<float>(f.tau, f.tau + kNumJoints)},
                {"q_target", std::vector<float>(f.q_target, f.q_target + kNumJoints)},
                {"kp", std::vector<float>(f.kp, f.kp + kNumJoints)},
                {"kd", std::vector<float>(f.kd, f.kd + kNumJoints)},
                {"dq_target", std::vector<float>(f.dq_target, f.dq_target + kNumJoints)},
                {"tau_ff", std::vector<float>(f.tau_ff, f.tau_ff + kNumJoints)},
                {"t_mos", std::vector<float>(f.t_mos, f.t_mos + kNumJoints)},
                {"t_rotor", std::vector<float>(f.t_rotor, f.t_rotor + kNumJoints)},
                {"err", std::vector<int32_t>(f.err, f.err + kNumJoints)},
                {"data_age_ms", std::vector<float>(f.data_age_ms, f.data_age_ms + kNumJoints)},
                {"imu_quat_wxyz", std::vector<double>(f.imu_quat_wxyz, f.imu_quat_wxyz + 4)},
                {"imu_gyro_b", std::vector<double>(f.imu_gyro_b, f.imu_gyro_b + 3)},
                {"imu_acc_b", std::vector<double>(f.imu_acc_b, f.imu_acc_b + 3)},
                {"imu_age_ms", f.imu_age_ms},
                {"cmd_vel", std::vector<float>(f.cmd_vel, f.cmd_vel + 3)},
                {"servo_ticks", std::vector<int32_t>(f.servo_ticks, f.servo_ticks + kNumServos)},
                {"servo_torque", std::vector<bool>{f.servo_torque[0] != 0, f.servo_torque[1] != 0, f.servo_torque[2] != 0}},
                {"servo_passive", f.servo_passive != 0},
                {"estop_active", f.estop_active != 0},
                {"reason", std::string(f.reason)},
            });
        }
        return alloc_cstr(arr.dump());
    } catch (const std::exception& e) {
        set_error(e.what());
        return nullptr;
    }
}

char* pikachu_engine_drain_logs_json(PikachuEngineHandle* eng, int max_events) {
    clear_error();
    try {
        if (!eng) throw std::invalid_argument("null engine");
        auto evs = eng->engine->drain_log_events(static_cast<size_t>(std::max(1, max_events)));
        json arr = json::array();
        for (const auto& e : evs) {
            arr.push_back({{"level", e.level}, {"source", e.source}, {"message", e.message}});
        }
        return alloc_cstr(arr.dump());
    } catch (const std::exception& e) {
        set_error(e.what());
        return nullptr;
    }
}

int pikachu_engine_step_control_once(PikachuEngineHandle* eng, int substeps, int sync_policy) {
    clear_error();
    try {
        if (!eng) throw std::invalid_argument("null engine");
        eng->engine->step_control_once(substeps, sync_policy != 0, -1.0);
        return 0;
    } catch (const std::exception& e) {
        set_error(e.what());
        return -1;
    }
}

int pikachu_engine_step_policy_once(
    PikachuEngineHandle* eng, float* out_q23, float* out_kp_scale, float* out_kd_scale) {
    clear_error();
    try {
        if (!eng) throw std::invalid_argument("null engine");
        auto out = eng->engine->step_policy_once();
        if (out_q23) std::memcpy(out_q23, out.target_q.data(), kNumJoints * sizeof(float));
        if (out_kp_scale) *out_kp_scale = out.kp_scale;
        if (out_kd_scale) *out_kd_scale = out.kd_scale;
        return 0;
    } catch (const std::exception& e) {
        set_error(e.what());
        return -1;
    }
}

}  // extern "C"
