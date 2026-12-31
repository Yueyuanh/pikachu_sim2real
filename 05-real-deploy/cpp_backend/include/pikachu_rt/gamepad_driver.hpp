#pragma once

#include "pikachu_rt/types.hpp"

#include <array>
#include <string>
#include <vector>

namespace pikachu_rt {

struct GamepadSnapshotCpp {
    bool connected = false;
    std::string name;
    std::string path;
    std::vector<float> axes;
    std::vector<bool> buttons;
    int battery_percent = -1;
    std::string error;
};

struct DriveMappingCpp {
    int forward_axis = 1;
    int lateral_axis = 0;
    int turn_axis = 2;
    double deadzone = 0.12;
    double filter_alpha = 1.0;
    double fraction = 1.0;
    double turn_fraction = 1.0;
    double ramp_seconds = 0.80;
};

struct GamepadCommandCpp {
    GamepadSnapshotCpp snapshot;
    bool has_velocity_cmd = false;
    std::array<float, 3> velocity_cmd{0.0f, 0.0f, 0.0f};
    std::string action;  // "" | "stop" | "shutdown" | "posture" | "reset" | "startup"
    bool armed = false;
    bool active = false;
};

/**
 * Pure C++ Linux /dev/input/js* reader + DriveGate + GamepadActions.
 * Zero GIL, instant LT E-STOP and RT damping directly in the C++ RT loop.
 */
class LinuxGamepadDriver {
public:
    explicit LinuxGamepadDriver(const DriveMappingCpp& mapping = DriveMappingCpp{});
    ~LinuxGamepadDriver();

    void close();
    void refresh();
    void reset_gate();

    void update_tuning(double deadzone, double filter_alpha, double ramp_seconds);
    const DriveMappingCpp& mapping() const { return mapping_; }

    GamepadCommandCpp poll_command(
        bool enabled,
        bool blocked,
        const PostureVelocityLimits& limits,
        double dt,
        double now);

    // Optional external snapshot injection for headless testing
    void set_mock_snapshot(const GamepadSnapshotCpp& snap, bool use_mock);

private:
    DriveMappingCpp mapping_;
    int fd_ = -1;
    std::string path_;
    std::string name_;
    std::string error_ = "等待接收机";
    std::vector<float> axes_;
    std::vector<bool> buttons_;
    int battery_ = -1;
    double next_probe_s_ = 0.0;
    double next_battery_s_ = 0.0;

    // DriveGate state
    bool gate_armed_ = false;
    bool gate_active_ = false;
    std::array<double, 3> filtered_target_{0.0, 0.0, 0.0};
    std::array<double, 3> speed_{0.0, 0.0, 0.0};

    // GamepadActions state
    std::vector<bool> prev_buttons_;
    bool actions_ready_ = false;
    bool has_rb_started_ = false;
    double rb_started_s_ = 0.0;
    bool rb_fired_ = false;

    // Mock override
    bool use_mock_ = false;
    GamepadSnapshotCpp mock_snap_;

    void try_open();
    GamepadSnapshotCpp poll_raw(double now);
    int read_battery_percent() const;
};

}  // namespace pikachu_rt
