#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct PikachuBundleHandle PikachuBundleHandle;
typedef struct PikachuEngineHandle PikachuEngineHandle;

// Simulation bridge callback types (used only when target != "real")
typedef int (*PikachuSimReadCb)(void* user_data, const char** out_json);
typedef int (*PikachuSimStepCb)(void* user_data, const char* req_json, const char** out_json);
typedef int (*PikachuSimSimpleCb)(void* user_data, const char* req_json, const char** out_json);

typedef struct {
    void* user_data;
    PikachuSimReadCb read_snapshot;
    PikachuSimStepCb send_mit_batch;
    PikachuSimSimpleCb enable_motors;
    PikachuSimSimpleCb disable_all;
    PikachuSimSimpleCb set_servo_torque;
    PikachuSimSimpleCb reset_sim;
} PikachuSimCallbacks;

// Last error string (thread-local, valid until next C API call on same thread)
const char* pikachu_rt_last_error(void);
void pikachu_rt_free_string(char* s);

// ---------------------------------------------------------------------------
// Bundle builder (loads ONNX MLP weights & motion clips once into C++)
// ---------------------------------------------------------------------------
PikachuBundleHandle* pikachu_bundle_create(const char* meta_json);
void pikachu_bundle_destroy(PikachuBundleHandle* h);

int pikachu_bundle_set_model_header(
    PikachuBundleHandle* h,
    const char* model_key,
    int obs_dim,
    int action_dim,
    const float* norm_mean,      // NULL if no normalizer
    const float* norm_inv_std);  // NULL if no normalizer

int pikachu_bundle_add_model_layer(
    PikachuBundleHandle* h,
    const char* model_key,
    int in_dim,
    int out_dim,
    const float* weight_row_major,
    const float* bias,
    int act_type,     // 0=NONE, 1=ELU, 2=RELU, 3=TANH
    float act_alpha);

int pikachu_bundle_finalize_model(PikachuBundleHandle* h, const char* model_key);

int pikachu_bundle_set_motion_clip(
    PikachuBundleHandle* h,
    const char* clip_key,  // "down" | "up"
    int total_frames,
    int num_bodies,
    int anchor_idx,
    const float* joint_pos,
    const float* joint_vel,
    const double* body_pos_w,
    const double* body_quat_w,
    const double* body_lin_vel_w,
    const double* body_ang_vel_w);

// Direct standalone MLP inference (for parity tests & micro-benchmarks)
int pikachu_bundle_infer_model(
    PikachuBundleHandle* h,
    const char* model_key,
    const float* obs,
    int obs_len,
    float* out_action,
    int action_len,
    double* out_infer_us);

// ---------------------------------------------------------------------------
// Engine lifecycle & control
// ---------------------------------------------------------------------------
PikachuEngineHandle* pikachu_engine_create(
    const char* config_json,
    PikachuBundleHandle* bundle,
    const PikachuSimCallbacks* sim_cbs);  // NULL for target == "real"

void pikachu_engine_destroy(PikachuEngineHandle* eng);

int pikachu_engine_open(PikachuEngineHandle* eng);
int pikachu_engine_start_loops(PikachuEngineHandle* eng);
int pikachu_engine_stop(PikachuEngineHandle* eng);

// Generic JSON command dispatcher (operator actions, mode changes, etc.)
// Returns newly allocated JSON string (caller frees with pikachu_rt_free_string), or NULL on error.
char* pikachu_engine_command(PikachuEngineHandle* eng, const char* cmd_json);

// High-frequency lightweight calls
void pikachu_engine_operator_heartbeat(PikachuEngineHandle* eng);
void pikachu_engine_set_blackbox_healthy(PikachuEngineHandle* eng, int healthy);
double pikachu_engine_emergency_stop(PikachuEngineHandle* eng, const char* reason);

// Poll telemetry / blackbox / logs / snapshot as JSON (caller frees with pikachu_rt_free_string)
char* pikachu_engine_get_telemetry_json(PikachuEngineHandle* eng);
char* pikachu_engine_get_snapshot_json(PikachuEngineHandle* eng);
char* pikachu_engine_drain_blackbox_json(PikachuEngineHandle* eng, int max_frames);
char* pikachu_engine_drain_logs_json(PikachuEngineHandle* eng, int max_events);

// Deterministic single step for headless tests
int pikachu_engine_step_control_once(PikachuEngineHandle* eng, int substeps, int sync_policy);
int pikachu_engine_step_policy_once(PikachuEngineHandle* eng, float* out_q23, float* out_kp_scale, float* out_kd_scale);

#ifdef __cplusplus
}
#endif
