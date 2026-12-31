#include "pikachu_rt/mlp_engine.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

#if defined(__AVX2__)
#include <immintrin.h>
#endif

namespace pikachu_rt {

namespace {

inline int pad8(int n) {
    return (n + 7) & ~7;
}

#if defined(__AVX2__)
inline float hsum256_ps(__m256 v) {
    __m128 vlow = _mm256_castps256_ps128(v);
    __m128 vhigh = _mm256_extractf128_ps(v, 1);
    vlow = _mm_add_ps(vlow, vhigh);
    __m128 shuf = _mm_movehdup_ps(vlow);
    __m128 sums = _mm_add_ps(vlow, shuf);
    shuf = _mm_movehl_ps(shuf, sums);
    sums = _mm_add_ss(sums, shuf);
    return _mm_cvtss_f32(sums);
}
#endif

inline float apply_act_scalar(float x, ActivationType act, float alpha) {
    switch (act) {
        case ActivationType::NONE: return x;
        case ActivationType::ELU: return x >= 0.0f ? x : alpha * std::expm1(x);
        case ActivationType::RELU: return x > 0.0f ? x : 0.0f;
        case ActivationType::TANH: return std::tanh(x);
    }
    return x;
}

void dense_forward(const DenseLayer& layer, const float* __restrict x, float* __restrict y) {
    const int out_dim = layer.out_dim;
    const int pin = layer.padded_in;
    const float* __restrict W = layer.weights.data;
    const float* __restrict b = layer.bias.data;

#if defined(__AVX2__) && defined(__FMA__)
    int r = 0;
    // Process 4 output rows at once to maximize register reuse of input vector x
    for (; r + 3 < out_dim; r += 4) {
        const float* __restrict w0 = W + static_cast<size_t>(r + 0) * pin;
        const float* __restrict w1 = W + static_cast<size_t>(r + 1) * pin;
        const float* __restrict w2 = W + static_cast<size_t>(r + 2) * pin;
        const float* __restrict w3 = W + static_cast<size_t>(r + 3) * pin;

        __m256 acc0 = _mm256_setzero_ps();
        __m256 acc1 = _mm256_setzero_ps();
        __m256 acc2 = _mm256_setzero_ps();
        __m256 acc3 = _mm256_setzero_ps();

        for (int c = 0; c < pin; c += 8) {
            __m256 vx = _mm256_load_ps(x + c);
            acc0 = _mm256_fmadd_ps(_mm256_load_ps(w0 + c), vx, acc0);
            acc1 = _mm256_fmadd_ps(_mm256_load_ps(w1 + c), vx, acc1);
            acc2 = _mm256_fmadd_ps(_mm256_load_ps(w2 + c), vx, acc2);
            acc3 = _mm256_fmadd_ps(_mm256_load_ps(w3 + c), vx, acc3);
        }
        y[r + 0] = apply_act_scalar(hsum256_ps(acc0) + b[r + 0], layer.act, layer.act_alpha);
        y[r + 1] = apply_act_scalar(hsum256_ps(acc1) + b[r + 1], layer.act, layer.act_alpha);
        y[r + 2] = apply_act_scalar(hsum256_ps(acc2) + b[r + 2], layer.act, layer.act_alpha);
        y[r + 3] = apply_act_scalar(hsum256_ps(acc3) + b[r + 3], layer.act, layer.act_alpha);
    }
    for (; r < out_dim; ++r) {
        const float* __restrict wr = W + static_cast<size_t>(r) * pin;
        __m256 acc = _mm256_setzero_ps();
        for (int c = 0; c < pin; c += 8) {
            acc = _mm256_fmadd_ps(_mm256_load_ps(wr + c), _mm256_load_ps(x + c), acc);
        }
        y[r] = apply_act_scalar(hsum256_ps(acc) + b[r], layer.act, layer.act_alpha);
    }
#else
    for (int r = 0; r < out_dim; ++r) {
        const float* __restrict wr = W + static_cast<size_t>(r) * pin;
        float sum = b[r];
        for (int c = 0; c < layer.in_dim; ++c) {
            sum += wr[c] * x[c];
        }
        y[r] = apply_act_scalar(sum, layer.act, layer.act_alpha);
    }
#endif
}

}  // namespace

AlignedBuffer::~AlignedBuffer() { free(); }

AlignedBuffer::AlignedBuffer(AlignedBuffer&& other) noexcept
    : data(other.data), count(other.count) {
    other.data = nullptr;
    other.count = 0;
}

AlignedBuffer& AlignedBuffer::operator=(AlignedBuffer&& other) noexcept {
    if (this != &other) {
        free();
        data = other.data;
        count = other.count;
        other.data = nullptr;
        other.count = 0;
    }
    return *this;
}

void AlignedBuffer::allocate(size_t n) {
    free();
    if (n == 0) return;
    size_t bytes = ((n * sizeof(float) + 63) / 64) * 64;
    void* ptr = nullptr;
    if (posix_memalign(&ptr, 64, bytes) != 0 || !ptr) {
        throw std::bad_alloc();
    }
    std::memset(ptr, 0, bytes);
    data = static_cast<float*>(ptr);
    count = n;
}

void AlignedBuffer::free() {
    if (data) {
        std::free(data);
        data = nullptr;
        count = 0;
    }
}

void FastMlpModel::configure(
    const std::string& name,
    int obs_dim,
    int action_dim,
    const float* norm_mean,
    const float* norm_inv_std) {
    name_ = name;
    obs_dim_ = obs_dim;
    action_dim_ = action_dim;
    padded_obs_ = pad8(obs_dim);
    layers_.clear();
    ready_ = false;
    has_norm_ = (norm_mean != nullptr && norm_inv_std != nullptr);
    if (has_norm_) {
        norm_mean_.allocate(padded_obs_);
        norm_inv_std_.allocate(padded_obs_);
        std::memcpy(norm_mean_.data, norm_mean, static_cast<size_t>(obs_dim) * sizeof(float));
        std::memcpy(norm_inv_std_.data, norm_inv_std, static_cast<size_t>(obs_dim) * sizeof(float));
    } else {
        norm_mean_.free();
        norm_inv_std_.free();
    }
}

void FastMlpModel::add_layer(
    int in_dim,
    int out_dim,
    const float* weight_row_major,
    const float* bias,
    ActivationType act,
    float act_alpha) {
    DenseLayer layer;
    layer.in_dim = in_dim;
    layer.out_dim = out_dim;
    layer.padded_in = pad8(in_dim);
    layer.act = act;
    layer.act_alpha = act_alpha;
    layer.weights.allocate(static_cast<size_t>(out_dim) * static_cast<size_t>(layer.padded_in));
    layer.bias.allocate(static_cast<size_t>(pad8(out_dim)));
    for (int r = 0; r < out_dim; ++r) {
        std::memcpy(
            layer.weights.data + static_cast<size_t>(r) * layer.padded_in,
            weight_row_major + static_cast<size_t>(r) * in_dim,
            static_cast<size_t>(in_dim) * sizeof(float));
    }
    std::memcpy(layer.bias.data, bias, static_cast<size_t>(out_dim) * sizeof(float));
    layers_.push_back(std::move(layer));
}

void FastMlpModel::finalize() {
    if (layers_.empty()) {
        throw std::runtime_error("FastMlpModel " + name_ + " has no layers");
    }
    int max_dim = padded_obs_;
    for (const auto& l : layers_) {
        max_dim = std::max(max_dim, pad8(l.in_dim));
        max_dim = std::max(max_dim, pad8(l.out_dim));
    }
    scratch_a_.allocate(static_cast<size_t>(max_dim));
    scratch_b_.allocate(static_cast<size_t>(max_dim));
    ready_ = true;
}

void FastMlpModel::infer(const float* obs, float* out) const {
    if (!ready_) {
        throw std::runtime_error("FastMlpModel not finalized: " + name_);
    }
    float* cur = scratch_a_.data;
    float* nxt = scratch_b_.data;

    // Input copy / normalize + zero-pad tail to padded_obs_
    if (has_norm_) {
        const float* mean = norm_mean_.data;
        const float* invs = norm_inv_std_.data;
        for (int i = 0; i < obs_dim_; ++i) {
            cur[i] = (obs[i] - mean[i]) * invs[i];
        }
    } else {
        std::memcpy(cur, obs, static_cast<size_t>(obs_dim_) * sizeof(float));
    }
    for (int i = obs_dim_; i < padded_obs_; ++i) {
        cur[i] = 0.0f;
    }

    for (size_t li = 0; li < layers_.size(); ++li) {
        const auto& layer = layers_[li];
        dense_forward(layer, cur, nxt);
        int pout = pad8(layer.out_dim);
        for (int i = layer.out_dim; i < pout; ++i) {
            nxt[i] = 0.0f;
        }
        std::swap(cur, nxt);
    }

    std::memcpy(out, cur, static_cast<size_t>(action_dim_) * sizeof(float));
}

}  // namespace pikachu_rt
