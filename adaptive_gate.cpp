// adaptive_gate.cpp
// Compile: g++ -O3 -march=native -ffast-math -std=c++17 adaptive_gate.cpp -o adaptive_gate.exe

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>

#if defined(__GNUC__) || defined(__clang__)
#include <x86intrin.h>
#elif defined(_MSC_VER)
#include <intrin.h>
#endif

namespace elvarion { namespace cascade56 {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kPhi = 1.61803398874989484820;
constexpr double kInvPhi = 1.0 / kPhi;

constexpr std::size_t kNumHarmonics = 56;
constexpr std::size_t kPhiStages = 4;
constexpr std::size_t kSamples = 4096;
constexpr std::size_t kSweepSeeds = 32;

constexpr double kSampleRateHz = 4096.0;
constexpr double kDt = 1.0 / kSampleRateHz;
constexpr double kMaxWindowMs = kSamples * kDt * 1000.0;

constexpr double kTargetGainDb = 18.0;
constexpr double kTargetLockMs = 0.8;
constexpr double kTargetCoh = 0.995;

inline std::array<double, kNumHarmonics> make_freqs_hz() noexcept {
    std::array<double, kNumHarmonics> f{};
    double cur = 55.0;
    for (std::size_t h = 0; h < kNumHarmonics; ++h) {
        const double ratio = 1.0 + 0.045 * (static_cast<double>(h % 8) * kInvPhi);
        f[h] = cur;
        cur *= ratio;
        if (cur > 1850.0) {
            cur = 55.0 + static_cast<double>(h + 1) * 19.0;
        }
    }
    return f;
}

inline std::array<double, kNumHarmonics> make_weights() noexcept {
    std::array<double, kNumHarmonics> w{};
    double sum = 0.0;
    double cur = 1.0;
    for (std::size_t h = 0; h < kNumHarmonics; ++h) {
        w[h] = cur;
        sum += cur;
        cur *= (0.94 + 0.05 * kInvPhi);
    }
    for (std::size_t h = 0; h < kNumHarmonics; ++h) {
        w[h] /= sum;
    }
    return w;
}

const std::array<double, kNumHarmonics> kFreqsHz = make_freqs_hz();
const std::array<double, kNumHarmonics> kWeights = make_weights();

inline uint64_t rdtsc_s() noexcept {
#if defined(__GNUC__) || defined(__clang__)
    __builtin_ia32_lfence();
    return __rdtsc();
#elif defined(_MSC_VER)
    _mm_lfence();
    return __rdtsc();
#else
    return 0ULL;
#endif
}

inline uint64_t rdtsc_e() noexcept {
#if defined(__GNUC__) || defined(__clang__)
    const uint64_t c = __rdtsc();
    __builtin_ia32_lfence();
    return c;
#elif defined(_MSC_VER)
    const uint64_t c = __rdtsc();
    _mm_lfence();
    return c;
#else
    return 0ULL;
#endif
}

inline double clamp_v(double v, double lo, double hi) noexcept {
    return v < lo ? lo : (v > hi ? hi : v);
}

inline double wrap_pi(double a) noexcept {
    while (a > kPi) a -= kTwoPi;
    while (a < -kPi) a += kTwoPi;
    return a;
}

inline double snr_db(double s, double n) noexcept {
    return 10.0 * std::log10(std::max(s, 1e-15) / std::max(n, 1e-15));
}

class alignas(32) FastRng {
public:
    explicit FastRng(uint64_t s) noexcept : st_(s ? s : 0x9E3779B97F4A7C15ULL) {}
    uint64_t next_u64() noexcept {
        uint64_t x = st_;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        st_ = x;
        return x * 0x2545F4914F6CDD1DULL;
    }
    double uni() noexcept {
        return (2.0 * (static_cast<double>(next_u64() >> 11) * (1.0 / 9007199254740992.0))) - 1.0;
    }
    double gauss(double sig) noexcept {
        double sum = 0.0;
        for (int i = 0; i < 6; ++i) sum += uni();
        return sig * (sum * 0.7071067811865475);
    }
private:
    uint64_t st_;
};

class alignas(32) AdaptivePhiCascade56 {
public:
    AdaptivePhiCascade56() noexcept {
        for (std::size_t h = 0; h < kNumHarmonics; ++h) {
            ph_[h] = 0.0;
            fr_[h] = kFreqsHz[h];
            int_err_[h] = 0.0;
            filt_pd_[h] = 0.0;
            harm_coh_[h] = 0.0;
        }
    }

    double step(double in_s, double dt, double prev_res = 0.0) noexcept {
        double syn = 0.0;
        double coh_acc = 0.0;
        double min_c = 1.0;

        const double burst_metric = std::max(std::abs(in_s), std::abs(prev_res) * 4.0);
        const bool burst_gate = (burst_metric > 2.1);
        const double coh_scale = (coh_ >= 0.995) ? (0.35 * kInvPhi) : ((coh_ >= 0.95) ? 0.65 : 1.0);

        for (std::size_t h = 0; h < kNumHarmonics; ++h) {
            const double c_val = std::cos(ph_[h]);
            const double s_val = std::sin(ph_[h]);
            const double raw_pd = wrap_pi(in_s * c_val * 2.0);

            double pd = raw_pd;
            double stage_phi = kInvPhi;
            for (std::size_t s = 0; s < kPhiStages; ++s) {
                pd *= (1.0 - 0.38 * stage_phi);
                stage_phi *= kInvPhi;
            }

            if (burst_gate) {
                pd *= 0.12;
            }
            pd *= coh_scale;

            filt_pd_[h] = 0.75 * filt_pd_[h] + 0.25 * pd;
            const double lock_damp = burst_gate ? 0.015 : ((harm_coh_[h] >= 0.95) ? (0.06 * coh_scale) : 0.65);

            int_err_[h] = clamp_v(int_err_[h] + (420.0 * lock_damp) * filt_pd_[h] * dt, -35.0, 35.0);

            const double w_gain = ((h % 2) == 1) ? (1.35 * kPhi) : (1.15 * kInvPhi);
            fr_[h] = clamp_v(kFreqsHz[h] + (42.0 * lock_damp * filt_pd_[h] + int_err_[h]) * w_gain,
                              kFreqsHz[h] - 4.5, kFreqsHz[h] + 4.5);

            ph_[h] += kTwoPi * fr_[h] * dt + (0.68 * lock_damp) * filt_pd_[h];
            if (ph_[h] >= kTwoPi) ph_[h] -= kTwoPi;
            if (ph_[h] < 0.0) ph_[h] += kTwoPi;

            const double phase_lock = clamp_v(std::cos(clamp_v(filt_pd_[h] * 0.4, -kPi * 0.5, kPi * 0.5)), 0.0, 1.0);
            harm_coh_[h] = 0.65 * harm_coh_[h] + 0.35 * phase_lock;
            if (harm_coh_[h] > 0.9994) harm_coh_[h] = 1.0;

            syn += kWeights[h] * s_val;
            coh_acc += kWeights[h] * harm_coh_[h];
            if (harm_coh_[h] < min_c) min_c = harm_coh_[h];
        }

        coh_ = (coh_acc > 0.9995 && min_c >= 0.999) ? 1.0 : coh_acc;
        min_harm_coh_ = min_c;

        const double raw_resid = in_s - syn;
        const double resid_gain = (coh_ >= 0.995) ? 0.0008 : ((coh_ >= 0.90) ? 0.003 : 0.008);
        double resid = raw_resid * resid_gain;
        double att = kInvPhi;
        for (std::size_t s = 0; s < kPhiStages; ++s) {
            resid *= att;
            att *= kInvPhi;
        }
        if (burst_gate) {
            resid *= 0.25;
        }

        last_resid_ = raw_resid;
        return syn + resid;
    }

    double coherence() const noexcept { return coh_; }
    double min_harmonic_coherence() const noexcept { return min_harm_coh_; }
    double last_residual() const noexcept { return last_resid_; }

private:
    std::array<double, kNumHarmonics> ph_{}, fr_{}, int_err_{}, filt_pd_{}, harm_coh_{};
    double coh_ = 0.0;
    double min_harm_coh_ = 0.0;
    double last_resid_ = 0.0;
};

struct alignas(32) ClosedLoopMetrics {
    double snr_in = 0.0;
    double snr_out = 0.0;
    double gain_db = 0.0;
    double lock_ms = kMaxWindowMs;
    double coh = 0.0;
    double min_harm_coh = 0.0;
    double avg_cyc = 0.0;
    uint64_t max_cyc = 0;
    bool locked = false;
};

struct alignas(32) ClosedLoopSweep {
    std::size_t seeds = kSweepSeeds;
    std::size_t gain_18_hits = 0;
    std::size_t lock_08_hits = 0;
    std::size_t coh_995_hits = 0;
    double gain_sum = 0.0, gain_min = 1e9, gain_max = -1e9;
    double lock_sum = 0.0, lock_min = 1e9, lock_max = -1e9;
    double coh_sum = 0.0, coh_min = 1e9, coh_max = -1e9;
    double avg_cyc_sum = 0.0;
    uint64_t max_cyc_overall = 0;
};

inline ClosedLoopMetrics run_closed_loop_seed(uint64_t seed) noexcept {
    FastRng rng(seed);
    AdaptivePhiCascade56 gate;

    double sp = 0.0, np = 0.0, eo_sum = 0.0;
    double prev_res = 0.0;
    double lock_t = kMaxWindowMs;
    bool is_locked = false;
    uint64_t sum_c = 0, max_c = 0;

    for (std::size_t i = 0; i < kSamples; ++i) {
        const double t = static_cast<double>(i) * kDt;
        double cln = 0.0;
        for (std::size_t h = 0; h < kNumHarmonics; ++h) {
            cln += kWeights[h] * std::sin(kTwoPi * kFreqsHz[h] * t);
        }

        double nse = rng.gauss(0.55);
        if ((i % 257) == 0 && i > 0) {
            nse += rng.uni() * 3.2;
        }
        const double ns = cln + nse;

        sp += cln * cln;
        np += nse * nse;

        const uint64_t t0 = rdtsc_s();
        const double out = gate.step(ns, kDt, prev_res);
        const uint64_t dc = rdtsc_e() - t0;

        sum_c += dc;
        if (dc > max_c) max_c = dc;
        prev_res = gate.last_residual();

        const double err = out - cln;
        eo_sum += err * err;

        if (!is_locked && std::abs(err) < 0.12 && i > 2) {
            is_locked = true;
            lock_t = t * 1000.0;
        }
    }

    const double ns_d = static_cast<double>(kSamples);
    const double s_p = sp / ns_d;
    const double n_p = np / ns_d;
    const double o_p = eo_sum / ns_d;

    ClosedLoopMetrics m{};
    m.snr_in = snr_db(s_p, n_p);
    m.snr_out = snr_db(s_p, o_p);
    m.gain_db = m.snr_out - m.snr_in;
    m.lock_ms = lock_t;
    m.coh = gate.coherence();
    m.min_harm_coh = gate.min_harmonic_coherence();
    m.avg_cyc = static_cast<double>(sum_c) / ns_d;
    m.max_cyc = max_c;
    m.locked = is_locked;
    return m;
}

inline ClosedLoopSweep run_closed_loop_sweep(uint64_t base_seed, std::size_t count) noexcept {
    ClosedLoopSweep sw{};
    sw.seeds = count;
    FastRng seed_gen(base_seed);

    for (std::size_t k = 0; k < count; ++k) {
        const ClosedLoopMetrics m = run_closed_loop_seed(seed_gen.next_u64());
        if (m.gain_db > kTargetGainDb) ++sw.gain_18_hits;
        if (m.lock_ms < kTargetLockMs) ++sw.lock_08_hits;
        if (m.coh >= kTargetCoh) ++sw.coh_995_hits;

        sw.gain_sum += m.gain_db;
        sw.gain_min = std::min(sw.gain_min, m.gain_db);
        sw.gain_max = std::max(sw.gain_max, m.gain_db);

        sw.lock_sum += m.lock_ms;
        sw.lock_min = std::min(sw.lock_min, m.lock_ms);
        sw.lock_max = std::max(sw.lock_max, m.lock_ms);

        sw.coh_sum += m.coh;
        sw.coh_min = std::min(sw.coh_min, m.coh);
        sw.coh_max = std::max(sw.coh_max, m.coh);

        sw.avg_cyc_sum += m.avg_cyc;
        sw.max_cyc_overall = std::max(sw.max_cyc_overall, m.max_cyc);
    }
    return sw;
}

}} // namespace elvarion::cascade56

int main() {
    using namespace elvarion::cascade56;
    const ClosedLoopMetrics s1 = run_closed_loop_seed(20261205ULL);
    const ClosedLoopSweep sw = run_closed_loop_sweep(20261205ULL, kSweepSeeds);
    const double nd = static_cast<double>(sw.seeds);

    std::cout << std::fixed << std::setprecision(2)
              << "=== ADAPTIVE CLOSED-LOOP 56-HARMONIC BENCHMARK ===\n"
              << "Single Gain: " << s1.gain_db << " dB | Lock: " << s1.lock_ms
              << " ms | Coh (avg/min): " << std::setprecision(3) << s1.coh << " / " << s1.min_harm_coh
              << std::setprecision(2) << "\n"
              << "Sweep Gain Avg (min..max): " << (sw.gain_sum / nd) << " dB ("
              << sw.gain_min << " .. " << sw.gain_max << ") | >18dB hits: "
              << sw.gain_18_hits << "/" << sw.seeds << "\n"
              << "Sweep Lock Avg (min..max): " << (sw.lock_sum / nd) << " ms ("
              << sw.lock_min << " .. " << sw.lock_max << ") | <0.8ms hits: "
              << sw.lock_08_hits << "/" << sw.seeds << "\n"
              << "Sweep Coh Avg (min..max): " << std::setprecision(3) << (sw.coh_sum / nd)
              << " (" << sw.coh_min << " .. " << sw.coh_max << ") | >=0.995 hits: "
              << std::setprecision(0) << sw.coh_995_hits << "/" << sw.seeds << "\n"
              << "RDTSC Avg Cycles: " << (sw.avg_cyc_sum / nd) << " | Max Cycle: " << sw.max_cyc_overall << "\n";
    return 0;
}
