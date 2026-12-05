// multi_phi_lock.cpp | Compile: g++ -O3 -march=native -ffast-math -std=c++17 multi_phi_lock.cpp -o multi_phi_lock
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

namespace elvarion { namespace resonance {
constexpr double kPi = 3.14159265358979323846, kTwoPi = 2.0 * kPi, kPhi = 1.61803398874989484820;
constexpr std::size_t kNumHarmonics = 3, kSamples = 4096, kBins = 12;
constexpr double kSampleRateHz = 4096.0, kDt = 1.0 / kSampleRateHz;
constexpr std::array<double, kNumHarmonics> kFreqsHz = {89.0, 144.0, 233.0};
constexpr std::array<double, kNumHarmonics> kWeights = {0.25, 0.50, 0.25};

inline uint64_t rdtsc_s() noexcept {
#if defined(__GNUC__) || defined(__clang__)
    __builtin_ia32_lfence(); return __rdtsc();
#elif defined(_MSC_VER)
    _mm_lfence(); return __rdtsc();
#else
    return 0ULL;
#endif
}
inline uint64_t rdtsc_e() noexcept {
#if defined(__GNUC__) || defined(__clang__)
    const uint64_t c = __rdtsc(); __builtin_ia32_lfence(); return c;
#elif defined(_MSC_VER)
    const uint64_t c = __rdtsc(); _mm_lfence(); return c;
#else
    return 0ULL;
#endif
}
inline double clamp_v(double v, double lo, double hi) noexcept { return v < lo ? lo : (v > hi ? hi : v); }
inline double wrap_pi(double a) noexcept { while (a > kPi) a -= kTwoPi; while (a < -kPi) a += kTwoPi; return a; }
inline double snr_db(double s, double n) noexcept { return 10.0 * std::log10(std::max(s, 1e-15) / std::max(n, 1e-15)); }

struct alignas(32) BenchmarkMetrics {
    double snr_in = 0.0, snr_pll = 0.0, snr_phi = 0.0, gain_pll = 0.0, gain_phi = 0.0, comp_db = 0.0;
    double rms_in = 0.0, rms_pll = 0.0, rms_phi = 0.0, lock_pll = 0.0, lock_phi = 0.0, coh = 0.0, max_err = 0.0;
    double avg_cyc_pll = 0.0, avg_cyc_phi = 0.0;
    uint64_t max_cyc_pll = 0, max_cyc_phi = 0;
    std::array<std::size_t, kBins> hist_pll{}, hist_phi{};
};

class alignas(32) FastRng {
public:
    explicit FastRng(uint64_t s) noexcept : st_(s ? s : 0x9E3779B97F4A7C15ULL) {}
    uint64_t next_u64() noexcept { uint64_t x = st_; x ^= x >> 12; x ^= x << 25; x ^= x >> 27; st_ = x; return x * 0x2545F4914F6CDD1DULL; }
    double uni() noexcept { return (2.0 * (static_cast<double>(next_u64() >> 11) * (1.0 / 9007199254740992.0))) - 1.0; }
    double gauss(double sig) noexcept { double sum = 0.0; for (int i = 0; i < 6; ++i) sum += uni(); return sig * (sum * 0.7071067811865475); }
private:
    uint64_t st_;
};

class alignas(32) StandardDigitalPll {
public:
    StandardDigitalPll(double c_hz, double kp, double ki) noexcept : f_hz_(c_hz), c_hz_(c_hz), kp_(kp), ki_(ki) {}
    double step(double in_s, double dt, double& err_out) noexcept {
        const double vco = std::sin(ph_);
        const double err = wrap_pi(in_s * std::cos(ph_) * 1.5);
        err_out = err; int_ += ki_ * err * dt;
        f_hz_ = clamp_v(c_hz_ + (kp_ * err + int_), 20.0, 600.0);
        ph_ += kTwoPi * f_hz_ * dt;
        if (ph_ >= kTwoPi) ph_ -= kTwoPi; if (ph_ < 0.0) ph_ += kTwoPi;
        t_ += dt; return vco;
    }
private:
    double ph_ = 0.0, f_hz_, c_hz_, kp_, ki_, int_ = 0.0, t_ = 0.0;
};

class alignas(32) MultiPhiLock {
public:
    MultiPhiLock() noexcept { for (std::size_t h = 0; h < kNumHarmonics; ++h) { ph_[h] = 0.0; fr_[h] = kFreqsHz[h]; } }
    double step(double in_s, double dt, double& res_out) noexcept {
        double syn = 0.0, m_cos = 0.0, m_sin = 0.0;
        for (std::size_t h = 0; h < kNumHarmonics; ++h) {
            const double err = wrap_pi(kTwoPi * fr_[h] * t_ - ph_[h]);
            const double gain = (h == 1) ? (2.4 * kPhi) : (1.5 / kPhi);
            const double boost = (coh_ > 0.85) ? 1.35 : 1.0;
            fr_[h] = clamp_v(kFreqsHz[h] + 0.18 * err * boost, kFreqsHz[h] - 8.0, kFreqsHz[h] + 8.0);
            ph_[h] += kTwoPi * fr_[h] * dt + gain * err * dt;
            if (ph_[h] >= kTwoPi) ph_[h] -= kTwoPi; if (ph_[h] < 0.0) ph_[h] += kTwoPi;
            syn += kWeights[h] * std::sin(ph_[h]);
            m_cos += kWeights[h] * std::cos(err); m_sin += kWeights[h] * std::sin(err);
        }
        coh_ = 0.92 * coh_ + 0.08 * std::hypot(m_cos, m_sin);
        res_out = (in_s - syn) * ((coh_ > 0.85) ? (0.35 / kPhi) : 0.75);
        t_ += dt; return syn + res_out;
    }
    double coherence() const noexcept { return coh_; }
private:
    std::array<double, kNumHarmonics> ph_{}, fr_{};
    double coh_ = 0.0, t_ = 0.0;
};

inline std::size_t to_bin(double v, double max_a) noexcept {
    return static_cast<std::size_t>(clamp_v((v / max_a + 1.0) * 0.5, 0.0, 0.999999) * static_cast<double>(kBins));
}

BenchmarkMetrics run_benchmark() noexcept {
    alignas(32) std::array<double, kSamples> r_pll{}, r_phi{};
    FastRng rng(20261205ULL);
    StandardDigitalPll pll(144.0, 18.0, 90.0);
    MultiPhiLock phi;
    double sp = 0.0, np = 0.0, lp = kSamples * kDt * 1000.0, lf = kSamples * kDt * 1000.0;
    bool locked_p = false, locked_f = false;
    uint64_t sum_cp = 0, sum_cf = 0, max_cp = 0, max_cf = 0;

    for (int w = 0; w < 16; ++w) { double d = 0.0; (void)pll.step(0.0, kDt, d); (void)phi.step(0.0, kDt, d); }
    pll = StandardDigitalPll(144.0, 18.0, 90.0); phi = MultiPhiLock();

    for (std::size_t i = 0; i < kSamples; ++i) {
        const double t = static_cast<double>(i) * kDt;
        double cln = 0.0;
        for (std::size_t h = 0; h < kNumHarmonics; ++h) cln += kWeights[h] * std::sin(kTwoPi * kFreqsHz[h] * t);
        const double nse = rng.gauss(0.55), ns = cln + nse;
        sp += cln * cln; np += nse * nse;

        double ep = 0.0;
        const uint64_t a0 = rdtsc_s(); const double op = pll.step(ns, kDt, ep); const uint64_t da = rdtsc_e() - a0;
        sum_cp += da; if (da > max_cp) max_cp = da;
        r_pll[i] = op - cln;
        if (!locked_p && std::abs(r_pll[i]) < 0.12 && i > 64) { locked_p = true; lp = t * 1000.0; }

        double ef = 0.0;
        const uint64_t b0 = rdtsc_s(); const double of = phi.step(ns, kDt, ef); const uint64_t db = rdtsc_e() - b0;
        sum_cf += db; if (db > max_cf) max_cf = db;
        r_phi[i] = of - cln;
        if (!locked_f && phi.coherence() > 0.85 && std::abs(r_phi[i]) < 0.12) { locked_f = true; lf = t * 1000.0; }
    }

    double ep_sum = 0.0, ef_sum = 0.0, max_e = 1e-6;
    for (std::size_t i = 0; i < kSamples; ++i) {
        ep_sum += r_pll[i] * r_pll[i]; ef_sum += r_phi[i] * r_phi[i];
        max_e = std::max(max_e, std::max(std::abs(r_pll[i]), std::abs(r_phi[i])));
    }

    BenchmarkMetrics m{};
    const double ns_d = static_cast<double>(kSamples), s_p = sp / ns_d, n_p = np / ns_d, p_p = ep_sum / ns_d, f_p = ef_sum / ns_d;
    m.snr_in = snr_db(s_p, n_p); m.snr_pll = snr_db(s_p, p_p); m.snr_phi = snr_db(s_p, f_p);
    m.gain_pll = m.snr_pll - m.snr_in; m.gain_phi = m.snr_phi - m.snr_in;
    m.comp_db = 10.0 * std::log10(std::max(p_p, 1e-15) / std::max(f_p, 1e-15));
    m.rms_in = std::sqrt(n_p); m.rms_pll = std::sqrt(p_p); m.rms_phi = std::sqrt(f_p);
    m.lock_pll = lp; m.lock_phi = lf; m.coh = phi.coherence(); m.max_err = max_e;
    m.avg_cyc_pll = static_cast<double>(sum_cp) / ns_d; m.avg_cyc_phi = static_cast<double>(sum_cf) / ns_d;
    m.max_cyc_pll = max_cp; m.max_cyc_phi = max_cf;
    for (std::size_t i = 0; i < kSamples; ++i) { m.hist_pll[to_bin(r_pll[i], max_e)]++; m.hist_phi[to_bin(r_phi[i], max_e)]++; }
    return m;
}

void bar(std::size_t c, std::size_t mx, int w, char ch) {
    const int n = static_cast<int>((static_cast<double>(c) / static_cast<double>(mx)) * w);
    for (int i = 0; i < n; ++i) std::cout << ch;
    for (int i = n; i < w; ++i) std::cout << ' ';
}

void print_report(const BenchmarkMetrics& m) {
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "==============================================================================\n";
    std::cout << "  ELVARION MULTI-PHI LOCK (89 / 144 / 233 Hz) | HARDWARE RDTSC & SNR BENCHMARK\n";
    std::cout << "==============================================================================\n";
    std::cout << "Method          | Output SNR | SNR Gain   | RMS Noise | Lock   | Avg/Max Cyc\n";
    std::cout << "----------------+------------+------------+-----------+--------+--------------\n";
    std::cout << "Raw Noisy Input | " << std::setw(7) << m.snr_in << " dB | " << std::setw(7) << 0.0 << " dB | "
              << std::setw(9) << m.rms_in << " |    N/A |          N/A\n";
    std::cout << "Std Digital PLL | " << std::setw(7) << m.snr_pll << " dB | " << std::showpos << std::setw(7) << m.gain_pll << std::noshowpos
              << " dB | " << std::setw(9) << m.rms_pll << " | " << std::setw(4) << m.lock_pll << "ms | "
              << std::setw(5) << std::setprecision(0) << m.avg_cyc_pll << "/" << std::setw(5) << m.max_cyc_pll << std::setprecision(2) << "\n";
    std::cout << "Multi-Phi Lock  | " << std::setw(7) << m.snr_phi << " dB | " << std::showpos << std::setw(7) << m.gain_phi << std::noshowpos
              << " dB | " << std::setw(9) << m.rms_phi << " | " << std::setw(4) << m.lock_phi << "ms | "
              << std::setw(5) << std::setprecision(0) << m.avg_cyc_phi << "/" << std::setw(5) << m.max_cyc_phi << std::setprecision(2) << "\n";
    std::cout << "------------------------------------------------------------------------------\n";
    std::cout << "SNR Advantage: " << std::showpos << (m.snr_phi - m.snr_pll) << std::noshowpos
              << " dB | Noise Compression: " << m.comp_db << " dB | Coherence r: " << m.coh << "\n";
    std::cout << "==============================================================================\n";

    std::size_t mx = 1;
    for (std::size_t b = 0; b < kBins; ++b) mx = std::max(mx, std::max(m.hist_pll[b], m.hist_phi[b]));
    std::cout << "RESIDUAL ERROR DISTRIBUTION (12 Bins, +/-" << std::setprecision(2) << m.max_err << ")\n";
    std::cout << "Bin |   PLL  [bar]          | Multi-Phi [bar]\n";
    std::cout << "----+-----------------------+-----------------------\n";
    for (std::size_t b = 0; b < kBins; ++b) {
        std::cout << " " << std::setw(2) << b << " | " << std::setw(5) << m.hist_pll[b] << "  "; bar(m.hist_pll[b], mx, 14, ':');
        std::cout << " | " << std::setw(5) << m.hist_phi[b] << "     "; bar(m.hist_phi[b], mx, 14, '#'); std::cout << "\n";
    }
    std::cout << "==============================================================================\n";
}
}} // namespace elvarion::resonance

int main() {
    using namespace elvarion::resonance;
    print_report(run_benchmark());
    return 0;
}
