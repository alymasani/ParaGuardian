/**
 ******************************************************************************
 * @file    KinematicVerticalModel.hpp
 * @brief   Process models of the kinematic vertical estimator (Milestone 9):
 *
 *   N = 3   x = [h, v, b]        altitude, vertical velocity, effective
 *                                vertical accelerometer bias
 *   N = 4   x = [h, v, b, w]     + air-mass vertical velocity (experimental)
 *
 * The gravity-corrected vertical acceleration a_m (Madgwick, positive up) is
 * the prediction INPUT, not a measurement:   a_true = a_m - b - n_a
 *
 * DISCRETE TRANSITION over dt (zero-order hold on a_m), x' = F x + G a_m:
 *   h' = h + v dt + (a_m - b) dt^2/2
 *   v' = v + (a_m - b) dt
 *   b' = b                                   (random walk)
 *   w' = phi w,   phi = exp(-dt / tau_w)     (first-order Gauss-Markov)
 *
 *   F = [1 dt -dt^2/2 0; 0 1 -dt 0; 0 0 1 0; 0 0 0 phi],   G = [dt^2/2, dt, 0, 0]^T
 *
 * PROCESS NOISE Q(dt) = integral_0^dt F(s) Gc Qc Gc^T F(s)^T ds (exact):
 *   accelerometer white noise, PSD qa (m^2/s^3), enters like a_m (column [s^2/2, s, 0]):
 *     Qa = qa [dt^3/3  dt^2/2  0;  dt^2/2  dt  0;  0 0 0]
 *   bias random walk, PSD qb (m^2/s^5), enters through -b (column [-s^2/2, -s, 1]):
 *     Qb = qb [dt^5/20  dt^4/8  -dt^3/6;  dt^4/8  dt^3/3  -dt^2/2;  -dt^3/6  -dt^2/2  dt]
 *   air mass (exact discrete Gauss-Markov with stationary sigma_w):
 *     Qw = sigma_w^2 (1 - phi^2)
 * With NO accelerometer input the model assumes zero true acceleration: F has no b
 * column and Q keeps only qb on b (qa is replaced by the larger noInputPsd).
 * (Qa's h-v block is the white-acceleration integral; an independent numerical
 * quadrature checks all of it in test_kinematic_vertical.cpp.)
 *
 * WHY w IS NOT OBSERVABLE BY ITSELF: w does not appear in h' or v'. The
 * barometer (h), GNSS altitude (h) and GNSS vertical velocity (v) are all
 * blind to it. Without the aerodynamic pseudo-measurement z = v - w its
 * covariance only relaxes to sigma_w^2 and its estimate to 0 (tested by an
 * observability-matrix rank test). The pseudo-measurement is the ONLY link.
 *
 * Both models are linear, so a linear Kalman filter is the exact reference
 * for the UKF (tests/sim/LinearKalmanReferenceN.hpp, shares no code).
 * Portable C++17, float, no heap.
 ******************************************************************************
 */
#ifndef PARAGUARDIAN_ALGORITHMS_NAVIGATION_KINEMATIC_VERTICAL_MODEL_HPP
#define PARAGUARDIAN_ALGORITHMS_NAVIGATION_KINEMATIC_VERTICAL_MODEL_HPP

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "Algorithms/Navigation/NavMath.hpp"

namespace pg {
namespace kin {

constexpr size_t kH = 0u, kV = 1u, kB = 2u, kW = 3u;

/// Prediction input (zero-order hold between accelerometer samples).
struct KinInput {
    float accelUp_mps2;   ///< gravity-corrected vertical acceleration (measured)
    bool valid;           ///< false: no usable accelerometer input for this interval
};

struct KinNoise {
    float accelPsd;        ///< qa (m^2/s^3) with a valid input
    float noInputPsd;      ///< qa used when the input is missing (zero-acceleration assumption)
    float biasPsd;         ///< qb (m^2/s^5)
    float airMassSigma;    ///< sigma_w (m/s), N = 4
    float airMassTau_s;    ///< tau_w (s), N = 4
};

/// Process model for UnscentedKalmanFilter<N> (N = 3 or 4).
template <size_t N>
class KinematicModel {
    static_assert(N == 3u || N == 4u, "kinematic model has 3 or 4 states");

public:
    explicit KinematicModel(const KinNoise& n) : n_(n) {}

    bool parametersValid() const
    {
        const bool base = n_.accelPsd > 0.0f && n_.noInputPsd >= n_.accelPsd && n_.biasPsd >= 0.0f &&
                          std::isfinite(n_.accelPsd) && std::isfinite(n_.noInputPsd) && std::isfinite(n_.biasPsd);
        return N == 3u ? base : base && n_.airMassSigma > 0.0f && n_.airMassTau_s > 0.0f;
    }

    nav::Vec<N> propagate(const nav::Vec<N>& x, float dt, const KinInput& u) const
    {
        // Missing input: assume zero true acceleration, i.e. a_m = b (covered by the larger noise).
        const float a = (u.valid ? u.accelUp_mps2 : x.v[kB]) - x.v[kB];
        nav::Vec<N> y = x;
        y.v[kH] = x.v[kH] + x.v[kV] * dt + 0.5f * a * dt * dt;
        y.v[kV] = x.v[kV] + a * dt;
        if constexpr (N == 4u) y.v[kW] = phi(dt) * x.v[kW];
        return y;
    }

    void processNoise(float dt, const nav::Vec<N>&, const KinInput& u, nav::Mat<N, N>& Q) const
    {
        Q = nav::Mat<N, N>{};
        const float qa = u.valid ? n_.accelPsd : n_.noInputPsd;
        // Without an input, propagate() assumes zero true acceleration: b no longer drives h and v,
        // so its random walk must not leak into them either (only Qb[b][b] remains).
        const float qbc = u.valid ? n_.biasPsd : 0.0f;
        const float qb = n_.biasPsd;
        const float d2 = dt * dt, d3 = d2 * dt, d4 = d3 * dt, d5 = d4 * dt;
        Q.a[kH][kH] = qa * d3 / 3.0f + qbc * d5 / 20.0f;
        Q.a[kH][kV] = Q.a[kV][kH] = qa * d2 / 2.0f + qbc * d4 / 8.0f;
        Q.a[kV][kV] = qa * dt + qbc * d3 / 3.0f;
        Q.a[kH][kB] = Q.a[kB][kH] = -qbc * d3 / 6.0f;
        Q.a[kV][kB] = Q.a[kB][kV] = -qbc * d2 / 2.0f;
        Q.a[kB][kB] = qb * dt;
        if constexpr (N == 4u) {
            // 1 - phi^2 = -expm1(-2 dt / tau): no float cancellation for dt << tau (1 - phi^2 ~ 7e-5 at 1 ms)
            Q.a[kW][kW] = n_.airMassSigma * n_.airMassSigma * -std::expm1(-2.0f * dt / n_.airMassTau_s);
        }
    }

    float phi(float dt) const { return std::exp(-dt / n_.airMassTau_s); }
    const KinNoise& noise() const { return n_; }

private:
    KinNoise n_;
};

/**
 * Simple sink-rate "polar" used ONLY for the experimental pseudo-measurement:
 * air-relative vertical speed v - w = -sink(bank). sink = s0 / cos(bank)^e
 * (level-turn load-factor scaling). It ignores brake / speed-bar setting,
 * wing loading, density and pitch dynamics: that error is NOT white and is
 * why the pseudo-measurement must stay weak (large sigma, low rate).
 */
struct SinkPolar {
    float trimSink_mps = 1.1f;     ///< placeholder: typical EN-B trim sink, NOT this wing's measured polar
    float bankExponent = 1.5f;
    float sinkAt(float bank_rad) const
    {
        const float c = std::cos(bank_rad);
        if (!(c > 0.2f)) return trimSink_mps * std::pow(0.2f, -bankExponent);
        return trimSink_mps * std::pow(c, -bankExponent);
    }
};

}  // namespace kin
}  // namespace pg

#endif  // PARAGUARDIAN_ALGORITHMS_NAVIGATION_KINEMATIC_VERTICAL_MODEL_HPP
