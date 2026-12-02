/**
 ******************************************************************************
 * @file    BiasAwareVerticalLkf.hpp
 * @brief   Milestone 10 Candidate C (EXPERIMENTAL): four-state bias-aware
 *          linear Kalman filter  x = [h, vz, ba, bp].
 *
 *   h   altitude, MSL frame DEFINED as  h = h_baroFrame + H_ref  where H_ref is
 *       a constant fixed once at alignment (see below). GNSS heightMsl is
 *       already geoid-referenced by the receiver: NO second geoid correction.
 *   vz  vertical velocity, up positive (m/s)
 *   ba  effective vertical accelerometer bias (m/s^2): sensor bias projected on
 *       the vertical PLUS the mean attitude-error leakage of the Madgwick
 *       gravity compensation. It is what the vertical model can observe.
 *   bp  barometric altitude bias (m) relative to the MSL frame
 *
 * CONTINUOUS MODEL (input u = Madgwick gravity-compensated vertical accel a_m):
 *   dh/dt = vz,  dvz/dt = a_m - ba - n_a,  dba/dt = n_ba,  dbp/dt = n_bp
 *   PSDs: q_a (m^2/s^3), q_ba (m^2/s^5), q_bp (m^2/s)
 * EXACT DISCRETISATION (ZOH input, any dt):
 *   F = [1 dt -dt^2/2 0; 0 1 -dt 0; 0 0 1 0; 0 0 0 1],  G = [dt^2/2, dt, 0, 0]^T
 *   Q = q_a [dt^3/3 dt^2/2 0 0; dt^2/2 dt 0 0; 0..] +
 *       q_ba[dt^5/20 dt^4/8 -dt^3/6 0; dt^4/8 dt^3/3 -dt^2/2 0; -dt^3/6 -dt^2/2 dt 0; 0..] +
 *       q_bp e4 e4^T dt
 *   (derivation and Van Loan verification: Docs/M10_ESTIMATOR_MATHEMATICS.md section 3)
 * NO-INPUT MODE (no valid / fresh vertical acceleration): the true acceleration is
 * modelled as zero-mean white with the larger PSD q_noInput; ba no longer drives
 * h or vz (F has no ba column) and only its random walk remains.
 *
 * MEASUREMENTS (scalar, Joseph form, chi-square NIS gate):
 *   baro       z = baroRel + H_ref = h + bp + n      R = sigma_b^2
 *   GNSS h     z = heightMsl       = h + n           R = max(vAcc, minSigma)^2
 *   GNSS vz    z = vUp             = vz + n          R = max(sAcc, minSigma)^2
 *
 * INITIALISATION / ALIGNMENT:
 *   1. First valid barometer sample: h = baroRel (H_ref = 0, "unaligned"),
 *      vz = 0 (sigma initVelocitySigma), ba = 0 (sigma initBiasSigma),
 *      bp INACTIVE (variance 0, no random walk): before alignment h + bp is all
 *      the barometer can see, so bp is not estimated rather than pretending.
 *   2. GNSS heights are averaged (gnssAlignFixes) while sigma_h <= alignMaxSigma:
 *      H_ref = mean(heightMsl - h). Then h += H_ref and bp is ACTIVATED with
 *      variance sigma_align^2 and Cov(h, bp) = -sigma_align^2, Var(h) += sigma_align^2.
 *      sigma_align = max(mean vAcc, alignMinSigma): GNSS height errors are
 *      correlated over minutes, so averaging N fixes does NOT shrink it by sqrt(N).
 *
 * OBSERVABILITY: with barometer only, (h, bp) appear only as h + bp: the direction
 * [1 0 0 -1] is unobservable (rank 3 of 4). GNSS height restores rank 4.
 * During GNSS-height outages bp keeps its random walk, so the altitude
 * uncertainty grows honestly; freezing bp would NOT make it observable.
 *
 * ROBUSTNESS: NIS gates; after baroRejectRecovery consecutive barometer rejections
 * the h variance is inflated by nu^2 (re-anchoring, counted); non-finite or
 * non-PSD results are refused (state kept, NumericalFault counted) and after
 * a fault the filter re-initialises from the next barometer sample.
 *
 * Templated on the scalar (float for the MCU, double for the reference study).
 * Fixed-size, no heap, trivially copyable (replay snapshots). Header only.
 ******************************************************************************
 */
#ifndef PARAGUARDIAN_ALGORITHMS_NAVIGATION_EXPERIMENTAL_BIAS_AWARE_VERTICAL_LKF_HPP
#define PARAGUARDIAN_ALGORITHMS_NAVIGATION_EXPERIMENTAL_BIAS_AWARE_VERTICAL_LKF_HPP

#include <cmath>
#include <cstdint>

#include "Algorithms/Navigation/Experimental/M10Fusion.hpp"
#include "Algorithms/Navigation/Experimental/M10Math.hpp"
#include "Processing/TimeBase.hpp"

namespace pg {
namespace m10 {

struct LkfConfig {
    float qa = 0.05f;          ///< m^2/s^3  (same starting value as Milestone 9)
    float qNoInput = 2.0f;     ///< m^2/s^3
    float qba = 1.0e-5f;       ///< m^2/s^5  FROZEN after tuning (Milestone 9 value was 1e-4)
    float qbp = 2.5e-5f;       ///< m^2/s    FROZEN after tuning on tuning seeds only (was 4e-3)
    bool estimateAccelBias = true;   ///< ablation: false freezes ba = 0 (variance 0, no random walk)
    bool estimateBaroBias = true;    ///< ablation: false freezes bp = 0 after alignment (frozen-offset model)
    bool useGnssHeight = true;
    bool useGnssVelocity = true;
    float baroSigma = 0.7f;
    float baroGateNis = 16.0f;
    uint32_t baroRejectRecovery = 25u;
    float gnssHMinSigma = 20.0f;   ///< GNSS height sigma floor: FROZEN after tuning (was 2.5); GNSS height error is time-correlated
    float gnssVMinSigma = 0.15f;
    float gnssGateNis = 16.0f;
    uint32_t gnssAlignFixes = 10u;
    float alignMaxSigma = 2.0f;
    float alignMinSigma = 3.0f;
    float initVelocitySigma = 2.0f;
    float initBiasSigma = 0.3f;
    uint32_t inputMaxAgeMs = 60u;
    uint32_t maxStepMs = 50u;
    bool isValid() const
    {
        return qa > 0.0f && qNoInput > 0.0f && qba >= 0.0f && qbp >= 0.0f && baroSigma > 0.0f && baroGateNis > 0.0f &&
               gnssHMinSigma > 0.0f && gnssVMinSigma > 0.0f && gnssGateNis > 0.0f && gnssAlignFixes > 0u &&
               alignMinSigma > 0.0f && initVelocitySigma > 0.0f && initBiasSigma > 0.0f && maxStepMs > 0u;
    }
};

template <typename T>
class BiasAwareVerticalLkf {
public:
    static constexpr size_t N = 4;
    enum : size_t { kH = 0, kV = 1, kBa = 2, kBp = 3 };
    using Mat = MatT<T, N, N>;
    using Vec = VecT<T, N>;

    BiasAwareVerticalLkf() : BiasAwareVerticalLkf(LkfConfig{}) {}
    explicit BiasAwareVerticalLkf(const LkfConfig& c) : cfg_(c), valid_(c.isValid()) {}

    bool configValid() const { return valid_; }
    bool initialized() const { return init_; }
    bool aligned() const { return aligned_; }
    uint32_t timeMs() const { return tf_; }
    const Vec& state() const { return x_; }
    const Mat& covariance() const { return P_; }
    T hRef() const { return Href_; }
    /// Altitude in the barometric frame (comparable with the production estimator).
    T altitudeBaroFrame() const { return x_.v[kH] - Href_; }
    uint32_t numericalFaults() const { return faults_; }
    uint32_t baroReanchors() const { return reanchors_; }
    uint32_t noInputSteps() const { return noInputSteps_; }

    // ------------------------------------------------------------------ discretisation (public: tested)
    /// Exact F and Q for a step dt with (true) or without (false) a valid acceleration input.
    void discretise(T dt, bool withInput, Mat& F, Mat& Q) const
    {
        F = Mat::identity();
        Q = Mat::zero();
        const T dt2 = dt * dt, dt3 = dt2 * dt, dt4 = dt3 * dt, dt5 = dt4 * dt;
        F.a[kH][kV] = dt;
        const bool ba = cfg_.estimateAccelBias;
        if (withInput && ba) {
            F.a[kH][kBa] = -dt2 / T(2);
            F.a[kV][kBa] = -dt;
        }
        const T qa = static_cast<T>(withInput ? cfg_.qa : cfg_.qNoInput);
        Q.a[kH][kH] += qa * dt3 / T(3);
        Q.a[kH][kV] += qa * dt2 / T(2);
        Q.a[kV][kH] += qa * dt2 / T(2);
        Q.a[kV][kV] += qa * dt;
        if (ba) {
            const T qb = static_cast<T>(cfg_.qba);
            if (withInput) {
                Q.a[kH][kH] += qb * dt5 / T(20);
                Q.a[kH][kV] += qb * dt4 / T(8);
                Q.a[kV][kH] += qb * dt4 / T(8);
                Q.a[kV][kV] += qb * dt3 / T(3);
                Q.a[kH][kBa] += -qb * dt3 / T(6);
                Q.a[kBa][kH] += -qb * dt3 / T(6);
                Q.a[kV][kBa] += -qb * dt2 / T(2);
                Q.a[kBa][kV] += -qb * dt2 / T(2);
            }
            Q.a[kBa][kBa] += qb * dt;
        }
        if (aligned_ && cfg_.estimateBaroBias) Q.a[kBp][kBp] += static_cast<T>(cfg_.qbp) * dt;
    }

    // ------------------------------------------------------------------ front-end concept
    void predictTo(uint32_t t)
    {
        if (!init_) return;
        while (timebase::diffMs(t, tf_) > 0) {
            const uint32_t left = static_cast<uint32_t>(timebase::diffMs(t, tf_));
            const uint32_t step = left < cfg_.maxStepMs ? left : cfg_.maxStepMs;
            const bool fresh = haveInput_ && timebase::ageMs(inputMs_, tf_) <= cfg_.inputMaxAgeMs;
            if (!fresh) ++noInputSteps_;
            propagate(static_cast<T>(step) * T(1e-3), fresh);
            tf_ += step;
            if (!init_) return;   // fault
        }
    }

    ApplyResult apply(const FusionEvent& e, float late_s, LatePolicy pol)
    {
        ApplyResult r{ApplyOutcome::NotUsed, NAN, NAN};
        if (!valid_) return r;
        switch (e.type) {
            case EvType::VertAccel:
                if (!e.valid || !std::isfinite(e.v[0])) {
                    haveInput_ = false;
                    r.outcome = ApplyOutcome::RejectedInvalid;
                    return r;
                }
                input_ = static_cast<T>(e.v[0]);
                inputMs_ = init_ && timebase::diffMs(e.tAcq, tf_) < 0 ? tf_ : e.tAcq;
                haveInput_ = true;
                r.outcome = ApplyOutcome::Input;
                return r;
            case EvType::Baro: return baro(e, late_s, pol);
            case EvType::GnssPos: return gnssHeight(e, late_s, pol);
            case EvType::GnssVel: return gnssVel(e, late_s, pol);
            default: return r;
        }
    }

    /// Observability matrix rank of the (time-invariant) pair (F(dt), H) for the given measurement set.
    static int observabilityRank(bool baro, bool gnssH, bool gnssV, T dt = T(0.1))
    {
        Mat F = Mat::identity();
        F.a[kH][kV] = dt;
        F.a[kH][kBa] = -dt * dt / T(2);
        F.a[kV][kBa] = -dt;
        T H[3][N] = {};
        size_t m = 0;
        if (baro) {
            H[m][kH] = 1;
            H[m][kBp] = 1;
            ++m;
        }
        if (gnssH) {
            H[m][kH] = 1;
            ++m;
        }
        if (gnssV) {
            H[m][kV] = 1;
            ++m;
        }
        T O[3 * N][N] = {};
        Mat Fk = Mat::identity();
        size_t rows = 0;
        for (size_t k = 0; k < N; ++k) {
            for (size_t i = 0; i < m; ++i) {
                for (size_t j = 0; j < N; ++j) {
                    T s = 0;
                    for (size_t l = 0; l < N; ++l) s += H[i][l] * Fk.a[l][j];
                    O[rows][j] = s;
                }
                ++rows;
            }
            Fk = mul(Fk, F);
        }
        // Gaussian elimination with partial pivoting (double for robustness)
        double A[3 * N][N];
        for (size_t i = 0; i < rows; ++i)
            for (size_t j = 0; j < N; ++j) A[i][j] = static_cast<double>(O[i][j]);
        int rank = 0;
        for (size_t c = 0; c < N && static_cast<size_t>(rank) < rows; ++c) {
            size_t p = static_cast<size_t>(rank);
            for (size_t i = static_cast<size_t>(rank); i < rows; ++i)
                if (std::fabs(A[i][c]) > std::fabs(A[p][c])) p = i;
            if (std::fabs(A[p][c]) < 1e-9) continue;
            for (size_t j = 0; j < N; ++j) {
                const double t = A[p][j];
                A[p][j] = A[rank][j];
                A[rank][j] = t;
            }
            for (size_t i = 0; i < rows; ++i) {
                if (i == static_cast<size_t>(rank)) continue;
                const double f = A[i][c] / A[rank][c];
                for (size_t j = 0; j < N; ++j) A[i][j] -= f * A[rank][j];
            }
            ++rank;
        }
        return rank;
    }

private:
    void propagate(T dt, bool withInput)
    {
        Mat F, Q;
        discretise(dt, withInput, F, Q);
        Vec x = x_;
        const T u = withInput ? input_ : T(0);
        const T ba = (withInput && cfg_.estimateAccelBias) ? x_.v[kBa] : T(0);
        x.v[kH] = x_.v[kH] + x_.v[kV] * dt + (u - ba) * dt * dt / T(2);
        x.v[kV] = x_.v[kV] + (u - ba) * dt;
        Mat P = mulT(mul(F, P_), F);   // F P F^T  (mulT(A, B) = A B^T)
        for (size_t i = 0; i < N; ++i)
            for (size_t j = 0; j < N; ++j) P.a[i][j] += Q.a[i][j];
        symmetrize(P);
        if (!allFinite(x) || !plausibleCovariance(P)) {
            fault();
            return;
        }
        x_ = x;
        P_ = P;
    }

    ApplyResult scalarUpdate(size_t i0, T h0, size_t i1, T h1, T z, T R, T gate, bool allowRecovery)
    {
        ApplyResult r{ApplyOutcome::RejectedGate, NAN, NAN};
        T pred = h0 * x_.v[i0] + (i1 != i0 ? h1 * x_.v[i1] : T(0));
        const T nu = z - pred;
        T S = R + h0 * h0 * P_.a[i0][i0];
        if (i1 != i0) S += T(2) * h0 * h1 * P_.a[i0][i1] + h1 * h1 * P_.a[i1][i1];
        if (!(S > T(0))) {
            fault();
            r.outcome = ApplyOutcome::NumericalFault;
            return r;
        }
        T nis = nu * nu / S;
        r.nis = static_cast<float>(nis);
        r.innov = static_cast<float>(nu / std::sqrt(S));
        bool recovered = false;
        if (nis > gate) {
            if (!allowRecovery) return r;
            if (++baroRejectRun_ < cfg_.baroRejectRecovery) return r;
            P_.a[kH][kH] += nu * nu;   // persistent disagreement: the state is wrong, re-anchor
            ++reanchors_;
            recovered = true;
        }
        if (allowRecovery) baroRejectRun_ = 0u;
        Vec dx{};
        bool ok;
        if (i1 != i0) {
            const size_t idx[2] = {i0, i1};
            const T h[2] = {h0, h1};
            ok = josephScalarUpdate(P_, dx, idx, h, nu, R);
        } else {
            const size_t idx[1] = {i0};
            const T h[1] = {h0};
            ok = josephScalarUpdate(P_, dx, idx, h, nu, R);
        }
        if (!ok || !allFinite(dx) || !plausibleCovariance(P_)) {
            fault();
            r.outcome = ApplyOutcome::NumericalFault;
            return r;
        }
        for (size_t i = 0; i < N; ++i) x_.v[i] += dx.v[i];
        if (!cfg_.estimateAccelBias) x_.v[kBa] = T(0);
        if (!aligned_ || !cfg_.estimateBaroBias) x_.v[kBp] = T(0);
        r.outcome = recovered ? ApplyOutcome::AcceptedRecovery : ApplyOutcome::Accepted;
        return r;
    }

    /// Late-sample handling shared by the measurement functions: returns the extra variance and the
    /// extrapolation (dz) to add when the policy is AcqExtrapolate.
    void lateCorrection(size_t stateIdx, float late_s, LatePolicy pol, T& dz, T& dR) const
    {
        dz = T(0);
        dR = T(0);
        if (late_s <= 0.0f || pol != LatePolicy::AcqExtrapolate) return;
        const T d = static_cast<T>(late_s);
        if (stateIdx == kH) {   // height changed by ~ vz * d since acquisition
            dz = x_.v[kV] * d;
            dR = P_.a[kV][kV] * d * d + static_cast<T>(cfg_.qa) * d * d * d / T(3);
        } else {                // velocity changed by ~ (a_m - ba) * d
            const T a = haveInput_ ? input_ - x_.v[kBa] : T(0);
            dz = a * d;
            dR = P_.a[kBa][kBa] * d * d + static_cast<T>(haveInput_ ? cfg_.qa : cfg_.qNoInput) * d;
        }
    }

    ApplyResult baro(const FusionEvent& e, float late_s, LatePolicy pol)
    {
        if (!e.valid || !std::isfinite(e.v[0])) return ApplyResult{ApplyOutcome::RejectedInvalid, NAN, NAN};
        if (!init_) {
            initialize(e.tAcq, static_cast<T>(e.v[0]));
            return ApplyResult{ApplyOutcome::Initialized, NAN, NAN};
        }
        T dz, dR;
        lateCorrection(kH, late_s, pol, dz, dR);
        const T z = static_cast<T>(e.v[0]) + Href_ + dz;
        const T R = static_cast<T>(cfg_.baroSigma * cfg_.baroSigma) + dR;
        const bool bp = aligned_ && cfg_.estimateBaroBias;
        return scalarUpdate(kH, T(1), bp ? size_t(kBp) : size_t(kH), T(1), z, R, static_cast<T>(cfg_.baroGateNis),
                            true);
    }

    ApplyResult gnssHeight(const FusionEvent& e, float late_s, LatePolicy pol)
    {
        if (!init_ || !cfg_.useGnssHeight) return ApplyResult{ApplyOutcome::NotUsed, NAN, NAN};
        const float vAcc = e.w[2];
        if (!e.valid || !std::isfinite(e.v[2]) || !(vAcc > 0.0f) || !std::isfinite(vAcc))
            return ApplyResult{ApplyOutcome::RejectedInvalid, NAN, NAN};
        if (!aligned_) {
            if (std::sqrt(P_.a[kH][kH]) <= static_cast<T>(cfg_.alignMaxSigma)) {
                if (alignCount_ < kMaxAlignFixes) alignRes_[alignCount_] = static_cast<double>(e.v[2]) - static_cast<double>(x_.v[kH]);
                alignAcc_ += vAcc;
                if (++alignCount_ >= alignTarget()) align();
            }
            return ApplyResult{ApplyOutcome::NotUsed, NAN, NAN};
        }
        T dz, dR;
        lateCorrection(kH, late_s, pol, dz, dR);
        const T s = static_cast<T>(vAcc > cfg_.gnssHMinSigma ? vAcc : cfg_.gnssHMinSigma);
        return scalarUpdate(kH, T(1), kH, T(1), static_cast<T>(e.v[2]) + dz, s * s + dR,
                            static_cast<T>(cfg_.gnssGateNis), false);
    }

    ApplyResult gnssVel(const FusionEvent& e, float late_s, LatePolicy pol)
    {
        if (!init_ || !cfg_.useGnssVelocity) return ApplyResult{ApplyOutcome::NotUsed, NAN, NAN};
        const float sAcc = e.w[0];
        if (!e.valid || !std::isfinite(e.v[2]) || !(sAcc > 0.0f) || !std::isfinite(sAcc))
            return ApplyResult{ApplyOutcome::RejectedInvalid, NAN, NAN};
        T dz, dR;
        lateCorrection(kV, late_s, pol, dz, dR);
        const T s = static_cast<T>(sAcc > cfg_.gnssVMinSigma ? sAcc : cfg_.gnssVMinSigma);
        return scalarUpdate(kV, T(1), kV, T(1), static_cast<T>(e.v[2]) + dz, s * s + dR,
                            static_cast<T>(cfg_.gnssGateNis), false);
    }

    void initialize(uint32_t t, T hBaro)
    {
        x_ = Vec{};
        P_ = Mat::zero();
        Href_ = T(0);
        x_.v[kH] = hBaro;
        P_.a[kH][kH] = static_cast<T>(cfg_.baroSigma * cfg_.baroSigma);
        P_.a[kV][kV] = static_cast<T>(cfg_.initVelocitySigma * cfg_.initVelocitySigma);
        if (cfg_.estimateAccelBias) P_.a[kBa][kBa] = static_cast<T>(cfg_.initBiasSigma * cfg_.initBiasSigma);
        tf_ = t;
        init_ = true;
        aligned_ = false;
        alignAcc_ = 0.0;
        alignCount_ = 0u;
        baroRejectRun_ = 0u;
    }

    static constexpr uint32_t kMaxAlignFixes = 32u;
    uint32_t alignTarget() const
    {
        return cfg_.gnssAlignFixes < 1u ? 1u : (cfg_.gnssAlignFixes > kMaxAlignFixes ? kMaxAlignFixes : cfg_.gnssAlignFixes);
    }
    /// Median of the collected GNSS-minus-estimate residuals (insertion sort on a static copy).
    double alignMedian() const
    {
        const uint32_t n = alignCount_ < kMaxAlignFixes ? alignCount_ : kMaxAlignFixes;
        double a[kMaxAlignFixes];
        for (uint32_t i = 0; i < n; ++i) {
            double v = alignRes_[i];
            uint32_t j = i;
            for (; j > 0 && a[j - 1] > v; --j) a[j] = a[j - 1];
            a[j] = v;
        }
        return (n % 2u) ? a[n / 2u] : 0.5 * (a[n / 2u - 1u] + a[n / 2u]);
    }

    void align()
    {
        const double H = alignMedian();   // median: one GNSS outlier cannot set the datum
        const double acc = alignAcc_ / static_cast<double>(alignCount_);
        const T sa = static_cast<T>(acc > cfg_.alignMinSigma ? acc : cfg_.alignMinSigma);
        Href_ = static_cast<T>(H);
        x_.v[kH] += Href_;
        aligned_ = true;
        if (cfg_.estimateBaroBias) {
            // bp_true = baro error + alignment error; alignment error ~ N(0, sa^2) enters h with the opposite sign
            P_.a[kBp][kBp] = sa * sa;
            P_.a[kH][kH] += sa * sa;
            P_.a[kH][kBp] = P_.a[kBp][kH] = -sa * sa;
            // existing h-row correlations map unchanged; bp has no other correlations yet
        } else {
            P_.a[kH][kH] += sa * sa;
        }
    }

    void fault()
    {
        ++faults_;
        init_ = false;   // re-initialised by the next barometer sample
        aligned_ = false;
    }

    LkfConfig cfg_;
    bool valid_;
    bool init_ = false;
    bool aligned_ = false;
    uint32_t tf_ = 0u;
    Vec x_{};
    Mat P_{};
    T Href_ = T(0);
    T input_ = T(0);
    bool haveInput_ = false;
    uint32_t inputMs_ = 0u;
    uint32_t baroRejectRun_ = 0u;
    double alignRes_[32] = {};
    double alignAcc_ = 0.0;
    uint32_t alignCount_ = 0u;
    uint32_t faults_ = 0u;
    uint32_t reanchors_ = 0u;
    uint32_t noInputSteps_ = 0u;
};

}  // namespace m10
}  // namespace pg

#endif  // PARAGUARDIAN_ALGORITHMS_NAVIGATION_EXPERIMENTAL_BIAS_AWARE_VERTICAL_LKF_HPP
