/**
 ******************************************************************************
 * @file    KinematicVerticalEstimator.hpp
 * @brief   Kinematic vertical estimator on the existing UKF engine:
 *            KinematicVerticalEstimator<3>  x = [h, v, b]       (baseline)
 *            KinematicVerticalEstimator<4>  x = [h, v, b, w]    (experimental)
 *
 * INPUTS (each with its own MCU-ms timestamp; any order of calls, any rate):
 *   accel()           gravity-corrected vertical acceleration -> PREDICTION INPUT (ZOH)
 *   baro()            barometric relative altitude            -> h
 *   gnssAltitude()    GNSS height (MSL)                       -> h + reference offset
 *   gnssVelocity()    GNSS vertical velocity (up)             -> v
 *   attitude()        bank angle + airborne flag              -> gating of the pseudo-measurement
 *   advance(now)      predict to "now" (outputs during outages)
 *
 * TIME: the state refers to the filter time tf. A sample at t > tf is applied
 * after predicting to t in steps <= maxStepMs (variable dt). A sample up to
 * maxLateMs older than tf is applied at tf (its age is below the step size);
 * older ones are rejected and counted (TooLate). Wrap-safe uint32 times.
 *
 * ALTITUDE REFERENCES: h is the BAROMETRIC frame (altitude relative to the
 * barometer reference set by preprocessing, i.e. above the take-off point).
 * GNSS height is MSL. The offset c = mean(GNSS - h) is learned from the first
 * gnssRefFixes fixes while sigma_h is small, then FROZEN, and GNSS height
 * updates use z = GNSS - c. A frozen offset lets GNSS bound slow barometric
 * (weather) drift; an adapting one would absorb it. rebaseBaro(delta) keeps h
 * and c consistent when preprocessing re-zeroes the barometer reference.
 *
 * VALIDITY: non-finite values, non-positive sigmas and invalid flags are
 * rejected and counted; every update is NIS-gated (chi-square, 1 dof);
 * persistent barometer rejection re-anchors h (inflates its variance by
 * nu^2, counted), like the Milestone 4 estimator.
 *
 * EXPERIMENTAL AERODYNAMIC PSEUDO-MEASUREMENT (N = 4, cfg.aeroPseudoEnabled,
 * DEFAULT OFF): z = -sink(bank) for h(x) = v - w, sigma pseudoSigma_mps, at
 * most once per pseudoPeriodMs (its error is strongly time-correlated), only
 * when airborne, attitude valid and fresh, |bank| <= pseudoMaxBank_rad and
 * |a_m - b| <= pseudoMaxAccel (quasi-steady flight), and NIS-gated.
 *
 * No heap; memory = UKF<N> (~0.2 KB for N = 4) + a few counters.
 ******************************************************************************
 */
#ifndef PARAGUARDIAN_ALGORITHMS_NAVIGATION_KINEMATIC_VERTICAL_ESTIMATOR_HPP
#define PARAGUARDIAN_ALGORITHMS_NAVIGATION_KINEMATIC_VERTICAL_ESTIMATOR_HPP

#include <cmath>
#include <cstdint>

#include "Algorithms/Navigation/Kinematic/KinematicVerticalModel.hpp"
#include "Algorithms/Navigation/UnscentedKalmanFilter.hpp"
#include "Processing/TimeBase.hpp"

namespace pg {
namespace kin {

struct KinConfig {
    nav::UkfParams ukf{1.0f, 2.0f, 0.0f};
    /// qa 0.05 m^2/s^3: accelerometer noise (~0.15 m/s^2 at 100 Hz -> 2e-4) plus vibration and
    /// short attitude-error transients. noInput 2.0: no accelerometer -> zero-acceleration guess.
    /// qb 1e-4 m^2/s^5: effective bias may move ~0.01 m/s^2 per sqrt(s) (attitude-error leakage).
    KinNoise noise{0.05f, 2.0f, 1.0e-4f, 1.5f, 30.0f};
    float baroSigma_m = 0.7f;
    float baroGateNis = 16.0f;                ///< 4 sigma
    uint32_t baroRejectRecovery = 25u;        ///< consecutive rejections -> re-anchor h
    bool useGnssAltitude = true;
    float gnssAltMinSigma_m = 2.5f;
    float gnssGateNis = 16.0f;
    uint32_t gnssRefFixes = 20u;              ///< fixes averaged to learn the MSL - baro offset
    float gnssRefMaxAltSigma_m = 2.0f;        ///< learn only while h is this well known
    bool useGnssVelocity = true;
    float gnssVelMinSigma_mps = 0.15f;
    uint32_t accelMaxAgeMs = 60u;             ///< older input -> "no input" prediction
    uint32_t maxStepMs = 50u;
    uint32_t maxLateMs = 30u;
    float initVelocitySigma_mps = 2.0f;
    float initBiasSigma_mps2 = 0.3f;
    // ---- experimental (N = 4 only) ----
    bool aeroPseudoEnabled = false;           ///< FEATURE FLAG, default off
    SinkPolar polar{};
    float pseudoSigma_mps = 0.7f;
    uint32_t pseudoPeriodMs = 1000u;
    float pseudoMaxBank_rad = 0.70f;          ///< 40 deg
    float pseudoMaxAccel_mps2 = 1.5f;
    float pseudoGateNis = 9.0f;               ///< 3 sigma
    uint32_t attitudeMaxAgeMs = 200u;

    bool isValid() const
    {
        return baroSigma_m > 0.0f && baroGateNis > 0.0f && gnssAltMinSigma_m > 0.0f && gnssGateNis > 0.0f &&
               gnssVelMinSigma_mps > 0.0f && maxStepMs > 0u && gnssRefFixes > 0u && initVelocitySigma_mps > 0.0f &&
               initBiasSigma_mps2 > 0.0f && pseudoSigma_mps > 0.0f && pseudoGateNis > 0.0f &&
               polar.trimSink_mps > 0.0f;
    }
};

struct SourceStats {
    uint32_t accepted;
    uint32_t rejectedGate;
    uint32_t rejectedInvalid;
    uint32_t tooLate;
    float lastNis;
};

template <size_t N>
struct KinEstimate {
    uint32_t timestampMs;
    bool initialized;
    float h, v, b, w;            ///< w = 0 for N = 3
    float sigmaH, sigmaV, sigmaB, sigmaW;
    nav::Mat<N, N> P;
    SourceStats baro, gnssAlt, gnssVel, pseudo;
    uint32_t pseudoGatedOut;     ///< pseudo-measurement opportunities skipped by validity gating
    uint32_t baroReanchors;
    uint32_t numericalFaults;
    uint32_t noInputSteps;       ///< prediction steps without a valid accelerometer input
    bool gnssReferenceKnown;
    float gnssReferenceOffset_m; ///< MSL - barometric frame
};

template <size_t N>
class KinematicVerticalEstimator {
    static_assert(N == 3u || N == 4u, "3 or 4 states");

public:
    using Ukf = nav::UnscentedKalmanFilter<N>;

    explicit KinematicVerticalEstimator(const KinConfig& cfg) : cfg_(cfg), model_(cfg.noise)
    {
        valid_ = cfg_.isValid() && model_.parametersValid() && ukf_.configure(cfg_.ukf);
        est_.w = 0.0f;
    }

    bool configValid() const { return valid_; }
    bool aeroActive() const { return N == 4u && cfg_.aeroPseudoEnabled; }

    void accel(uint32_t t, float aUp, bool valid)
    {
        if (!valid || !std::isfinite(aUp)) {
            inputValid_ = false;   // the next interval runs without input
            return;
        }
        if (est_.initialized && !timeTo(t, nullptr)) return;
        input_ = KinInput{aUp, true};
        inputValid_ = true;
        inputMs_ = t;
    }

    void baro(uint32_t t, float h, bool valid)
    {
        if (!valid_) return;
        if (!valid || !std::isfinite(h)) {
            ++est_.baro.rejectedInvalid;
            return;
        }
        if (!est_.initialized) {
            initialize(t, h);
            return;
        }
        if (!timeTo(t, &est_.baro)) return;
        const float R = cfg_.baroSigma_m * cfg_.baroSigma_m;
        nav::Innovation<N, 1> in{};
        if (!evaluate(kH, 1.0f, h, R, in)) return;
        est_.baro.lastNis = in.nis;
        if (in.nis > cfg_.baroGateNis) {
            ++est_.baro.rejectedGate;
            if (++baroRejectRun_ < cfg_.baroRejectRecovery) return;
            // Persistent disagreement: the state is wrong, not the barometer. Re-anchor.
            ukf_.inflateVariance(kH, in.residual.v[0] * in.residual.v[0]);
            ++est_.baroReanchors;
            if (!evaluate(kH, 1.0f, h, R, in)) return;
        }
        baroRejectRun_ = 0u;
        if (applyChecked(in)) ++est_.baro.accepted;
    }

    void gnssAltitude(uint32_t t, float altMsl, float vAcc, bool valid)
    {
        if (!valid_ || !est_.initialized || !cfg_.useGnssAltitude) return;
        if (!valid || !std::isfinite(altMsl) || !(vAcc > 0.0f) || !std::isfinite(vAcc)) {
            ++est_.gnssAlt.rejectedInvalid;
            return;
        }
        if (!timeTo(t, &est_.gnssAlt)) return;
        if (!est_.gnssReferenceKnown) {   // learn the MSL - barometric offset, then freeze it
            if (std::sqrt(ukf_.covariance().a[kH][kH]) <= cfg_.gnssRefMaxAltSigma_m) {
                refSum_ += altMsl - ukf_.state().v[kH];
                if (++refCount_ >= cfg_.gnssRefFixes) {
                    est_.gnssReferenceOffset_m = refSum_ / static_cast<float>(refCount_);
                    est_.gnssReferenceKnown = true;
                }
            }
            return;
        }
        const float s = vAcc > cfg_.gnssAltMinSigma_m ? vAcc : cfg_.gnssAltMinSigma_m;
        nav::Innovation<N, 1> in{};
        if (!evaluate(kH, 1.0f, altMsl - est_.gnssReferenceOffset_m, s * s, in)) return;
        est_.gnssAlt.lastNis = in.nis;
        if (in.nis > cfg_.gnssGateNis) {
            ++est_.gnssAlt.rejectedGate;
            return;
        }
        if (applyChecked(in)) ++est_.gnssAlt.accepted;
    }

    void gnssVelocity(uint32_t t, float vUp, float sAcc, bool valid)
    {
        if (!valid_ || !est_.initialized || !cfg_.useGnssVelocity) return;
        if (!valid || !std::isfinite(vUp) || !(sAcc > 0.0f) || !std::isfinite(sAcc)) {
            ++est_.gnssVel.rejectedInvalid;
            return;
        }
        if (!timeTo(t, &est_.gnssVel)) return;
        const float s = sAcc > cfg_.gnssVelMinSigma_mps ? sAcc : cfg_.gnssVelMinSigma_mps;
        nav::Innovation<N, 1> in{};
        if (!evaluate(kV, 1.0f, vUp, s * s, in)) return;
        est_.gnssVel.lastNis = in.nis;
        if (in.nis > cfg_.gnssGateNis) {
            ++est_.gnssVel.rejectedGate;
            return;
        }
        if (applyChecked(in)) ++est_.gnssVel.accepted;
    }

    /// Bank angle (rad) from the attitude estimator; airborne from the flight-state detector.
    void attitude(uint32_t t, float bank_rad, bool valid, bool airborne)
    {
        bank_ = bank_rad;
        attValid_ = valid && std::isfinite(bank_rad);
        airborne_ = airborne;
        attMs_ = t;
        if constexpr (N == 4u) {
            if (cfg_.aeroPseudoEnabled && est_.initialized) tryPseudo(t);
        }
    }

    void advance(uint32_t nowMs)
    {
        if (est_.initialized) timeTo(nowMs, nullptr);
        publish();
    }

    /// The barometric reference moved by @p delta_m (new frame = old frame - delta): keep h and c consistent.
    void rebaseBaro(float delta_m)
    {
        if (!est_.initialized || !std::isfinite(delta_m)) return;
        nav::Vec<N> x = ukf_.state();
        x.v[kH] -= delta_m;
        ukf_.initialize(x, ukf_.covariance());
        if (est_.gnssReferenceKnown) est_.gnssReferenceOffset_m += delta_m;
        refSum_ += delta_m * static_cast<float>(refCount_);
        publish();
    }

    const KinEstimate<N>& estimate()
    {
        publish();
        return est_;
    }
    const Ukf& filter() const { return ukf_; }
    const KinematicModel<N>& model() const { return model_; }
    uint32_t filterTimeMs() const { return tf_; }

private:
    void initialize(uint32_t t, float h)
    {
        nav::Vec<N> x{};
        x.v[kH] = h;
        nav::Mat<N, N> P{};
        P.a[kH][kH] = cfg_.baroSigma_m * cfg_.baroSigma_m;
        P.a[kV][kV] = cfg_.initVelocitySigma_mps * cfg_.initVelocitySigma_mps;
        P.a[kB][kB] = cfg_.initBiasSigma_mps2 * cfg_.initBiasSigma_mps2;
        if constexpr (N == 4u) P.a[kW][kW] = cfg_.noise.airMassSigma * cfg_.noise.airMassSigma;
        if (!ukf_.initialize(x, P)) return;
        tf_ = t;
        est_.initialized = true;
        ++est_.baro.accepted;
        publish();
    }

    /// Brings the filter to time t. False (and counted in @p s) if t is too far in the past.
    bool timeTo(uint32_t t, SourceStats* s)
    {
        const int32_t d = timebase::diffMs(t, tf_);
        if (d < 0) {
            if (static_cast<uint32_t>(-d) > cfg_.maxLateMs) {
                if (s != nullptr) ++s->tooLate;
                return false;
            }
            return true;   // applied at tf (age below one prediction step)
        }
        while (timebase::diffMs(t, tf_) > 0) {
            const uint32_t left = static_cast<uint32_t>(timebase::diffMs(t, tf_));
            const uint32_t step = left < cfg_.maxStepMs ? left : cfg_.maxStepMs;
            const bool fresh = inputValid_ && timebase::ageMs(inputMs_, tf_) <= cfg_.accelMaxAgeMs;
            const KinInput u{input_.accelUp_mps2, fresh};
            if (!fresh) ++est_.noInputSteps;
            const nav::UkfStatus st = ukf_.predict(model_, static_cast<float>(step) * 1e-3f, u);
            tf_ += step;
            if (st != nav::UkfStatus::Ok) {
                fault();
                return false;
            }
        }
        return true;
    }

    template <class Fn>
    bool evaluateWith(const Fn& h, float z, float R, nav::Innovation<N, 1>& in)
    {
        nav::Vec<1> zz{};
        zz.v[0] = z;
        nav::Mat<1, 1> RR{};
        RR.a[0][0] = R;
        const nav::UkfStatus st = ukf_.evaluate(zz, RR, h, in);
        if (st != nav::UkfStatus::Ok) {
            fault();
            return false;
        }
        return true;
    }

    bool evaluate(size_t idx, float gain, float z, float R, nav::Innovation<N, 1>& in)
    {
        return evaluateWith(
            [idx, gain](const nav::Vec<N>& x) {
                nav::Vec<1> r{};
                r.v[0] = gain * x.v[idx];
                return r;
            },
            z, R, in);
    }

    bool applyChecked(const nav::Innovation<N, 1>& in)
    {
        if (ukf_.apply(in) != nav::UkfStatus::Ok) {
            fault();
            return false;
        }
        return true;
    }

    void tryPseudo(uint32_t t)
    {
        if (havePseudo_ && timebase::ageMs(lastPseudoMs_, t) < cfg_.pseudoPeriodMs) return;
        havePseudo_ = true;
        lastPseudoMs_ = t;
        const float accelDev = inputValid_ ? input_.accelUp_mps2 - ukf_.state().v[kB] : 1e9f;
        const bool ok = airborne_ && attValid_ && timebase::ageMs(attMs_, t) <= cfg_.attitudeMaxAgeMs &&
                        std::fabs(bank_) <= cfg_.pseudoMaxBank_rad && std::fabs(accelDev) <= cfg_.pseudoMaxAccel_mps2;
        if (!ok) {
            ++est_.pseudoGatedOut;
            return;
        }
        if (!timeTo(t, &est_.pseudo)) return;
        nav::Innovation<N, 1> in{};
        const auto h = [](const nav::Vec<N>& x) {
            nav::Vec<1> r{};
            r.v[0] = x.v[kV] - x.v[N - 1u];   // air-relative vertical speed v - w
            return r;
        };
        if (!evaluateWith(h, -cfg_.polar.sinkAt(bank_), cfg_.pseudoSigma_mps * cfg_.pseudoSigma_mps, in)) return;
        est_.pseudo.lastNis = in.nis;
        if (in.nis > cfg_.pseudoGateNis) {
            ++est_.pseudo.rejectedGate;
            return;
        }
        if (applyChecked(in)) ++est_.pseudo.accepted;
    }

    void fault()
    {
        ++est_.numericalFaults;
        est_.initialized = false;   // re-initialised by the next valid barometer sample
        ukf_.clear();
    }

    void publish()
    {
        est_.timestampMs = tf_;
        if (!est_.initialized) return;
        const nav::Vec<N>& x = ukf_.state();
        const nav::Mat<N, N>& P = ukf_.covariance();
        est_.h = x.v[kH];
        est_.v = x.v[kV];
        est_.b = x.v[kB];
        est_.sigmaH = std::sqrt(P.a[kH][kH]);
        est_.sigmaV = std::sqrt(P.a[kV][kV]);
        est_.sigmaB = std::sqrt(P.a[kB][kB]);
        if constexpr (N == 4u) {
            est_.w = x.v[kW];
            est_.sigmaW = std::sqrt(P.a[kW][kW]);
        }
        est_.P = P;
    }

    KinConfig cfg_;
    KinematicModel<N> model_;
    Ukf ukf_;
    bool valid_ = false;
    uint32_t tf_ = 0u;
    KinInput input_{0.0f, false};
    bool inputValid_ = false;
    uint32_t inputMs_ = 0u;
    uint32_t baroRejectRun_ = 0u;
    float refSum_ = 0.0f;   ///< sum of (GNSS - h) over <= gnssRefFixes fixes: float is mm-accurate here
    uint32_t refCount_ = 0u;
    float bank_ = 0.0f;
    bool attValid_ = false;
    bool airborne_ = false;
    uint32_t attMs_ = 0u;
    bool havePseudo_ = false;
    uint32_t lastPseudoMs_ = 0u;
    KinEstimate<N> est_{};
};

}  // namespace kin
}  // namespace pg

#endif  // PARAGUARDIAN_ALGORITHMS_NAVIGATION_KINEMATIC_VERTICAL_ESTIMATOR_HPP
