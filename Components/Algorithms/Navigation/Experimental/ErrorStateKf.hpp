/**
 ******************************************************************************
 * @file    ErrorStateKf.hpp
 * @brief   Milestone 10 Candidates D and E (EXPERIMENTAL): single multiplicative
 *          error-state Kalman filter with IMU-driven strapdown kinematics.
 *
 *   ErrorStateKf<T, false>  15 error states (Candidate D)
 *   ErrorStateKf<T, true>   16 error states, + barometer bias (Candidate E)
 *
 * NOMINAL STATE  p (ENU, m; p_z is MSL via H_ref, see alignment), v (ENU, m/s),
 *                q = q_ENU_from_FRD, ba (FRD, m/s^2), bg (FRD, rad/s) [, bp (m)]
 * ERROR STATE    dx = [dp(3) dv(3) dtheta(3) dba(3) dbg(3) [dbp]]
 *                LOCAL attitude error: q_true = q (x) Exp(dtheta), R_true = R (I + [dtheta]x)
 *
 * IMU (forward zero-order hold of the newest sample, as the Milestone 9 filter):
 *   w = w_m - bg,  f = f_m - ba
 *   q+ = q (x) Exp(w dt);  a_w = R(q (x) Exp(w dt / 2)) f + g_w,  g_w = (0, 0, -g)
 *   p+ = p + v dt + a_w dt^2 / 2;  v+ = v + a_w dt
 * ERROR DYNAMICS (continuous):
 *   d(dp)/dt = dv
 *   d(dv)/dt = -R [f]x dtheta - R dba - R n_a
 *   d(dth)/dt = -[w]x dtheta - dbg - n_g
 *   d(dba)/dt = n_ba,  d(dbg)/dt = n_bg,  d(dbp)/dt = n_bp
 *   Phi = I + F dt + (F dt)^2 / 2 with the attitude block replaced by Exp(w dt)^T (exact),
 *   Qd = (Phi Qc Phi^T + Qc) dt / 2 (trapezoid; checked against Van Loan in the tests)
 *   No valid IMU input: constant-velocity / constant-attitude prediction with the
 *   larger PSDs qNoInputAcc and qNoInputGyro (bounded honest uncertainty growth).
 *
 * MEASUREMENTS (sequential scalar Joseph updates, chi-square gate per scalar,
 * error injection + reset once per sensor message):
 *   GNSS position  z = p (+ n);  horizontal only when useGnssHorizontal
 *   GNSS velocity  z = v (+ n)
 *   barometer      z = baroRel + H_ref = p_z (+ bp) + n
 *   magnetometer   HEADING ONLY: eps = alpha_ref - alpha(R m_b) (horizontal angle of the
 *                  field in ENU), h(dx) = e_z^T R dtheta (rotation about world up). The gain
 *                  is projected so the update cannot change world roll/pitch; the Joseph
 *                  form keeps the covariance consistent for that constrained gain. R is
 *                  inflated by the tilt leakage (mz/mh^2)^2 [mx my] P_tilt [mx my]^T.
 *                  Rejected on |m| change > magFieldTol, dip change > magDipTolDeg, or NIS.
 * RESET:  after injecting dtheta, P <- G P G^T, G = blockdiag(I, I, I - [dtheta/2]x, I, I[, 1]).
 *
 * INITIALISATION: quasi-static levelling window (same thresholds as the Madgwick estimator)
 * or, if none appears within inFlightInitMs, an in-flight levelling from the mean specific
 * force with sigma_tilt = 10 deg. Yaw from the tilt-compensated magnetometer if accepted,
 * else 0 with sigma 1 rad. Vertical reference alignment is IDENTICAL to Candidate C
 * (BiasAwareVerticalLkf.hpp). Horizontal position is set by the first GNSS fix.
 *
 * Templated on the scalar type; fixed size; trivially copyable; no heap. Header only.
 * Derivations: Docs/M10_ESTIMATOR_MATHEMATICS.md section 4.
 ******************************************************************************
 */
#ifndef PARAGUARDIAN_ALGORITHMS_NAVIGATION_EXPERIMENTAL_ERROR_STATE_KF_HPP
#define PARAGUARDIAN_ALGORITHMS_NAVIGATION_EXPERIMENTAL_ERROR_STATE_KF_HPP

#include <cmath>
#include <cstdint>

#include "Algorithms/Navigation/Experimental/M10Fusion.hpp"
#include "Algorithms/Navigation/Experimental/M10Math.hpp"
#include "Processing/TimeBase.hpp"

namespace pg {
namespace m10 {

struct EskfConfig {
    // ---- process noise (continuous PSDs) ----
    float qAcc = 0.08f;          ///< m^2/s^3   accel noise + vibration (isotropic). FROZEN after tuning (was 0.02)
    float qGyro = 1.0e-6f;       ///< rad^2/s   gyro white noise
    float qBa = 1.0e-6f;         ///< m^2/s^5   accel bias random walk. FROZEN after tuning (was 1e-5)
    float qBg = 1.0e-9f;         ///< rad^2/s^3 gyro bias random walk
    float qBp = 2.5e-5f;         ///< m^2/s     baro bias random walk (16-state only; = C). FROZEN (was 4e-3)
    float qNoInputAcc = 2.0f;    ///< m^2/s^3   no IMU: zero-acceleration guess
    float qNoInputGyro = 0.01f;  ///< rad^2/s   no IMU: zero-rotation guess
    float gravity = 9.80665f;
    // ---- aiding switches (ablations) ----
    bool useGnssHorizontal = true;   ///< GNSS horizontal position + velocity
    bool useGnssHeight = true;
    bool useGnssVz = true;
    bool useMag = true;
    // ---- measurement noise ----
    float baroSigma = 0.7f;
    float baroGateNis = 16.0f;
    uint32_t baroRejectRecovery = 25u;
    float gnssHMinSigma = 1.5f;      ///< horizontal position
    float gnssVMinSigma = 20.0f;     ///< vertical position floor (= C). FROZEN after tuning (was 2.5)
    float gnssVelMinSigma = 0.15f;
    float gnssGateNis = 16.0f;
    uint32_t gnssAlignFixes = 10u;
    float alignMaxSigma = 2.0f;
    float alignMinSigma = 3.0f;
    float magSigmaRad = 0.2f;        ///< FROZEN after tuning (was 0.05)
    float magGateNis = 9.0f;
    float magFieldTol = 0.15f;
    float magDipTolDeg = 10.0f;
    float magMaxTiltSigmaRad = 0.17f;   ///< no magnetometer update while the tilt is this uncertain
    // reference field (WMM; configuration, NOT simulator truth)
    float magDeclinationRad = 0.0f;
    float magInclinationRad = 1.13f;    ///< positive = field points below the horizon
    float magFieldUt = 48.0f;
    // ---- initialisation ----
    uint32_t initWindowMs = 500u;
    uint32_t initMinSamples = 40u;
    float initMaxRate = 0.10f;
    float initMaxAccelErr = 0.6f;
    uint32_t inFlightInitMs = 3000u;
    float initTiltSigma = 0.035f;        ///< rad after quasi-static levelling (~2 deg)
    float inFlightTiltSigma = 0.17f;     ///< rad (~10 deg)
    float initYawSigmaMag = 0.17f;
    float initYawSigmaNoMag = 1.0f;
    float initVelSigma = 0.3f;
    float inFlightVelSigma = 3.0f;
    float initBaSigma = 0.2f;
    float initBgSigma = 0.01f;
    float initPosSigmaNoGnss = 100.0f;
    // ---- timing / health ----
    uint32_t imuMaxAgeMs = 50u;
    uint32_t maxStepMs = 10u;
    float relevelTiltSigma = 0.35f;      ///< tilt sigma above which a returning IMU re-levels roll/pitch
    bool isValid() const
    {
        return qAcc > 0 && qGyro > 0 && qBa >= 0 && qBg >= 0 && qBp >= 0 && qNoInputAcc > 0 && qNoInputGyro > 0 &&
               gravity > 0 && baroSigma > 0 && gnssHMinSigma > 0 && gnssVMinSigma > 0 && gnssVelMinSigma > 0 &&
               magSigmaRad > 0 && maxStepMs > 0 && initWindowMs > 0 && gnssAlignFixes > 0;
    }
};

template <typename T, bool kBaroBias>
class ErrorStateKf {
public:
    static constexpr size_t N = kBaroBias ? 16u : 15u;
    enum : size_t { P0 = 0, V0 = 3, TH0 = 6, BA0 = 9, BG0 = 12, BP = 15 };
    using Mat = MatT<T, N, N>;
    using Vec = VecT<T, N>;
    using V = V3<T>;
    using Q = QuatT<T>;

    ErrorStateKf() : ErrorStateKf(EskfConfig{}) {}
    explicit ErrorStateKf(const EskfConfig& c) : cfg_(c), valid_(c.isValid()) {}

    // ------------------------------------------------------------------ accessors
    bool configValid() const { return valid_; }
    bool initialized() const { return init_; }
    bool aligned() const { return aligned_; }
    uint32_t timeMs() const { return tf_; }
    const V& position() const { return p_; }
    const V& velocity() const { return v_; }
    const Q& quaternion() const { return q_; }
    const V& accelBias() const { return ba_; }
    const V& gyroBias() const { return bg_; }
    T baroBias() const { return bp_; }
    const Mat& covariance() const { return P_; }
    T hRef() const { return Href_; }
    T altitudeBaroFrame() const { return p_.z - Href_; }
    T sigmaTiltWorld() const   ///< sqrt of the larger world-horizontal attitude variance
    {
        T Pw[3][3];
        worldAttCov(Pw);
        return std::sqrt(Pw[0][0] > Pw[1][1] ? Pw[0][0] : Pw[1][1]);
    }
    uint32_t numericalFaults() const { return faults_; }
    uint32_t noInputSteps() const { return noInputSteps_; }
    uint32_t relevels() const { return relevels_; }
    uint32_t magRejected() const { return magRejected_; }
    uint32_t initializations() const { return inits_; }
    bool inFlightInitUsed() const { return inFlightInit_; }
    uint32_t imuAgeMs(uint32_t now) const { return haveImu_ ? timebase::ageMs(imuMs_, now) : 0xFFFFFFFFu; }

    // ------------------------------------------------------------------ public maths (tested directly)
    /// Error-state continuous F for nominal attitude R, bias-corrected f and w.
    static Mat continuousF(const MatT<T, 3, 3>& R, const V& f, const V& w)
    {
        Mat F = Mat::zero();
        for (size_t i = 0; i < 3; ++i) F.a[P0 + i][V0 + i] = T(1);
        const MatT<T, 3, 3> Rf = mul(R, skew(f));
        const MatT<T, 3, 3> Wx = skew(w);
        for (size_t i = 0; i < 3; ++i)
            for (size_t j = 0; j < 3; ++j) {
                F.a[V0 + i][TH0 + j] = -Rf.a[i][j];
                F.a[V0 + i][BA0 + j] = -R.a[i][j];
                F.a[TH0 + i][TH0 + j] = -Wx.a[i][j];
            }
        for (size_t i = 0; i < 3; ++i) F.a[TH0 + i][BG0 + i] = T(-1);
        return F;
    }

    /// Continuous process-noise covariance in error-state coordinates (G Qc G^T).
    Mat continuousQ(bool withInput) const
    {
        Mat Qc = Mat::zero();
        const T qa = static_cast<T>(withInput ? cfg_.qAcc : cfg_.qNoInputAcc);
        const T qg = static_cast<T>(withInput ? cfg_.qGyro : cfg_.qNoInputGyro);
        for (size_t i = 0; i < 3; ++i) {
            Qc.a[V0 + i][V0 + i] = qa;   // R qa I R^T = qa I (isotropic)
            Qc.a[TH0 + i][TH0 + i] = qg;
            Qc.a[BA0 + i][BA0 + i] = static_cast<T>(cfg_.qBa);
            Qc.a[BG0 + i][BG0 + i] = static_cast<T>(cfg_.qBg);
        }
        if (kBaroBias && aligned_) Qc.a[BP][BP] = static_cast<T>(cfg_.qBp);
        return Qc;
    }

    /// Discrete transition and process noise used by the filter for one step.
    void discretise(T dt, bool withInput, const V& f, const V& w, Mat& Phi, Mat& Qd) const
    {
        const MatT<T, 3, 3> R = qtoR(q_);
        Mat F = withInput ? continuousF(R, f, w) : Mat::zero();
        if (!withInput)
            for (size_t i = 0; i < 3; ++i) F.a[P0 + i][V0 + i] = T(1);
        Mat Fdt = F;
        for (size_t i = 0; i < N; ++i)
            for (size_t j = 0; j < N; ++j) Fdt.a[i][j] *= dt;
        const Mat F2 = mul(Fdt, Fdt);
        Phi = Mat::identity();
        for (size_t i = 0; i < N; ++i)
            for (size_t j = 0; j < N; ++j) Phi.a[i][j] += Fdt.a[i][j] + T(0.5) * F2.a[i][j];
        if (withInput) {   // exact attitude block: Exp(w dt)^T
            const MatT<T, 3, 3> Rw = qtoR(qexp(scale(w, dt)));
            for (size_t i = 0; i < 3; ++i)
                for (size_t j = 0; j < 3; ++j) Phi.a[TH0 + i][TH0 + j] = Rw.a[j][i];
        }
        const Mat Qc = continuousQ(withInput);
        Qd = mulT(mul(Phi, Qc), Phi);
        for (size_t i = 0; i < N; ++i)
            for (size_t j = 0; j < N; ++j) Qd.a[i][j] = (Qd.a[i][j] + Qc.a[i][j]) * dt * T(0.5);
        symmetrize(Qd);
    }

    /// Nominal-state propagation (also used by the numerical-Jacobian test).
    struct Nominal {
        V p, v;
        Q q;
        V ba, bg;
        T bp;
    };
    Nominal nominal() const { return Nominal{p_, v_, q_, ba_, bg_, bp_}; }
    static Nominal propagateNominal(const Nominal& s, const V& fm, const V& wm, T dt, T g)
    {
        Nominal o = s;
        const V w = sub(wm, s.bg);
        const V f = sub(fm, s.ba);
        const Q qmid = qmul(s.q, qexp(scale(w, dt / T(2))));
        o.q = qmul(s.q, qexp(scale(w, dt)));
        qnormalize(o.q);
        const V aw = add(mul(qtoR(qmid), f), V{T(0), T(0), -g});
        o.p = add(add(s.p, scale(s.v, dt)), scale(aw, dt * dt / T(2)));
        o.v = add(s.v, scale(aw, dt));
        return o;
    }

    // ------------------------------------------------------------------ front-end concept
    void predictTo(uint32_t t)
    {
        if (!init_) return;
        while (timebase::diffMs(t, tf_) > 0) {
            const uint32_t left = static_cast<uint32_t>(timebase::diffMs(t, tf_));
            const uint32_t step = left < cfg_.maxStepMs ? left : cfg_.maxStepMs;
            const bool fresh = haveImu_ && timebase::ageMs(imuMs_, tf_) <= cfg_.imuMaxAgeMs;
            if (!fresh) ++noInputSteps_;
            propagate(static_cast<T>(step) * T(1e-3), fresh);
            tf_ += step;
            if (!init_) return;
        }
    }

    ApplyResult apply(const FusionEvent& e, float late_s, LatePolicy pol)
    {
        ApplyResult r{ApplyOutcome::NotUsed, NAN, NAN};
        if (!valid_) return r;
        switch (e.type) {
            case EvType::Imu: return imu(e);
            case EvType::Baro: return baro(e, late_s, pol);
            case EvType::GnssPos: return gnssPos(e, late_s, pol);
            case EvType::GnssVel: return gnssVel(e, late_s, pol);
            case EvType::Mag: return mag(e);
            default: return r;
        }
    }

    /// Measurement row of the heading-only magnetometer model w.r.t. the local attitude error.
    static void magHeadingRow(const MatT<T, 3, 3>& R, T (&h)[3])
    {
        for (size_t j = 0; j < 3; ++j) h[j] = R.a[2][j];   // e_z^T R
    }

    /// Test hook: injects an error-state vector exactly as a measurement update would.
    bool injectForTest(const Vec& dx) { return inject(dx); }

private:
    // ------------------------------------------------------------------ IMU / initialisation
    ApplyResult imu(const FusionEvent& e)
    {
        ApplyResult r{ApplyOutcome::Input, NAN, NAN};
        const V w{static_cast<T>(e.v[0]), static_cast<T>(e.v[1]), static_cast<T>(e.v[2])};
        const V f{static_cast<T>(e.w[0]), static_cast<T>(e.w[1]), static_cast<T>(e.w[2])};
        const bool ok = e.valid && !e.saturated && std::isfinite(w.x) && std::isfinite(w.y) && std::isfinite(w.z) &&
                        std::isfinite(f.x) && std::isfinite(f.y) && std::isfinite(f.z);
        if (!ok) {
            haveImu_ = false;
            r.outcome = ApplyOutcome::RejectedInvalid;
            return r;
        }
        if (!init_) {
            levelStep(e.tAcq, w, f);
            r.outcome = init_ ? ApplyOutcome::Initialized : ApplyOutcome::Input;
            return r;
        }
        // returning IMU after a long gap with a lost tilt: re-level roll/pitch from this sample
        if (sigmaTiltWorld() > static_cast<T>(cfg_.relevelTiltSigma)) {
            const T fn = norm(f);
            if (std::fabs(fn - static_cast<T>(cfg_.gravity)) < T(1.0)) relevel(f);
        }
        wm_ = w;
        fm_ = f;
        imuMs_ = timebase::diffMs(e.tAcq, tf_) < 0 ? tf_ : e.tAcq;
        haveImu_ = true;
        return r;
    }

    void levelStep(uint32_t t, const V& w, const V& f)
    {
        if (!lvlActive_) {
            lvlActive_ = true;
            lvlStart_ = t;
            lvlFirstData_ = haveAnyImu_ ? lvlFirstData_ : t;
            lvlN_ = 0u;
            lvlF_ = V{0, 0, 0};
        }
        haveAnyImu_ = true;
        const bool quiet = norm(w) <= static_cast<T>(cfg_.initMaxRate) &&
                           std::fabs(norm(f) - static_cast<T>(cfg_.gravity)) <= static_cast<T>(cfg_.initMaxAccelErr);
        // in-flight: running mean over ~1 s
        const T a = T(0.02);
        flF_ = flN_ == 0u ? f : add(scale(flF_, T(1) - a), scale(f, a));
        ++flN_;
        if (!quiet) {
            lvlActive_ = false;
            if (timebase::ageMs(lvlFirstData_, t) >= cfg_.inFlightInitMs && flN_ >= 100u) {
                initialise(t, flF_, false);
            }
            return;
        }
        lvlF_ = add(lvlF_, f);
        ++lvlN_;
        if (timebase::ageMs(lvlStart_, t) >= cfg_.initWindowMs && lvlN_ >= cfg_.initMinSamples)
            initialise(t, scale(lvlF_, T(1) / static_cast<T>(lvlN_)), true);
    }

    /// Roll/pitch from the mean specific force (body "up" = f / |f|), yaw from the magnetometer.
    static Q levelQuat(const V& fMean, T yawNed)
    {
        const V u = scale(fMean, T(1) / norm(fMean));   // body-frame direction of world UP
        // FRD: up in body = (-sin(pitch), sin(roll)cos(pitch), cos(roll)cos(pitch)) * (-1) ... derive from
        // R^T e_up with NED_from_FRD: e_up = -e_down; body down = R_nb^T e_d = (-sp, sr cp, cr cp)
        const T roll = std::atan2(-u.y, -u.z);
        const T pitch = std::atan2(u.x, std::sqrt(u.y * u.y + u.z * u.z));
        return fromEulerNedZyx(roll, pitch, yawNed);
    }

    void initialise(uint32_t t, const V& fMean, bool quasiStatic)
    {
        T yaw = T(0);
        bool yawFromMag = false;
        const Q q0 = levelQuat(fMean, T(0));
        if (haveMag_) {
            const V mw = mul(qtoR(q0), lastMag_);   // field in a yaw-0 ENU frame
            const T mh = std::sqrt(mw.x * mw.x + mw.y * mw.y);
            const T fieldErr = std::fabs(norm(lastMag_) / static_cast<T>(cfg_.magFieldUt) - T(1));
            if (mh > T(1) && fieldErr <= static_cast<T>(cfg_.magFieldTol)) {
                // alpha (ENU angle of the horizontal field); reference alpha_ref. Rotating the body by
                // yaw psi (NED, clockwise) rotates the measured world angle by -psi: alpha = alpha0 - ... ->
                const T alpha0 = std::atan2(mw.y, mw.x);
                const T aRef = alphaRef();
                yaw = wrapPi(alpha0 - aRef);   // NED yaw (clockwise) == -ENU rotation: see mathematics doc 4.6
                yawFromMag = true;
            }
        }
        q_ = levelQuat(fMean, yaw);
        p_ = V{0, 0, haveBaro_ ? lastBaro_ : T(0)};
        v_ = V{0, 0, 0};
        ba_ = V{0, 0, 0};
        bg_ = V{0, 0, 0};
        bp_ = T(0);
        Href_ = T(0);
        aligned_ = false;
        posSet_ = false;
        alignAcc_ = 0.0;
        alignCount_ = 0u;
        P_ = Mat::zero();
        const T sxy = static_cast<T>(cfg_.initPosSigmaNoGnss);
        P_.a[0][0] = P_.a[1][1] = sxy * sxy;
        P_.a[2][2] = static_cast<T>(cfg_.baroSigma * cfg_.baroSigma);
        const T sv = static_cast<T>(quasiStatic ? cfg_.initVelSigma : cfg_.inFlightVelSigma);
        for (size_t i = 0; i < 3; ++i) P_.a[V0 + i][V0 + i] = sv * sv;
        const T st = static_cast<T>(quasiStatic ? cfg_.initTiltSigma : cfg_.inFlightTiltSigma);
        const T sy = static_cast<T>(yawFromMag ? cfg_.initYawSigmaMag : cfg_.initYawSigmaNoMag);
        // world-frame attitude covariance diag(st, st, sy) mapped to the local error: P_th = R^T Pw R
        const MatT<T, 3, 3> R = qtoR(q_);
        for (size_t i = 0; i < 3; ++i)
            for (size_t j = 0; j < 3; ++j) {
                T s = T(0);
                for (size_t k = 0; k < 3; ++k) {
                    const T d = k < 2 ? st * st : sy * sy;
                    s += R.a[k][i] * d * R.a[k][j];
                }
                P_.a[TH0 + i][TH0 + j] = s;
            }
        for (size_t i = 0; i < 3; ++i) {
            P_.a[BA0 + i][BA0 + i] = static_cast<T>(cfg_.initBaSigma * cfg_.initBaSigma);
            P_.a[BG0 + i][BG0 + i] = static_cast<T>(cfg_.initBgSigma * cfg_.initBgSigma);
        }
        if (!quasiStatic && haveGnssVel_ && timebase::ageMs(gnssVelMs_, t) < 1000u) v_ = lastGnssVel_;
        tf_ = t;
        init_ = true;
        inFlightInit_ = !quasiStatic;
        ++inits_;
        lvlActive_ = false;
        haveImu_ = false;
        baroRejectRun_ = 0u;
    }

    void relevel(const V& f)
    {
        const V e = eulerNedZyx(q_);
        q_ = levelQuat(f, e.z);
        const T st = static_cast<T>(cfg_.inFlightTiltSigma);
        for (size_t i = 0; i < N; ++i)
            for (size_t j = 0; j < 3; ++j) P_.a[i][TH0 + j] = P_.a[TH0 + j][i] = T(0);
        const MatT<T, 3, 3> R = qtoR(q_);
        const T sy = std::sqrt(yawVarWorld());
        for (size_t i = 0; i < 3; ++i)
            for (size_t j = 0; j < 3; ++j) {
                T s = T(0);
                for (size_t k = 0; k < 3; ++k) s += R.a[k][i] * (k < 2 ? st * st : sy * sy + T(1e-4)) * R.a[k][j];
                P_.a[TH0 + i][TH0 + j] = s;
            }
        ++relevels_;
    }

    T alphaRef() const
    {
        // reference field in ENU: horizontal part points to magnetic north = true north rotated by the
        // declination D (east positive): direction (sin D, cos D) -> alpha_ref = atan2(cos D, sin D)
        const T D = static_cast<T>(cfg_.magDeclinationRad);
        return std::atan2(std::cos(D), std::sin(D));
    }

    // ------------------------------------------------------------------ propagation
    void propagate(T dt, bool withInput)
    {
        Mat Phi, Qd;
        const V w = withInput ? sub(wm_, bg_) : V{0, 0, 0};
        const V f = withInput ? sub(fm_, ba_) : V{0, 0, 0};
        discretise(dt, withInput, f, w, Phi, Qd);
        Nominal s = nominal();
        if (withInput) {
            s = propagateNominal(s, fm_, wm_, dt, static_cast<T>(cfg_.gravity));
        } else {
            s.p = add(s.p, scale(s.v, dt));
        }
        Mat P = mulT(mul(Phi, P_), Phi);
        for (size_t i = 0; i < N; ++i)
            for (size_t j = 0; j < N; ++j) P.a[i][j] += Qd.a[i][j];
        symmetrize(P);
        if (!finiteNominal(s) || !allFinite(P) || !plausibleCovariance(P)) {
            fault();
            return;
        }
        p_ = s.p;
        v_ = s.v;
        q_ = s.q;
        P_ = P;
    }

    static bool finiteNominal(const Nominal& s)
    {
        return std::isfinite(s.p.x) && std::isfinite(s.p.y) && std::isfinite(s.p.z) && std::isfinite(s.v.x) &&
               std::isfinite(s.v.y) && std::isfinite(s.v.z) && std::isfinite(s.q.w) && std::isfinite(s.q.x) &&
               std::isfinite(s.q.y) && std::isfinite(s.q.z);
    }

    // ------------------------------------------------------------------ updates
    /// One gated scalar update into the accumulated error dx. Returns false if gated out.
    bool scalar(Vec& dx, size_t i0, T h0, size_t i1, T h1, T nuRaw, T R, T gate, float* nisOut, float* innOut)
    {
        T Hdx = h0 * dx.v[i0] + (i1 != i0 ? h1 * dx.v[i1] : T(0));
        const T nu = nuRaw - Hdx;
        T S = R + h0 * h0 * P_.a[i0][i0];
        if (i1 != i0) S += T(2) * h0 * h1 * P_.a[i0][i1] + h1 * h1 * P_.a[i1][i1];
        if (!(S > T(0)) || !std::isfinite(S)) return false;
        const T nis = nu * nu / S;
        if (nisOut != nullptr && std::isnan(*nisOut)) {
            *nisOut = static_cast<float>(nis);
            *innOut = static_cast<float>(nu / std::sqrt(S));
        }
        if (nis > gate) return false;
        if (i1 != i0) {
            const size_t idx[2] = {i0, i1};
            const T h[2] = {h0, h1};
            return josephScalarUpdate(P_, dx, idx, h, nu, R);
        }
        const size_t idx[1] = {i0};
        const T h[1] = {h0};
        return josephScalarUpdate(P_, dx, idx, h, nu, R);
    }

    /// Injects dx into the nominal state and applies the reset Jacobian.
    bool inject(const Vec& dx)
    {
        if (!allFinite(dx)) {
            fault();
            return false;
        }
        p_ = add(p_, V{dx.v[0], dx.v[1], dx.v[2]});
        v_ = add(v_, V{dx.v[3], dx.v[4], dx.v[5]});
        const V dth{dx.v[6], dx.v[7], dx.v[8]};
        q_ = qmul(q_, qexp(dth));
        qnormalize(q_);
        ba_ = add(ba_, V{dx.v[9], dx.v[10], dx.v[11]});
        bg_ = add(bg_, V{dx.v[12], dx.v[13], dx.v[14]});
        if (kBaroBias) bp_ += dx.v[N - 1];
        if (!(kBaroBias && aligned_)) bp_ = T(0);
        // reset: G = I except the attitude block I - [dth/2]x ;  P <- G P G^T
        const MatT<T, 3, 3> Gt = [&] {
            MatT<T, 3, 3> g = MatT<T, 3, 3>::identity();
            const MatT<T, 3, 3> s = skew(scale(dth, T(0.5)));
            for (size_t i = 0; i < 3; ++i)
                for (size_t j = 0; j < 3; ++j) g.a[i][j] -= s.a[i][j];
            return g;
        }();
        // rows TH: P[th,:] <- Gt P[th,:]
        T tmp[3][N];
        for (size_t i = 0; i < 3; ++i)
            for (size_t j = 0; j < N; ++j) {
                T s = T(0);
                for (size_t k = 0; k < 3; ++k) s += Gt.a[i][k] * P_.a[TH0 + k][j];
                tmp[i][j] = s;
            }
        for (size_t i = 0; i < 3; ++i)
            for (size_t j = 0; j < N; ++j) P_.a[TH0 + i][j] = tmp[i][j];
        // columns TH: P[:,th] <- P[:,th] Gt^T
        for (size_t i = 0; i < N; ++i) {
            T row[3];
            for (size_t j = 0; j < 3; ++j) {
                T s = T(0);
                for (size_t k = 0; k < 3; ++k) s += P_.a[i][TH0 + k] * Gt.a[j][k];
                row[j] = s;
            }
            for (size_t j = 0; j < 3; ++j) P_.a[i][TH0 + j] = row[j];
        }
        symmetrize(P_);
        if (!plausibleCovariance(P_)) {
            fault();
            return false;
        }
        return true;
    }

    T lateDz(size_t axisState, float late_s, LatePolicy pol, T& dR) const
    {
        dR = T(0);
        if (late_s <= 0.0f || pol != LatePolicy::AcqExtrapolate) return T(0);
        const T d = static_cast<T>(late_s);
        if (axisState < 3) {   // position axis: + v d
            dR = P_.a[V0 + axisState][V0 + axisState] * d * d + static_cast<T>(cfg_.qAcc) * d * d * d / T(3);
            return (axisState == 0 ? v_.x : axisState == 1 ? v_.y : v_.z) * d;
        }
        // velocity axis: + a_w d (from the held IMU sample)
        const size_t ax = axisState - 3;
        V aw{0, 0, 0};
        if (haveImu_) aw = add(mul(qtoR(q_), sub(fm_, ba_)), V{0, 0, -static_cast<T>(cfg_.gravity)});
        dR = (P_.a[BA0 + ax][BA0 + ax] + T(0.01)) * d * d + static_cast<T>(cfg_.qAcc) * d;
        return (ax == 0 ? aw.x : ax == 1 ? aw.y : aw.z) * d;
    }

    ApplyResult finish(Vec& dx, int nAccepted, int nTried, float nis, float inn, bool recovered = false)
    {
        ApplyResult r{ApplyOutcome::RejectedGate, nis, inn};
        if (nTried == 0) {
            r.outcome = ApplyOutcome::NotUsed;
            return r;
        }
        if (nAccepted == 0) return r;
        if (!inject(dx)) {
            r.outcome = ApplyOutcome::NumericalFault;
            return r;
        }
        r.outcome = recovered ? ApplyOutcome::AcceptedRecovery : ApplyOutcome::Accepted;
        return r;
    }

    ApplyResult baro(const FusionEvent& e, float late_s, LatePolicy pol)
    {
        if (!e.valid || !std::isfinite(e.v[0])) return ApplyResult{ApplyOutcome::RejectedInvalid, NAN, NAN};
        lastBaro_ = static_cast<T>(e.v[0]);
        haveBaro_ = true;
        if (!init_) return ApplyResult{ApplyOutcome::NotUsed, NAN, NAN};
        T dR;
        const T dz = lateDz(2, late_s, pol, dR);
        const bool bp = kBaroBias && aligned_;
        const T z = static_cast<T>(e.v[0]) + Href_ + dz;
        const T pred = p_.z + (bp ? bp_ : T(0));
        T nu = z - pred;
        const T R = static_cast<T>(cfg_.baroSigma * cfg_.baroSigma) + dR;
        T S = R + P_.a[2][2] + (bp ? T(2) * P_.a[2][N - 1] + P_.a[N - 1][N - 1] : T(0));
        bool recovered = false;
        if (nu * nu / S > static_cast<T>(cfg_.baroGateNis)) {
            if (++baroRejectRun_ < cfg_.baroRejectRecovery) {
                return ApplyResult{ApplyOutcome::RejectedGate, static_cast<float>(nu * nu / S),
                                   static_cast<float>(nu / std::sqrt(S))};
            }
            P_.a[2][2] += nu * nu;   // persistent disagreement: re-anchor (same rule as Candidate C)
            recovered = true;
            ++reanchors_;
        }
        baroRejectRun_ = 0u;
        Vec dx{};
        float nis = NAN, inn = NAN;
        const bool ok = scalar(dx, 2, T(1), bp ? size_t(N - 1) : size_t(2), T(1), nu, R, T(1e30), &nis, &inn);
        return finish(dx, ok ? 1 : 0, 1, nis, inn, recovered);
    }

    ApplyResult gnssPos(const FusionEvent& e, float late_s, LatePolicy pol)
    {
        if (!e.valid || !std::isfinite(e.v[0]) || !std::isfinite(e.v[1]) || !std::isfinite(e.v[2]) ||
            !(e.w[0] > 0.0f) || !(e.w[2] > 0.0f))
            return ApplyResult{ApplyOutcome::RejectedInvalid, NAN, NAN};
        lastGnssPos_ = V{static_cast<T>(e.v[0]), static_cast<T>(e.v[1]), static_cast<T>(e.v[2])};
        haveGnssPos_ = true;
        if (!init_) return ApplyResult{ApplyOutcome::NotUsed, NAN, NAN};
        if (!posSet_) {   // first fix sets the horizontal position (local origin is the GNSS origin)
            p_.x = lastGnssPos_.x;
            p_.y = lastGnssPos_.y;
            const T s = static_cast<T>(e.w[0] > cfg_.gnssHMinSigma ? e.w[0] : cfg_.gnssHMinSigma);
            for (size_t i = 0; i < 2; ++i)
                for (size_t j = 0; j < N; ++j) P_.a[i][j] = P_.a[j][i] = T(0);
            P_.a[0][0] = P_.a[1][1] = s * s;
            posSet_ = true;
        }
        if (!aligned_) {
            if (std::sqrt(P_.a[2][2]) <= static_cast<T>(cfg_.alignMaxSigma)) {
                if (alignCount_ < kMaxAlignFixes) alignRes_[alignCount_] = static_cast<double>(e.v[2]) - static_cast<double>(p_.z);
                alignAcc_ += e.w[2];
                if (++alignCount_ >= alignTarget()) align();
            }
        }
        Vec dx{};
        float nis = NAN, inn = NAN;
        int acc = 0, tried = 0;
        if (cfg_.useGnssHorizontal) {
            const T s = static_cast<T>(e.w[0] > cfg_.gnssHMinSigma ? e.w[0] : cfg_.gnssHMinSigma);
            for (size_t i = 0; i < 2; ++i) {
                T dR;
                const T dz = lateDz(i, late_s, pol, dR);
                const T z = (i == 0 ? lastGnssPos_.x : lastGnssPos_.y) + dz;
                const T pr = i == 0 ? p_.x : p_.y;
                ++tried;
                if (scalar(dx, i, T(1), i, T(1), z - pr, s * s + dR, static_cast<T>(cfg_.gnssGateNis), &nis, &inn))
                    ++acc;
            }
        }
        if (cfg_.useGnssHeight && aligned_) {
            const T s = static_cast<T>(e.w[2] > cfg_.gnssVMinSigma ? e.w[2] : cfg_.gnssVMinSigma);
            T dR;
            const T dz = lateDz(2, late_s, pol, dR);
            ++tried;
            if (scalar(dx, 2, T(1), 2, T(1), lastGnssPos_.z + dz - p_.z, s * s + dR, static_cast<T>(cfg_.gnssGateNis),
                       &nis, &inn))
                ++acc;
        }
        return finish(dx, acc, tried, nis, inn);
    }

    ApplyResult gnssVel(const FusionEvent& e, float late_s, LatePolicy pol)
    {
        if (!e.valid || !std::isfinite(e.v[0]) || !std::isfinite(e.v[1]) || !std::isfinite(e.v[2]) || !(e.w[0] > 0.0f))
            return ApplyResult{ApplyOutcome::RejectedInvalid, NAN, NAN};
        lastGnssVel_ = V{static_cast<T>(e.v[0]), static_cast<T>(e.v[1]), static_cast<T>(e.v[2])};
        haveGnssVel_ = true;
        gnssVelMs_ = e.tAcq;
        if (!init_) return ApplyResult{ApplyOutcome::NotUsed, NAN, NAN};
        const T s = static_cast<T>(e.w[0] > cfg_.gnssVelMinSigma ? e.w[0] : cfg_.gnssVelMinSigma);
        Vec dx{};
        float nis = NAN, inn = NAN;
        int acc = 0, tried = 0;
        for (size_t i = 0; i < 3; ++i) {
            if (i < 2 && !cfg_.useGnssHorizontal) continue;
            if (i == 2 && !cfg_.useGnssVz) continue;
            T dR;
            const T dz = lateDz(3 + i, late_s, pol, dR);
            const T z = (i == 0 ? lastGnssVel_.x : i == 1 ? lastGnssVel_.y : lastGnssVel_.z) + dz;
            const T pr = i == 0 ? v_.x : i == 1 ? v_.y : v_.z;
            ++tried;
            if (scalar(dx, V0 + i, T(1), V0 + i, T(1), z - pr, s * s + dR, static_cast<T>(cfg_.gnssGateNis), &nis,
                       &inn))
                ++acc;
        }
        return finish(dx, acc, tried, nis, inn);
    }

    void worldAttCov(T (&Pw)[3][3]) const
    {
        const MatT<T, 3, 3> R = qtoR(q_);
        for (size_t i = 0; i < 3; ++i)
            for (size_t j = 0; j < 3; ++j) {
                T s = T(0);
                for (size_t k = 0; k < 3; ++k)
                    for (size_t l = 0; l < 3; ++l) s += R.a[i][k] * P_.a[TH0 + k][TH0 + l] * R.a[j][l];
                Pw[i][j] = s;
            }
    }
    T yawVarWorld() const
    {
        T Pw[3][3];
        worldAttCov(Pw);
        return Pw[2][2];
    }

    ApplyResult mag(const FusionEvent& e)
    {
        const V mb{static_cast<T>(e.v[0]), static_cast<T>(e.v[1]), static_cast<T>(e.v[2])};
        if (!e.valid || !std::isfinite(mb.x) || !std::isfinite(mb.y) || !std::isfinite(mb.z))
            return ApplyResult{ApplyOutcome::RejectedInvalid, NAN, NAN};
        lastMag_ = mb;
        haveMag_ = true;
        if (!init_ || !cfg_.useMag) return ApplyResult{ApplyOutcome::NotUsed, NAN, NAN};
        T Pw[3][3];
        worldAttCov(Pw);
        const T tiltVar = Pw[0][0] > Pw[1][1] ? Pw[0][0] : Pw[1][1];
        if (std::sqrt(tiltVar) > static_cast<T>(cfg_.magMaxTiltSigmaRad)) return ApplyResult{ApplyOutcome::NotUsed, NAN, NAN};
        const MatT<T, 3, 3> R = qtoR(q_);
        const V mw = mul(R, mb);
        const T mag = norm(mw);
        const T mh2 = mw.x * mw.x + mw.y * mw.y;
        const T dip = std::atan2(-mw.z, std::sqrt(mh2));
        if (std::fabs(mag / static_cast<T>(cfg_.magFieldUt) - T(1)) > static_cast<T>(cfg_.magFieldTol) ||
            std::fabs(dip - static_cast<T>(cfg_.magInclinationRad)) > static_cast<T>(cfg_.magDipTolDeg) * T(0.0174533) ||
            mh2 < T(1)) {
            ++magRejected_;
            return ApplyResult{ApplyOutcome::RejectedInvalid, NAN, NAN};
        }
        const T eps = wrapPi(alphaRef() - std::atan2(mw.y, mw.x));
        T H[N] = {};
        T hrow[3];
        magHeadingRow(R, hrow);
        for (size_t j = 0; j < 3; ++j) H[TH0 + j] = hrow[j];
        // tilt-leakage inflation: (mz/mh^2) [mx my] Pw_xy [mx my]^T (mz/mh^2)
        const T c = mw.z / mh2;
        const T lx = -c * mw.x, ly = -c * mw.y;
        const T leak = lx * lx * Pw[0][0] + T(2) * lx * ly * Pw[0][1] + ly * ly * Pw[1][1];
        const T Rm = static_cast<T>(cfg_.magSigmaRad * cfg_.magSigmaRad) + leak;
        T PHt[N];
        for (size_t i = 0; i < N; ++i) {
            T s = T(0);
            for (size_t k = 0; k < 3; ++k) s += P_.a[i][TH0 + k] * H[TH0 + k];
            PHt[i] = s;
        }
        T S = Rm;
        for (size_t k = 0; k < 3; ++k) S += H[TH0 + k] * PHt[TH0 + k];
        if (!(S > T(0))) return ApplyResult{ApplyOutcome::NumericalFault, NAN, NAN};
        const T nis = eps * eps / S;
        ApplyResult r{ApplyOutcome::RejectedGate, static_cast<float>(nis), static_cast<float>(eps / std::sqrt(S))};
        if (nis > static_cast<T>(cfg_.magGateNis)) {
            ++magRejected_;
            return r;
        }
        T K[N];
        for (size_t i = 0; i < N; ++i) K[i] = PHt[i] / S;
        // heading-only: remove the world-horizontal part of the attitude correction from the gain
        const V kth{K[TH0], K[TH0 + 1], K[TH0 + 2]};
        const V kw = mul(R, kth);
        const V kc = mulT(R, V{T(0), T(0), kw.z});
        K[TH0] = kc.x;
        K[TH0 + 1] = kc.y;
        K[TH0 + 2] = kc.z;
        josephGeneralGain(P_, H, K, Rm);
        Vec dx{};
        for (size_t i = 0; i < N; ++i) dx.v[i] = K[i] * eps;
        if (!inject(dx)) {
            r.outcome = ApplyOutcome::NumericalFault;
            return r;
        }
        r.outcome = ApplyOutcome::Accepted;
        return r;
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
        p_.z += Href_;
        aligned_ = true;
        P_.a[2][2] += sa * sa;
        if (kBaroBias) {
            P_.a[N - 1][N - 1] = sa * sa;
            P_.a[2][N - 1] = P_.a[N - 1][2] = -sa * sa;
        }
    }

    void fault()
    {
        ++faults_;
        init_ = false;
        aligned_ = false;
        lvlActive_ = false;
        flN_ = 0u;
        haveAnyImu_ = false;
    }

    EskfConfig cfg_;
    bool valid_;
    bool init_ = false;
    bool aligned_ = false;
    bool posSet_ = false;
    bool inFlightInit_ = false;
    uint32_t tf_ = 0u;
    V p_{}, v_{};
    Q q_{1, 0, 0, 0};
    V ba_{}, bg_{};
    T bp_ = T(0);
    Mat P_{};
    T Href_ = T(0);
    // inputs
    V wm_{}, fm_{};
    bool haveImu_ = false;
    uint32_t imuMs_ = 0u;
    // levelling
    bool lvlActive_ = false;
    bool haveAnyImu_ = false;
    uint32_t lvlStart_ = 0u, lvlFirstData_ = 0u, lvlN_ = 0u, flN_ = 0u;
    V lvlF_{}, flF_{};
    // latest aiding samples (for initialisation)
    V lastMag_{};
    bool haveMag_ = false;
    T lastBaro_ = T(0);
    bool haveBaro_ = false;
    V lastGnssPos_{}, lastGnssVel_{};
    bool haveGnssPos_ = false, haveGnssVel_ = false;
    uint32_t gnssVelMs_ = 0u;
    // alignment
    double alignRes_[32] = {};
    double alignAcc_ = 0.0;
    uint32_t alignCount_ = 0u;
    uint32_t baroRejectRun_ = 0u;
    // counters
    uint32_t faults_ = 0u, noInputSteps_ = 0u, relevels_ = 0u, magRejected_ = 0u, inits_ = 0u, reanchors_ = 0u;
};

}  // namespace m10
}  // namespace pg

#endif  // PARAGUARDIAN_ALGORITHMS_NAVIGATION_EXPERIMENTAL_ERROR_STATE_KF_HPP
