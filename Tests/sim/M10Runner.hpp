/**
 ******************************************************************************
 * @file    M10Runner.hpp
 * @brief   Milestone 10: runs every candidate estimator on IDENTICAL frames
 *          built from one simulated sensor stream, replays the PRODUCTION
 *          safety logic per candidate, and computes metrics against truth.
 *
 * DATA PATH (same for every candidate):
 *   M10Simulator events --(equivalent single-sensor preprocessing)--> ProcessedSensorFrame (100 Hz)
 *     Madgwick AttitudeEstimator (production code, default AttitudeConfig)  [shared by A, B, C]
 *     A  VerticalNavigationEstimator + ConstantAccelerationModel (production code, default config)
 *     B  KinematicVerticalEstimator<3> (Milestone 9 code, aero pseudo-measurement OFF)
 *     C  BiasAwareVerticalLkf<float>   via the common FusionFrontEnd
 *     D  ErrorStateKf<float, false>    via the common FusionFrontEnd
 *     E  ErrorStateKf<float, true>     via the common FusionFrontEnd
 *   The frame is built with the production adapters (attitudeInputFromFrame,
 *   navigationInputFrom, safetyInputFrom). New samples of a frame are handed to
 *   B/C/D/E in tag order. In the redundant-sensor mode the frame comes from the
 *   real PreprocessingPipeline (3 IMUs, 2 barometers, real voter) instead.
 *
 * NO TRUTH LEAKAGE: estimators receive frames only; truth is read in evaluate()
 * after the estimators produced their output for that frame.
 ******************************************************************************
 */
#ifndef PARAGUARDIAN_TESTS_SIM_M10_RUNNER_HPP
#define PARAGUARDIAN_TESTS_SIM_M10_RUNNER_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "Algorithms/Attitude/AttitudeEstimator.hpp"
#include "Algorithms/Attitude/AttitudeFrameAdapter.hpp"
#include "Algorithms/Navigation/ConstantAccelerationModel.hpp"
#include "Algorithms/Navigation/Experimental/BiasAwareVerticalLkf.hpp"
#include "Algorithms/Navigation/Experimental/ErrorStateKf.hpp"
#include "Algorithms/Navigation/Experimental/M10Fusion.hpp"
#include "Algorithms/Navigation/Kinematic/KinematicVerticalEstimator.hpp"
#include "Algorithms/Navigation/NavigationInputAdapter.hpp"
#include "Algorithms/Navigation/VerticalNavigationEstimator.hpp"
#include "Algorithms/Safety/SafetyInput.hpp"
#include "Algorithms/Safety/SafetyMonitor.hpp"
#include "Processing/PreprocessingPipeline.hpp"
#include "sim/M10Simulator.hpp"
#include "sim/SensorSimulator.hpp"

namespace m10run {

using namespace pg::m10;
using m10sim::kG;
using m10sim::kPi;

enum class Kind { ProdUkf, Kin3, Lkf, Eskf15, Eskf16 };

struct Candidate {
    std::string name;
    Kind kind;
    pg::kin::KinConfig kin{};
    LkfConfig lkf{};
    EskfConfig eskf{};
    LatePolicy policy = LatePolicy::TagAtDelivery;
    bool kinAcqTag = false;   ///< B: give the GNSS acquisition time instead of the delivery time
};

/// One new sample of a frame, with both its acquisition and delivery time.
struct Item {
    FusionEvent e;
};

struct FrameCtx {
    const pg::ProcessedSensorFrame* f;
    const pg::AttitudeEstimate* att;   ///< Madgwick (shared)
    std::vector<Item> items;           ///< new samples this frame (Imu, VertAccel, Baro, GnssPos, GnssVel, Mag)
    uint32_t now;
    double magDeclRad;                 ///< configuration given to D/E (and used to reference Madgwick yaw)
};

/// What every candidate reports each frame (evaluation reads this only).
struct NavOut {
    bool init = false;
    uint32_t t = 0;
    double hBf = NAN, vz = NAN, az = NAN, sh = NAN, sv = NAN;
    double hNative = NAN;         ///< altitude in the estimator's own datum (baro frame or MSL), matches P2 / sh
    bool nativeMsl = false;
    double hMsl = NAN;            ///< MSL altitude output, NaN if the estimator has none
    bool hValid = false, vValid = false;
    double P2[2][2] = {{NAN, NAN}, {NAN, NAN}};
    QuatT<double> q{1, 0, 0, 0};
    bool attValid = false;
    bool attIsMagnetic = false;   ///< Madgwick yaw is magnetic: rotate by the declination before comparing
    double vertAccelErrInput = NAN;   ///< gravity-compensated vertical acceleration the candidate uses
    uint32_t vertAccelT = 0;
    double baVert = NAN;          ///< effective vertical accel bias estimate (up), NaN if none
    double bp = NAN, hRef = NAN;  ///< barometer bias and alignment constant
    V3<double> baBody{NAN, NAN, NAN}, bgBody{NAN, NAN, NAN};
    uint32_t numericalFaults = 0;
    int navState = 0;             ///< 0 ok, 1 degraded, 2 unavailable
};

struct SourceStat {
    std::vector<float> nis, innov;
    uint32_t accepted = 0, rejected = 0;
};

class Instance {
public:
    virtual ~Instance() = default;
    virtual void frame(const FrameCtx& c) = 0;
    virtual NavOut out() const = 0;
    /// Full-state NEES against the truth (evaluation only). NaN if not applicable.
    virtual double fullNees(const m10sim::TruthSample&, double /*baroRefAlt*/) const { return NAN; }
    virtual int fullDim() const { return 0; }
    /// NEES of sub-blocks (position, velocity, attitude, accel bias, gyro bias) for the ESKF; empty otherwise.
    virtual std::vector<double> neesBlocks(const m10sim::TruthSample&) const { return {}; }
    std::string name;
    std::map<int, SourceStat> stats;   ///< by EvType (as int)
    pg::NavigationEstimate navEstimate(uint32_t now, uint32_t seq) const
    {
        const NavOut o = out();
        pg::NavigationEstimate n{};
        n.sequence = seq;
        n.timestampMs = o.t;
        n.computedAtMs = now;
        n.estimator = pg::NavEstimatorId::VerticalUkf;
        n.state = !o.init ? pg::NavState::Unavailable
                          : (o.navState == 0 ? pg::NavState::Tracking
                                             : (o.navState == 1 ? pg::NavState::Degraded : pg::NavState::Unavailable));
        n.altitude_m = static_cast<float>(o.hBf);
        n.verticalVelocity_mps = static_cast<float>(o.vz);
        n.verticalAccel_mps2 = static_cast<float>(o.az);
        n.altitudeSigma_m = static_cast<float>(o.sh);
        n.velocitySigma_mps = static_cast<float>(o.sv);
        n.altitudeValid = o.init && o.hValid;
        n.velocityValid = o.init && o.vValid;
        n.accelerationValid = o.init && std::isfinite(o.az);
        return n;
    }

protected:
    void record(EvType t, const ApplyResult& r)
    {
        SourceStat& s = stats[static_cast<int>(t)];
        if (std::isfinite(r.nis)) {
            s.nis.push_back(r.nis);
            s.innov.push_back(r.innov);
        }
        if (r.outcome == ApplyOutcome::Accepted || r.outcome == ApplyOutcome::AcceptedRecovery) ++s.accepted;
        if (r.outcome == ApplyOutcome::RejectedGate) ++s.rejected;
    }
};

// ---------------------------------------------------------------------------- A: production
class ProdInstance : public Instance {
public:
    ProdInstance() : model_(pg::ConstantAccelerationModel::fromConfig(pg::NavigationConfig{})), nav_(pg::NavigationConfig{}, model_) {}
    void frame(const FrameCtx& c) override
    {
        const pg::NavigationEstimate& e = nav_.update(pg::navigationInputFrom(*c.f, *c.att));
        att_ = *c.att;
        auto rec = [&](EvType t, const pg::MeasurementDiagnostics& d) {
            SourceStat& s = stats[static_cast<int>(t)];
            if ((d.last == pg::MeasurementOutcome::Accepted || d.last == pg::MeasurementOutcome::AcceptedInflated ||
                 d.last == pg::MeasurementOutcome::RejectedGate) &&
                std::isfinite(d.nis)) {
                s.nis.push_back(d.nis);
                s.innov.push_back(d.innovation / d.innovationSigma);
            }
            if (d.last == pg::MeasurementOutcome::Accepted || d.last == pg::MeasurementOutcome::AcceptedInflated) ++s.accepted;
            if (d.last == pg::MeasurementOutcome::RejectedGate) ++s.rejected;
        };
        rec(EvType::Baro, e.baro);
        rec(EvType::GnssVel, e.gnss);
        rec(EvType::VertAccel, e.accel);
    }
    NavOut out() const override
    {
        const pg::NavigationEstimate& e = nav_.latest();
        NavOut o;
        o.init = e.state != pg::NavState::Uninitialized && e.state != pg::NavState::Initializing &&
                 e.state != pg::NavState::NumericalFault && e.state != pg::NavState::Unavailable;
        o.t = e.timestampMs;
        o.hBf = e.altitude_m;
        o.hNative = o.hBf;
        o.vz = e.verticalVelocity_mps;
        o.az = e.verticalAccel_mps2;
        o.sh = e.altitudeSigma_m;
        o.sv = e.velocitySigma_mps;
        o.hValid = e.altitudeValid;
        o.vValid = e.velocityValid;
        for (int i = 0; i < 2; ++i)
            for (int j = 0; j < 2; ++j) o.P2[i][j] = e.covariance[i][j];
        madgwickInto(att_, o);
        o.numericalFaults = e.numericalFaults;
        o.navState = e.state == pg::NavState::Tracking || e.state == pg::NavState::Recovering ? 0
                     : e.state == pg::NavState::Degraded                                       ? 1
                                                                                                : 2;
        return o;
    }
    const pg::NavigationEstimate& estimate() const { return nav_.latest(); }
    static void madgwickInto(const pg::AttitudeEstimate& a, NavOut& o)
    {
        o.q = QuatT<double>{a.q.w, a.q.x, a.q.y, a.q.z};
        o.attValid = a.orientationValid;
        o.attIsMagnetic = true;
        o.vertAccelErrInput = a.linearAccel.valid ? a.linearAccel.vertical_mps2 : NAN;
        o.vertAccelT = a.linearAccel.timestampMs;
    }

private:
    pg::ConstantAccelerationModel model_;
    pg::VerticalNavigationEstimator nav_;
    pg::AttitudeEstimate att_{};
};

// ---------------------------------------------------------------------------- B: Milestone 9
class KinInstance : public Instance {
public:
    KinInstance(const pg::kin::KinConfig& c, bool acqTag) : kin_(c), acq_(acqTag) {}
    void frame(const FrameCtx& c) override
    {
        att_ = *c.att;
        for (const Item& it : c.items) {
            const FusionEvent& e = it.e;
            const uint32_t t = (e.type == EvType::GnssPos || e.type == EvType::GnssVel) && !acq_ ? e.tDel : e.tAcq;
            const auto before = kin_.estimate();
            switch (e.type) {
                case EvType::VertAccel: kin_.accel(t, e.v[0], e.valid); break;
                case EvType::Baro: kin_.baro(t, e.v[0], e.valid); break;
                case EvType::GnssPos: kin_.gnssAltitude(t, e.v[2], e.w[2], e.valid); break;
                case EvType::GnssVel: kin_.gnssVelocity(t, e.v[2], e.w[0], e.valid); break;
                default: break;
            }
            const auto& after = kin_.estimate();
            auto rec = [&](EvType ty, const pg::kin::SourceStats& b, const pg::kin::SourceStats& a) {
                SourceStat& s = stats[static_cast<int>(ty)];
                if (a.accepted > b.accepted) ++s.accepted;
                if (a.rejectedGate > b.rejectedGate) ++s.rejected;
                if ((a.accepted > b.accepted || a.rejectedGate > b.rejectedGate) && std::isfinite(a.lastNis)) s.nis.push_back(a.lastNis);
            };
            if (e.type == EvType::Baro) rec(EvType::Baro, before.baro, after.baro);
            if (e.type == EvType::GnssPos) rec(EvType::GnssPos, before.gnssAlt, after.gnssAlt);
            if (e.type == EvType::GnssVel) rec(EvType::GnssVel, before.gnssVel, after.gnssVel);
        }
        kin_.advance(c.now);
        lastAccel_ = att_.linearAccel.vertical_mps2;
    }
    NavOut out() const override
    {
        auto& k = const_cast<pg::kin::KinematicVerticalEstimator<3>&>(kin_);
        const pg::kin::KinEstimate<3>& e = k.estimate();
        NavOut o;
        o.init = e.initialized;
        o.t = e.timestampMs;
        o.hBf = e.h;
        o.hNative = e.h;
        if (e.gnssReferenceKnown) o.hMsl = e.h + e.gnssReferenceOffset_m;
        o.vz = e.v;
        o.az = lastAccel_ - e.b;
        o.sh = e.sigmaH;
        o.sv = e.sigmaV;
        o.hValid = e.initialized && e.sigmaH <= 15.0f;
        o.vValid = e.initialized && e.sigmaV <= 2.0f;
        o.P2[0][0] = e.P.a[0][0];
        o.P2[0][1] = e.P.a[0][1];
        o.P2[1][0] = e.P.a[1][0];
        o.P2[1][1] = e.P.a[1][1];
        ProdInstance::madgwickInto(att_, o);
        o.baVert = e.b;
        o.numericalFaults = e.numericalFaults;
        o.navState = o.hValid && o.vValid ? 0 : 2;
        return o;
    }

private:
    mutable pg::kin::KinematicVerticalEstimator<3> kin_;
    bool acq_;
    pg::AttitudeEstimate att_{};
    float lastAccel_ = 0.0f;
};

// ---------------------------------------------------------------------------- C: LKF
class LkfInstance : public Instance {
public:
    using F = BiasAwareVerticalLkf<float>;
    using FE = FusionFrontEnd<F>;
    LkfInstance(const LkfConfig& c, LatePolicy p) : fe_(F(c), FE::Config{p, 300u, 50u}) {}
    void frame(const FrameCtx& c) override
    {
        att_ = *c.att;
        for (const Item& it : c.items) {
            if (it.e.type == EvType::Imu || it.e.type == EvType::Mag) continue;
            const ApplyResult r = fe_.process(it.e);
            record(it.e.type, r);
            if (it.e.type == EvType::VertAccel && it.e.valid) lastAccel_ = it.e.v[0];
        }
        fe_.advance(c.now);
    }
    NavOut out() const override
    {
        const F& f = fe_.filter();
        NavOut o;
        o.init = f.initialized();
        o.t = f.timeMs();
        if (!o.init) return o;
        const auto& x = f.state();
        const auto& P = f.covariance();
        o.hBf = f.altitudeBaroFrame();
        o.hNative = x.v[F::kH];
        o.nativeMsl = f.aligned();
        if (f.aligned()) o.hMsl = x.v[F::kH];
        o.vz = x.v[F::kV];
        o.az = lastAccel_ - x.v[F::kBa];
        o.sh = std::sqrt(P.a[0][0]);
        o.sv = std::sqrt(P.a[1][1]);
        o.hValid = o.sh <= 15.0;
        o.vValid = o.sv <= 2.0;
        o.P2[0][0] = P.a[0][0];
        o.P2[0][1] = P.a[0][1];
        o.P2[1][0] = P.a[1][0];
        o.P2[1][1] = P.a[1][1];
        ProdInstance::madgwickInto(att_, o);
        o.baVert = x.v[F::kBa];
        if (f.aligned()) {
            o.bp = x.v[F::kBp];
            o.hRef = f.hRef();
        }
        o.numericalFaults = f.numericalFaults();
        o.navState = o.hValid && o.vValid ? 0 : 2;
        return o;
    }
    double fullNees(const m10sim::TruthSample& tr, double baroRefAlt) const override
    {
        const F& f = fe_.filter();
        if (!f.initialized() || !f.aligned()) return NAN;
        const auto& x = f.state();
        const double baTrue = trueVerticalBias(tr);
        const double bpTrue = tr.baroSlowBias + f.hRef() - baroRefAlt;
        double e[4] = {tr.p.z - x.v[0], tr.v.z - x.v[1], baTrue - x.v[2], bpTrue - x.v[3]};
        return nees<4>(e, f.covariance());
    }
    int fullDim() const override { return 4; }
    const FE& frontEnd() const { return fe_; }
    static double trueVerticalBias(const m10sim::TruthSample& tr)
    {
        const auto R = qtoR(tr.q);
        return R.a[2][0] * tr.accelBias.x + R.a[2][1] * tr.accelBias.y + R.a[2][2] * tr.accelBias.z;
    }
    template <size_t N, class M>
    static double nees(const double (&e)[N], const M& P)
    {
        // Cholesky solve in double; dimensions with zero variance are skipped (inactive states)
        double A[N][N];
        size_t idx[N];
        size_t n = 0;
        for (size_t i = 0; i < N; ++i)
            if (P.a[i][i] > 0) idx[n++] = i;
        for (size_t i = 0; i < n; ++i)
            for (size_t j = 0; j < n; ++j) A[i][j] = P.a[idx[i]][idx[j]];
        double L[N][N] = {};
        for (size_t j = 0; j < n; ++j) {
            double d = A[j][j];
            for (size_t k = 0; k < j; ++k) d -= L[j][k] * L[j][k];
            if (!(d > 0)) return NAN;
            L[j][j] = std::sqrt(d);
            for (size_t i = j + 1; i < n; ++i) {
                double s = A[i][j];
                for (size_t k = 0; k < j; ++k) s -= L[i][k] * L[j][k];
                L[i][j] = s / L[j][j];
            }
        }
        double y[N];
        double r = 0;
        for (size_t i = 0; i < n; ++i) {
            double s = e[idx[i]];
            for (size_t k = 0; k < i; ++k) s -= L[i][k] * y[k];
            y[i] = s / L[i][i];
            r += y[i] * y[i];
        }
        return r;
    }

private:
    FE fe_;
    pg::AttitudeEstimate att_{};
    float lastAccel_ = 0.0f;
};

// ---------------------------------------------------------------------------- D / E: ESKF
template <bool kBp>
class EskfInstance : public Instance {
public:
    using F = ErrorStateKf<float, kBp>;
    using FE = FusionFrontEnd<F, 192, 8>;
    EskfInstance(const EskfConfig& c, LatePolicy p) : fe_(F(c), typename FE::Config{p, 300u, 50u}) {}
    void frame(const FrameCtx& c) override
    {
        for (const Item& it : c.items) {
            if (it.e.type == EvType::VertAccel) continue;
            const ApplyResult r = fe_.process(it.e);
            if (it.e.type != EvType::Imu) record(it.e.type, r);
            if (it.e.type == EvType::Imu && it.e.valid && !it.e.saturated) {
                lastF_ = V3<double>{it.e.w[0], it.e.w[1], it.e.w[2]};
                lastFt_ = it.e.tAcq;
                haveF_ = true;
            }
        }
        fe_.advance(c.now);
    }
    NavOut out() const override
    {
        const F& f = fe_.filter();
        NavOut o;
        o.init = f.initialized();
        o.t = f.timeMs();
        if (!o.init) return o;
        const auto& P = f.covariance();
        o.hBf = f.altitudeBaroFrame();
        o.hNative = f.position().z;
        o.nativeMsl = f.aligned();
        if (f.aligned()) o.hMsl = f.position().z;
        o.vz = f.velocity().z;
        o.sh = std::sqrt(P.a[2][2]);
        o.sv = std::sqrt(P.a[5][5]);
        o.hValid = o.sh <= 15.0;
        o.vValid = o.sv <= 2.0;
        o.P2[0][0] = P.a[2][2];
        o.P2[0][1] = P.a[2][5];
        o.P2[1][0] = P.a[5][2];
        o.P2[1][1] = P.a[5][5];
        const auto& q = f.quaternion();
        o.q = QuatT<double>{q.w, q.x, q.y, q.z};
        o.attValid = f.sigmaTiltWorld() <= 0.17f;
        o.attIsMagnetic = false;
        const auto ba = f.accelBias();
        const auto bg = f.gyroBias();
        o.baBody = V3<double>{ba.x, ba.y, ba.z};
        o.bgBody = V3<double>{bg.x, bg.y, bg.z};
        const auto R = qtoR(o.q);
        o.baVert = R.a[2][0] * ba.x + R.a[2][1] * ba.y + R.a[2][2] * ba.z;
        if (haveF_) {
            const V3<double> fc{lastF_.x - ba.x, lastF_.y - ba.y, lastF_.z - ba.z};
            o.vertAccelErrInput = R.a[2][0] * fc.x + R.a[2][1] * fc.y + R.a[2][2] * fc.z - kG;
            o.vertAccelT = lastFt_;
            o.az = o.vertAccelErrInput;
        }
        if (kBp && f.aligned()) o.bp = f.baroBias();
        if (f.aligned()) o.hRef = f.hRef();
        o.numericalFaults = f.numericalFaults();
        const uint32_t imuAge = f.imuAgeMs(f.timeMs());
        o.navState = !(o.hValid && o.vValid) ? 2 : (imuAge > 500u ? 1 : 0);
        return o;
    }
    std::vector<double> neesBlocks(const m10sim::TruthSample& tr) const override
    {
        const F& f = fe_.filter();
        if (!f.initialized() || !f.aligned()) return {};
        constexpr size_t N = F::N;
        double e[N] = {};
        errorVector(tr, 0.0, e);
        std::vector<double> out;
        for (size_t b = 0; b < 5; ++b) {
            double eb[3] = {e[3 * b], e[3 * b + 1], e[3 * b + 2]};
            MatT<double, 3, 3> Pb{};
            for (size_t i = 0; i < 3; ++i)
                for (size_t j = 0; j < 3; ++j) Pb.a[i][j] = f.covariance().a[3 * b + i][3 * b + j];
            out.push_back(LkfInstance::nees<3>(eb, Pb));
        }
        return out;
    }
    void errorVector(const m10sim::TruthSample& tr, double baroRefAlt, double* e) const
    {
        const F& f = fe_.filter();
        constexpr size_t N = F::N;
        const auto& p = f.position();
        const auto& v = f.velocity();
        e[0] = tr.p.x - p.x;
        e[1] = tr.p.y - p.y;
        e[2] = tr.p.z - p.z;
        e[3] = tr.v.x - v.x;
        e[4] = tr.v.y - v.y;
        e[5] = tr.v.z - v.z;
        const auto& q = f.quaternion();
        const V3<double> dth = qlog(qmul(qconj(QuatT<double>{q.w, q.x, q.y, q.z}), tr.q));
        e[6] = dth.x;
        e[7] = dth.y;
        e[8] = dth.z;
        const auto ba = f.accelBias();
        const auto bg = f.gyroBias();
        e[9] = tr.accelBias.x - ba.x;
        e[10] = tr.accelBias.y - ba.y;
        e[11] = tr.accelBias.z - ba.z;
        e[12] = tr.gyroBias.x - bg.x;
        e[13] = tr.gyroBias.y - bg.y;
        e[14] = tr.gyroBias.z - bg.z;
        if (kBp) e[N - 1] = tr.baroSlowBias + f.hRef() - baroRefAlt - f.baroBias();
    }
    double fullNees(const m10sim::TruthSample& tr, double baroRefAlt) const override
    {
        const F& f = fe_.filter();
        if (!f.initialized() || !f.aligned()) return NAN;
        constexpr size_t N = F::N;
        double e[N] = {};
        errorVector(tr, baroRefAlt, e);
        return LkfInstance::nees<N>(e, f.covariance());
    }
    int fullDim() const override { return static_cast<int>(F::N); }
    const FE& frontEnd() const { return fe_; }

private:
    FE fe_;
    V3<double> lastF_{0, 0, 0};
    uint32_t lastFt_ = 0;
    bool haveF_ = false;
};

inline std::unique_ptr<Instance> make(const Candidate& c)
{
    std::unique_ptr<Instance> p;
    switch (c.kind) {
        case Kind::ProdUkf: p.reset(new ProdInstance()); break;
        case Kind::Kin3: p.reset(new KinInstance(c.kin, c.kinAcqTag)); break;
        case Kind::Lkf: p.reset(new LkfInstance(c.lkf, c.policy)); break;
        case Kind::Eskf15: p.reset(new EskfInstance<false>(c.eskf, c.policy)); break;
        case Kind::Eskf16: p.reset(new EskfInstance<true>(c.eskf, c.policy)); break;
    }
    p->name = c.name;
    return p;
}

// ============================================================================ frame builder (single-sensor mode)
/**
 * "Equivalent preprocessing" for the controlled single-IMU comparison: keeps the
 * newest delivered sample of each source (older or duplicate deliveries are
 * dropped exactly like the production validator's sequence / timestamp checks),
 * and fills a ProcessedSensorFrame with the same field semantics the production
 * pipeline uses (GNSS stamped at DELIVERY = parse time).
 */
class FrameBuilder {
public:
    explicit FrameBuilder(const m10sim::RunData& d) : d_(d) {}

    /// Delivers everything up to @p now and returns the frame and its new items.
    bool next(uint32_t now, pg::ProcessedSensorFrame& f, std::vector<Item>& items)
    {
        items.clear();
        while (ei_ < d_.events.size() && pg::timebase::diffMs(d_.events[ei_].tDel, now) <= 0) {
            const FusionEvent& e = d_.events[ei_++];
            const size_t s = static_cast<size_t>(e.type);
            if (have_[s] && (e.seq == last_[s].seq || pg::timebase::diffMs(e.tAcq, last_[s].tAcq) <= 0)) {
                ++dropped_;
                continue;
            }
            last_[s] = e;
            have_[s] = true;
            items.push_back(Item{e});
        }
        while (li_ < d_.lidar.size() && pg::timebase::diffMs(d_.lidar[li_].tDel, now) <= 0) {
            const m10sim::LidarEvent& l = d_.lidar[li_++];
            if (l.valid) {
                lidar_ = l;
                haveLidar_ = true;
            } else {
                lidarReject_ = l.tAcq;
                haveLidarReject_ = true;
            }
        }
        // keep only the newest IMU item of the frame (the frame carries one IMU output)
        int lastImu = -1;
        for (size_t i = 0; i < items.size(); ++i)
            if (items[i].e.type == EvType::Imu) lastImu = static_cast<int>(i);
        std::vector<Item> keep;
        for (size_t i = 0; i < items.size(); ++i)
            if (items[i].e.type != EvType::Imu || static_cast<int>(i) == lastImu) keep.push_back(items[i]);
        items.swap(keep);
        build(now, f);
        return true;
    }
    uint32_t dropped() const { return dropped_; }
    const FusionEvent* latest(EvType t) const { return have_[static_cast<size_t>(t)] ? &last_[static_cast<size_t>(t)] : nullptr; }

private:
    void build(uint32_t now, pg::ProcessedSensorFrame& f)
    {
        f = pg::ProcessedSensorFrame{};
        f.sequence = ++seq_;
        f.timestampMs = now;
        f.qualityFlags = pg::quality::AccelNotCalibrated;
        const FusionEvent* imu = latest(EvType::Imu);
        if (imu != nullptr) {
            const bool ok = imu->valid && !imu->saturated;
            f.angularRate_radps.value = pg::Vec3f{imu->v[0], imu->v[1], imu->v[2]};
            f.specificForce_mps2.value = pg::Vec3f{imu->w[0], imu->w[1], imu->w[2]};
            for (pg::VectorEstimate* v : {&f.angularRate_radps, &f.specificForce_mps2}) {
                v->timestampMs = imu->tAcq;
                v->ageMs = now - imu->tAcq;
                v->status = ok ? pg::RedundancyStatus::Healthy : pg::RedundancyStatus::Unavailable;
                v->contributingMask = ok ? 1u : 0u;
                v->candidateMask = v->contributingMask;
                v->valid = ok && v->ageMs <= 30u;
            }
        }
        const FusionEvent* b = latest(EvType::Baro);
        if (b != nullptr) {
            const uint32_t age = now - b->tAcq;
            f.baroAltitude_m.value = b->v[0];
            f.baroAltitude_m.timestampMs = b->tAcq;
            f.baroAltitude_m.ageMs = age;
            f.baroAltitude_m.valid = b->valid && age <= 100u;
            f.baroAltitude_m.status = f.baroAltitude_m.valid ? pg::RedundancyStatus::Healthy : pg::RedundancyStatus::Unavailable;
            f.baroAltitude_m.contributingMask = f.baroAltitude_m.valid ? 1u : 0u;
            f.baro[0].timestampMs = b->tAcq;
            f.baro[0].referencePressure_pa = 101325.0f;
            f.baro[0].present = true;
            f.baro[0].fresh = f.baroAltitude_m.valid;
            f.baro[0].altitudeValid = f.baroAltitude_m.valid;
            f.baro[0].relativeAltitude_m = b->v[0];
        }
        f.baro[1].referencePressure_pa = 101325.0f;
        const FusionEvent* m = latest(EvType::Mag);
        if (m != nullptr) {
            f.mag.fieldBody_uT = pg::Vec3f{m->v[0], m->v[1], m->v[2]};
            f.mag.timestampMs = m->tAcq;
            f.mag.ageMs = now - m->tAcq;
            f.mag.valid = f.mag.ageMs <= 100u;
            f.mag.ironCalibrated = true;
        }
        const FusionEvent* gp = latest(EvType::GnssPos);
        const FusionEvent* gv = latest(EvType::GnssVel);
        if (gp != nullptr && gv != nullptr && gp->seq == gv->seq) {
            pg::GnssInfo& g = f.gnss;
            g.timestampMs = gp->tDel;   // production: stamped when parsed
            g.ageMs = now - gp->tDel;
            g.timeOfWeek_ms = 100000u + gp->seq * 200u;
            g.heightMsl_m = gp->v[2];
            g.velocityNorth_mps = gv->v[1];
            g.velocityEast_mps = gv->v[0];
            g.verticalVelocity_mps = gv->v[2];
            g.horizontalAccuracy_m = gp->w[0];
            g.verticalAccuracy_m = gp->w[2];
            g.speedAccuracy_mps = gv->w[0];
            g.numSatellites = 12u;
            g.fixType = pg::GnssFixType::Fix3D;
            g.valid = g.ageMs <= 1000u;
        }
        if (haveLidar_) {
            f.lidar.distance_m = lidar_.range;
            f.lidar.signalStrength = lidar_.strength;
            f.lidar.timestampMs = lidar_.tAcq;
            f.lidar.ageMs = now - lidar_.tAcq;
            f.lidar.valid = f.lidar.ageMs <= 100u;
        }
        if (haveLidarReject_) {
            f.lidar.lastRejectReasons = pg::reject::LidarOutOfRange;
            f.lidar.lastRejectTimestampMs = lidarReject_;
        }
    }

    const m10sim::RunData& d_;
    size_t ei_ = 0, li_ = 0;
    FusionEvent last_[kEvTypes]{};
    bool have_[kEvTypes]{};
    m10sim::LidarEvent lidar_{};
    bool haveLidar_ = false, haveLidarReject_ = false;
    uint32_t lidarReject_ = 0;
    uint32_t seq_ = 0, dropped_ = 0;
};

// ---------------------------------------------------------------------------- redundant-sensor source
/**
 * Redundant-sensor path: 3 IMUs + 2 barometers generated by sim::SensorSimulator from the M10 truth
 * (each with its own bias / offset / noise / fault), processed by the PRODUCTION PreprocessingPipeline
 * (validation, start-up calibration, axis alignment, RedundancyVoter). The voted IMU and barometer
 * outputs replace the single-sensor IMU / barometer events; GNSS, magnetometer and LiDAR are unchanged.
 */
class RedundantSource {
public:
    RedundantSource(const m10sim::RunData& d, const m10sim::Scenario& sc, uint64_t seed)
        : d_(d), sc_(sc), sim_(seed * 7919u + 17u)
    {
        gsim::Rng r(seed * 31u + 5u);
        for (int i = 0; i < 3; ++i) {
            sim::ImuModel& m = sim_.imu[i];
            m.periodMs = 10u;
            m.phaseMs = 0u;
            m.gyroBias = pg::Vec3f{g(r, 0.003), g(r, 0.003), g(r, 0.003)};   // removed by start-up calibration
            m.accelOffset = pg::Vec3f{g(r, 0.08), g(r, 0.08), g(r, 0.08)};
            m.gyroNoise = 0.002f;
            m.accelNoise = 0.02f;   // the production stationary check needs |a| std <= 0.05 m/s^2
        }
        for (int j = 0; j < 2; ++j) {
            sim_.baro[j].periodMs = 20u;
            sim_.baro[j].phaseMs = j == 0 ? 0u : 10u;
            sim_.baro[j].offsetPa = r.gauss() * 20.0;
            sim_.baro[j].noisePa = 2.0;
        }
        sim_.mag.present = false;
        sim_.lidar.present = false;
        sim_.angularRate = [this](uint32_t t) {
            const auto& tr = truth(t);
            return pg::Vec3f{static_cast<float>(tr.w.x), static_cast<float>(tr.w.y), static_cast<float>(tr.w.z)};
        };
        sim_.specificForce = [this](uint32_t t) {
            const auto& tr = truth(t);
            const V3<double> f = mulT(qtoR(tr.q), V3<double>{tr.a.x, tr.a.y, tr.a.z + m10sim::kG});
            return pg::Vec3f{static_cast<float>(f.x), static_cast<float>(f.y), static_cast<float>(f.z)};
        };
        sim_.altitude = [this](uint32_t t) {
            const auto& tr = truth(t);
            return tr.p.z + tr.baroSlowBias;
        };
    }

    /// Advances the sensors to @p now (1 ms steps) and builds the production frame.
    const pg::PreprocessingPipeline& pipeline() const { return pipe_; }
    void step(uint32_t now, pg::ProcessedSensorFrame& pf)
    {
        if (!started_) {
            pipe_.start(now);
            last_ = now - 1u;
            started_ = true;
        }
        const double ts = static_cast<double>(static_cast<uint32_t>(now - d_.clockOffsetMs)) * 1e-3;
        applyFault(ts);
        while (pg::timebase::diffMs(now, last_) > 0) {
            ++last_;
            for (const pg::SensorMessage& m : sim_.step(last_)) pipe_.ingest(m, last_);
        }
        pipe_.buildFrame(now, pf);
    }

private:
    static float g(gsim::Rng& r, double s) { return static_cast<float>(r.gauss() * s); }
    const m10sim::TruthSample& truth(uint32_t t) const
    {
        const int32_t rel = pg::timebase::diffMs(t, d_.clockOffsetMs);
        size_t i = rel < 0 ? 0u : static_cast<size_t>(rel) / 10u;
        if (i >= d_.truth.size()) i = d_.truth.size() - 1;
        return d_.truth[i];
    }
    void applyFault(double ts)
    {
        const bool on = ts >= sc_.redundantFaultTime;
        switch (sc_.redundantFault) {
            case 1: sim_.imu[1].accelFaultBias = on ? pg::Vec3f{3.0f, 0.0f, 3.0f} : pg::Vec3f{0, 0, 0}; break;
            case 2: sim_.imu[2].gyroFaultBias = on ? pg::Vec3f{0.0f, 0.05f, 0.05f} : pg::Vec3f{0, 0, 0}; break;
            case 3: sim_.baro[0].faultPa = on ? 300.0 : 0.0; break;
            case 4: sim_.imu[0].nanOutput = on; break;
            default: break;
        }
    }

    const m10sim::RunData& d_;
    const m10sim::Scenario& sc_;
    sim::SensorSimulator sim_;
    pg::PreprocessingPipeline pipe_{};
    uint32_t last_ = 0u;
    bool started_ = false;
};

}  // namespace m10run


#endif  // PARAGUARDIAN_TESTS_SIM_M10_RUNNER_HPP
