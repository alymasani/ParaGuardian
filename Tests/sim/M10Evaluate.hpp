/**
 ******************************************************************************
 * @file    M10Evaluate.hpp
 * @brief   Milestone 10: drives one simulated run through every candidate,
 *          replays the production safety layer per candidate (and for an
 *          oracle fed with truth), and computes the per-run metrics.
 *
 * Truth is read only here, after each frame's estimates exist. All statistics
 * across runs (confidence intervals) are computed over SEEDS, never over the
 * temporally correlated samples inside a run.
 ******************************************************************************
 */
#ifndef PARAGUARDIAN_TESTS_SIM_M10_EVALUATE_HPP
#define PARAGUARDIAN_TESTS_SIM_M10_EVALUATE_HPP

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "sim/M10Runner.hpp"

namespace m10run {

struct Series {
    std::vector<float> v;
    void add(double x)
    {
        if (std::isfinite(x)) v.push_back(static_cast<float>(x));
    }
    size_t n() const { return v.size(); }
    double rmse() const
    {
        if (v.empty()) return NAN;
        double s = 0;
        for (float x : v) s += double(x) * x;
        return std::sqrt(s / v.size());
    }
    double mae() const
    {
        if (v.empty()) return NAN;
        double s = 0;
        for (float x : v) s += std::fabs(x);
        return s / v.size();
    }
    double mean() const
    {
        if (v.empty()) return NAN;
        double s = 0;
        for (float x : v) s += x;
        return s / v.size();
    }
    double pctAbs(double p) const
    {
        if (v.empty()) return NAN;
        std::vector<float> a(v.size());
        for (size_t i = 0; i < v.size(); ++i) a[i] = std::fabs(v[i]);
        const size_t k = std::min(a.size() - 1, static_cast<size_t>(std::floor(p * (a.size() - 1) + 0.5)));
        std::nth_element(a.begin(), a.begin() + static_cast<long>(k), a.end());
        return a[k];
    }
    double maxAbs() const
    {
        double m = NAN;
        for (float x : v)
            if (!(std::fabs(x) <= m)) m = std::fabs(x);
        return m;
    }
};

using Metrics = std::vector<std::pair<std::string, double>>;

struct WarningEpisode {
    int type;
    double t0, t1;
};

struct TraceRow {
    double t;
    std::vector<double> vals;
};

struct RunOptions {
    bool redundant = false;          ///< (reserved) redundant-sensor preprocessing path
    bool traces = false;             ///< record 10 Hz time series for plots
    double sampleHz = 20.0;          ///< metric sampling rate inside a run
    bool safety = true;
};

struct RunResult {
    std::vector<std::string> names;
    std::vector<Metrics> metrics;
    std::vector<std::string> traceHeader;
    std::vector<TraceRow> traces;
    double hostSeconds = 0;
    uint32_t framesDropped = 0;
    double madgwickUsPerFrame = 0.0;   ///< shared production attitude estimator (A, B, C use it)
};

// ---------------------------------------------------------------------------- helpers
inline const m10sim::TruthSample& truthAt(const m10sim::RunData& d, uint32_t tMcu)
{
    const int32_t relS = pg::timebase::diffMs(tMcu, d.clockOffsetMs);   // wrap-safe
    const uint32_t rel = relS < 0 ? 0u : static_cast<uint32_t>(relS);
    size_t i = static_cast<size_t>((rel + 5u) / 10u);
    if (i >= d.truth.size()) i = d.truth.size() - 1;
    return d.truth[i];
}

/// Linear interpolation of position / velocity / acceleration (attitude: nearest sample).
inline m10sim::TruthSample truthInterp(const m10sim::RunData& d, uint32_t tMcu)
{
    const int32_t relS = pg::timebase::diffMs(tMcu, d.clockOffsetMs);   // wrap-safe
    const uint32_t rel = relS < 0 ? 0u : static_cast<uint32_t>(relS);
    size_t i = rel / 10u;
    if (i + 1 >= d.truth.size()) return d.truth.back();
    const double a = (rel - i * 10u) / 10.0;
    m10sim::TruthSample s = a < 0.5 ? d.truth[i] : d.truth[i + 1];
    const m10sim::TruthSample &x = d.truth[i], &y = d.truth[i + 1];
    auto lerp = [a](const V3<double>& p, const V3<double>& q) {
        return V3<double>{p.x + a * (q.x - p.x), p.y + a * (q.y - p.y), p.z + a * (q.z - p.z)};
    };
    s.p = lerp(x.p, y.p);
    s.v = lerp(x.v, y.v);
    s.a = lerp(x.a, y.a);
    s.t = x.t + a * 0.01;
    return s;
}

inline QuatT<double> declinationCorrect(const QuatT<double>& q, double decl)
{
    // Madgwick yaw is MAGNETIC: true = Rz_enu(-decl) * magnetic (yaw clockwise by decl)
    const QuatT<double> r{std::cos(-decl / 2), 0, 0, std::sin(-decl / 2)};
    return qmul(r, q);
}

inline pg::AttitudeEstimate attitudeFromQuat(const QuatT<double>& q, bool valid, uint32_t t, const V3<double>& linAcc)
{
    pg::AttitudeEstimate a{};
    a.q = pg::Quaternion{static_cast<float>(q.w), static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z)};
    a.orientationValid = valid;
    a.state = valid ? pg::AttitudeState::Tracking9Axis : pg::AttitudeState::Invalid;
    a.timestampMs = t;
    a.linearAccel.enu_mps2 = pg::Vec3f{static_cast<float>(linAcc.x), static_cast<float>(linAcc.y), static_cast<float>(linAcc.z)};
    a.linearAccel.vertical_mps2 = static_cast<float>(linAcc.z);
    a.linearAccel.valid = valid;
    a.linearAccel.reliable = valid;
    a.linearAccel.timestampMs = t;
    return a;
}

struct SafetyTrack {
    pg::SafetyMonitor mon{pg::SafetyConfig{}};
    bool active[pg::kLandingWarningCount] = {};
    double since[pg::kLandingWarningCount] = {};
    std::vector<WarningEpisode> episodes;
    uint32_t clearanceInvalidNearGround = 0, clearanceSamplesNearGround = 0;
    void step(const pg::SafetyInput& in, double t, double truthClearance)
    {
        const pg::SafetySnapshot& s = mon.update(in);
        for (uint8_t w = 0; w < pg::kLandingWarningCount; ++w) {
            const bool a = s.warnings[w].active;
            if (a && !active[w]) since[w] = t;
            if (!a && active[w]) episodes.push_back(WarningEpisode{w, since[w], t});
            active[w] = a;
        }
        if (truthClearance < 35.0 && truthClearance > 0.5) {
            ++clearanceSamplesNearGround;
            if (!s.clearanceValid) ++clearanceInvalidNearGround;
        }
    }
    void close(double t)
    {
        for (uint8_t w = 0; w < pg::kLandingWarningCount; ++w)
            if (active[w]) episodes.push_back(WarningEpisode{w, since[w], t});
    }
};

inline double lag1(const std::vector<float>& x)
{
    if (x.size() < 10) return NAN;
    double m = 0;
    for (float v : x) m += v;
    m /= x.size();
    double c0 = 0, c1 = 0;
    for (size_t i = 0; i < x.size(); ++i) {
        c0 += (x[i] - m) * (x[i] - m);
        if (i + 1 < x.size()) c1 += (x[i] - m) * (x[i + 1] - m);
    }
    return c0 > 0 ? c1 / c0 : NAN;
}

// ---------------------------------------------------------------------------- the run
inline RunResult runOne(const m10sim::Scenario& sc, uint64_t seed, const std::vector<Candidate>& cands,
                        const RunOptions& opt = RunOptions{})
{
    const auto clk0 = std::chrono::steady_clock::now();
    m10sim::Simulator sim(sc, seed);
    const m10sim::RunData d = sim.run();
    RunResult res;
    std::vector<std::unique_ptr<Instance>> inst;
    for (const Candidate& c : cands) {
        Candidate cc = c;
        cc.eskf.magDeclinationRad = static_cast<float>(d.magRefDeclinationRad);
        cc.eskf.magInclinationRad = static_cast<float>(m10sim::deg(sc.mag.inclinationDeg));
        cc.eskf.magFieldUt = static_cast<float>(sc.mag.fieldUt);
        inst.push_back(make(cc));
        res.names.push_back(c.name);
    }
    const size_t nC = inst.size();
    pg::AttitudeEstimator att{pg::AttitudeConfig{}};
    FrameBuilder fb(d);
    std::unique_ptr<RedundantSource> red;
    if (sc.redundantFault >= 0) red.reset(new RedundantSource(d, sc, seed));
    uint32_t redImuT = 0, redBaroT = 0, redSeq = 0;
    bool redImuHave = false, redBaroHave = false;
    std::vector<SafetyTrack> safety(nC + 1);   // last = oracle
    // per-candidate accumulators
    struct Acc {
        Series ehN, ehMsl, eh, ev, eRoll, ePitch, eYaw, eRot, eAcc, eBa, eBp, eBaBody, eBgBody, nees2, neesF, eRollTurn, eVTurn;
        size_t samples = 0, avail = 0, degraded = 0, unavailable = 0, covH = 0, covV = 0, covN = 0, attValidN = 0;
        std::vector<std::pair<double, double>> hv;   ///< (t, h err) for recovery analysis
        std::vector<std::pair<double, double>> vv;
        std::vector<std::pair<double, double>> hest;
        uint32_t faults = 0;
        std::vector<Series> segV, segRoll;   ///< per bank segment
        std::vector<double> tN;              ///< times of ehN samples
        Series nb[5];                        ///< ESKF NEES blocks
    };
    std::vector<Acc> acc(nC);
    std::vector<double> frameNs(nC, 0.0);
    double framesRun = 0.0, madgNs = 0.0;
    for (auto& a : acc) {
        a.segV.resize(sc.bankSegments.size());
        a.segRoll.resize(sc.bankSegments.size());
    }
    const double tEval = sc.groundOnly ? 10.0 : sc.flightStart() + sc.evalSettle;
    const double T = d.truth.back().t;
    const uint32_t step = 10u;
    const int sampleEvery = std::max(1, static_cast<int>(std::lround(100.0 / opt.sampleHz)));
    pg::ProcessedSensorFrame f{};
    FrameCtx ctx;
    ctx.magDeclRad = d.magRefDeclinationRad;
    uint32_t lastLinT = 0;
    bool haveLin = false;
    uint32_t navSeq = 0;
    if (opt.traces) {
        res.traceHeader = {"h_true", "vz_true", "roll_true", "pitch_true", "clear_true", "az_true", "bank_wing"};
        for (const auto& c : cands) {
            for (const char* s : {"h", "vz", "sh", "sv", "roll", "pitch", "az", "ba", "bp", "bp_true", "nis_baro"})
                res.traceHeader.push_back(c.name + "_" + s);
        }
    }
    int frameNo = 0;
    for (double ts = 0.01; ts <= T + 1e-9; ts += step * 1e-3, ++frameNo) {
        const uint32_t now = d.clockOffsetMs + static_cast<uint32_t>(std::lround(ts * 1000.0));
        std::vector<Item> items;
        fb.next(now, f, items);
        if (red) {   // IMU + barometer through the production preprocessing / voter
            pg::ProcessedSensorFrame pf{};
            red->step(now, pf);
            items.erase(std::remove_if(items.begin(), items.end(),
                                       [](const Item& x) { return x.e.type == EvType::Imu || x.e.type == EvType::Baro; }),
                        items.end());
            f.specificForce_mps2 = pf.specificForce_mps2;
            f.angularRate_radps = pf.angularRate_radps;
            f.gyroDtMs = pf.gyroDtMs;
            f.gyroDtValid = pf.gyroDtValid;
            f.baroAltitude_m = pf.baroAltitude_m;
            for (size_t k = 0; k < pg::kImuCount; ++k) f.imu[k] = pf.imu[k];
            for (size_t k = 0; k < pg::kBaroCount; ++k) f.baro[k] = pf.baro[k];
            f.calibrationState = pf.calibrationState;
            f.qualityFlags = pf.qualityFlags;
            const auto& ar = pf.angularRate_radps;
            const auto& sf = pf.specificForce_mps2;
            if (ar.timestampMs != 0u && (!redImuHave || ar.timestampMs != redImuT)) {
                FusionEvent e{};
                e.type = EvType::Imu;
                e.valid = ar.valid && sf.valid;
                e.tAcq = ar.timestampMs;
                e.tDel = now;
                e.seq = ++redSeq;
                e.v[0] = ar.value.x;
                e.v[1] = ar.value.y;
                e.v[2] = ar.value.z;
                e.w[0] = sf.value.x;
                e.w[1] = sf.value.y;
                e.w[2] = sf.value.z;
                items.insert(items.begin(), Item{e});
                redImuT = ar.timestampMs;
                redImuHave = true;
            }
            const auto& ba = pf.baroAltitude_m;
            if (ba.valid && (!redBaroHave || ba.timestampMs != redBaroT)) {
                FusionEvent e{};
                e.type = EvType::Baro;
                e.valid = true;
                e.tAcq = ba.timestampMs;
                e.tDel = now;
                e.seq = ++redSeq;
                e.v[0] = ba.value;
                items.push_back(Item{e});
                redBaroT = ba.timestampMs;
                redBaroHave = true;
            }
        }
        {
            const auto a0 = std::chrono::steady_clock::now();
            att.update(pg::attitudeInputFromFrame(f));
            madgNs += static_cast<double>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - a0).count());
        }
        const pg::AttitudeEstimate& ae = att.latest();
        if (ae.linearAccel.timestampMs != lastLinT || !haveLin) {
            if (ae.linearAccel.valid || haveLin) {
                FusionEvent va{};
                va.type = EvType::VertAccel;
                va.valid = ae.orientationValid && ae.linearAccel.valid;
                va.tAcq = ae.linearAccel.timestampMs;
                va.tDel = now;
                va.seq = ++navSeq;
                va.v[0] = ae.linearAccel.vertical_mps2;
                // insert right after the IMU item (same physical sample)
                auto it = std::find_if(items.begin(), items.end(), [](const Item& x) { return x.e.type == EvType::Imu; });
                items.insert(it == items.end() ? items.begin() : it + 1, Item{va});
                lastLinT = ae.linearAccel.timestampMs;
                haveLin = true;
            }
        }
        ctx.f = &f;
        ctx.att = &ae;
        ctx.items = items;
        ctx.now = now;
        for (size_t i = 0; i < nC; ++i) {   // host cost of each candidate's frame (all its events)
            const auto c0 = std::chrono::steady_clock::now();
            inst[i]->frame(ctx);
            frameNs[i] += static_cast<double>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - c0).count());
        }
        ++framesRun;

        // ---------------- safety replay (production layer) ----------------
        const m10sim::TruthSample& trNow = truthAt(d, now);
        if (opt.safety) {
            for (size_t i = 0; i < nC; ++i) {
                const NavOut o = inst[i]->out();
                pg::NavigationEstimate ne;
                if (cands[i].kind == Kind::ProdUkf) ne = static_cast<ProdInstance*>(inst[i].get())->estimate();
                else ne = inst[i]->navEstimate(now, static_cast<uint32_t>(frameNo));
                pg::AttitudeEstimate aa = ae;
                if (cands[i].kind == Kind::Eskf15 || cands[i].kind == Kind::Eskf16) {
                    const auto R = qtoR(o.q);
                    (void)R;
                    aa = attitudeFromQuat(o.q, o.attValid, now, V3<double>{0, 0, std::isfinite(o.az) ? o.az : 0});
                }
                safety[i].step(pg::safetyInputFrom(f, aa, ne), ts, trNow.clearance);
            }
            // oracle: truth navigation and attitude through the same production layer
            pg::NavigationEstimate on{};
            on.sequence = static_cast<uint32_t>(frameNo);
            on.timestampMs = now;
            on.computedAtMs = now;
            on.state = pg::NavState::Tracking;
            on.estimator = pg::NavEstimatorId::VerticalUkf;
            on.altitude_m = static_cast<float>(trNow.p.z - d.baroRefAlt);
            on.verticalVelocity_mps = static_cast<float>(trNow.v.z);
            on.verticalAccel_mps2 = static_cast<float>(trNow.a.z);
            on.altitudeSigma_m = 0.3f;
            on.velocitySigma_mps = 0.1f;
            on.altitudeValid = on.velocityValid = on.accelerationValid = true;
            const pg::AttitudeEstimate oa = attitudeFromQuat(trNow.q, true, now, trNow.a);
            safety[nC].step(pg::safetyInputFrom(f, oa, on), ts, trNow.clearance);
        }

        // ---------------- metrics (sampled) ----------------
        if (frameNo % sampleEvery != 0 || ts < tEval) continue;
        const bool turning = std::fabs(trNow.bank) > m10sim::deg(15);
        for (size_t i = 0; i < nC; ++i) {
            Acc& A = acc[i];
            const NavOut o = inst[i]->out();
            ++A.samples;
            A.faults = o.numericalFaults;
            if (!o.init || !(o.hValid && o.vValid)) {
                ++A.unavailable;
                continue;
            }
            if (o.navState == 1) ++A.degraded;
            ++A.avail;
            const m10sim::TruthSample tr = truthInterp(d, o.t);
            // native-datum (absolute) altitude error: matches the estimator's own covariance
            const double eh = o.hNative - (o.nativeMsl ? tr.p.z : tr.p.z - d.baroRefAlt);
            const double ev = o.vz - tr.v.z;
            A.ehN.add(eh);
            A.tN.push_back(ts);
            if (std::isfinite(o.hMsl)) A.ehMsl.add(o.hMsl - tr.p.z);
            A.ev.add(ev);
            A.vv.emplace_back(ts, ev);
            A.hest.emplace_back(ts, eh);
            {
                const auto nbv = inst[i]->neesBlocks(tr);
                for (size_t q = 0; q < nbv.size() && q < 5; ++q) A.nb[q].add(nbv[q]);
            }
            if (std::fabs(eh) <= 2 * o.sh) ++A.covH;
            if (std::fabs(ev) <= 2 * o.sv) ++A.covV;
            ++A.covN;
            // [h, vz] NEES (2 dof)
            const double a = o.P2[0][0], b = o.P2[0][1], c = o.P2[1][1];
            const double det = a * c - b * b;
            if (det > 0) A.nees2.add((c * eh * eh - 2 * b * eh * ev + a * ev * ev) / det);
            A.neesF.add(inst[i]->fullNees(tr, d.baroRefAlt));
            if (turning) A.eVTurn.add(ev);
            // attitude: error scored whenever a finite quaternion is published; the validity flag is
            // reported separately (att_valid_frac) so an estimator that flags itself invalid is not rewarded
            if (o.attValid) ++A.attValidN;
            for (size_t s = 0; s < sc.bankSegments.size(); ++s)
                if (ts >= sc.bankSegments[s].first && ts < sc.bankSegments[s].second) A.segV[s].add(ev);
            if (std::isfinite(o.q.w)) {
                const m10sim::TruthSample& ta = truthAt(d, now);
                QuatT<double> qe = o.attIsMagnetic ? declinationCorrect(o.q, d.magRefDeclinationRad) : o.q;
                const V3<double> ee = eulerNedZyx(qe), et = eulerNedZyx(ta.q);
                A.eRoll.add(wrapPi(ee.x - et.x));
                A.ePitch.add(wrapPi(ee.y - et.y));
                A.eYaw.add(wrapPi(ee.z - et.z));
                A.eRot.add(qangle(qe, ta.q));
                if (turning) A.eRollTurn.add(wrapPi(ee.x - et.x));
                for (size_t s = 0; s < sc.bankSegments.size(); ++s)
                    if (ts >= sc.bankSegments[s].first && ts < sc.bankSegments[s].second)
                        A.segRoll[s].add(wrapPi(ee.x - et.x));
            }
            if (std::isfinite(o.vertAccelErrInput) && o.vertAccelT != 0) {
                const m10sim::TruthSample tac = truthInterp(d, o.vertAccelT);
                A.eAcc.add(o.vertAccelErrInput - tac.a.z);
            }
            if (std::isfinite(o.baVert)) A.eBa.add(o.baVert - LkfInstance::trueVerticalBias(tr));
            if (std::isfinite(o.bp) && std::isfinite(o.hRef)) A.eBp.add(o.bp - (tr.baroSlowBias + o.hRef - d.baroRefAlt));
            if (std::isfinite(o.baBody.x)) {
                A.eBaBody.add(norm(sub(o.baBody, tr.accelBias)));
                A.eBgBody.add(norm(sub(o.bgBody, tr.gyroBias)));
            }
        }
        if (opt.traces && frameNo % 10 == 0) {
            TraceRow r;
            r.t = ts;
            r.vals = {trNow.p.z - d.baroRefAlt, trNow.v.z, trNow.euler.x, trNow.euler.y, trNow.clearance, trNow.a.z, trNow.bank};
            for (size_t i = 0; i < nC; ++i) {
                const NavOut o = inst[i]->out();
                QuatT<double> qe = o.attIsMagnetic ? declinationCorrect(o.q, d.magRefDeclinationRad) : o.q;
                const V3<double> ee = eulerNedZyx(qe);
                const auto& st = inst[i]->stats[static_cast<int>(EvType::Baro)];
                r.vals.insert(r.vals.end(), {o.hBf, o.vz, o.sh, o.sv, ee.x, ee.y,
                                             o.vertAccelErrInput, o.baVert, o.bp,
                                             std::isfinite(o.hRef) ? trNow.baroSlowBias + o.hRef - d.baroRefAlt : NAN,
                                             st.nis.empty() ? NAN : st.nis.back()});
            }
            res.traces.push_back(r);
        }
    }
    for (auto& s : safety) s.close(T);

    // ---------------- per-run metrics ----------------
    auto outageWindows = [&]() {
        std::vector<std::pair<std::string, gsim::Window>> w;
        for (const auto& x : sc.gnssOut) w.emplace_back("gnss", x);
        for (const auto& x : sc.baroOut) w.emplace_back("baro", x);
        for (const auto& x : sc.imuOut) w.emplace_back("imu", x);
        return w;
    }();
    for (size_t i = 0; i < nC; ++i) {
        Acc& A = acc[i];
        // RELATIVE altitude error: native error minus its mean over the first 5 s of the evaluation
        // window. Removes the datum constant (take-off reference vs GNSS-aligned MSL) identically for
        // every candidate; drift, outage growth and tracking errors remain.
        {
            double s0 = 0;
            int n0 = 0;
            for (size_t k = 0; k < A.ehN.v.size() && k < A.tN.size(); ++k)
                if (A.tN[k] < tEval + 5.0) {
                    s0 += A.ehN.v[k];
                    ++n0;
                }
            const double off = n0 ? s0 / n0 : 0.0;
            for (size_t k = 0; k < A.ehN.v.size(); ++k) {
                A.eh.v.push_back(static_cast<float>(A.ehN.v[k] - off));
                A.hv.emplace_back(A.tN[k], A.ehN.v[k] - off);
                A.hest[k].second -= off;
            }
        }
        Metrics m;
        auto put = [&m](const std::string& k, double v) { m.emplace_back(k, v); };
        put("h_rmse", A.eh.rmse());
        put("h_mae", A.eh.mae());
        put("h_p95", A.eh.pctAbs(0.95));
        put("h_p99", A.eh.pctAbs(0.99));
        put("h_max", A.eh.maxAbs());
        put("h_bias", A.eh.mean());
        put("habs_rmse", A.ehN.rmse());
        put("habs_p99", A.ehN.pctAbs(0.99));
        put("habs_bias", A.ehN.mean());
        put("hmsl_rmse", A.ehMsl.rmse());
        put("hmsl_p99", A.ehMsl.pctAbs(0.99));
        put("v_rmse", A.ev.rmse());
        put("v_mae", A.ev.mae());
        put("v_p95", A.ev.pctAbs(0.95));
        put("v_p99", A.ev.pctAbs(0.99));
        put("v_max", A.ev.maxAbs());
        put("v_bias", A.ev.mean());
        put("v_rmse_turn", A.eVTurn.rmse());
        put("att_valid_frac", A.avail > 0 ? static_cast<double>(A.attValidN) / A.avail : NAN);
        put("roll_rmse_deg", A.eRoll.rmse() * 180 / kPi);
        put("roll_max_deg", A.eRoll.maxAbs() * 180 / kPi);
        put("roll_rmse_turn_deg", A.eRollTurn.rmse() * 180 / kPi);
        put("pitch_rmse_deg", A.ePitch.rmse() * 180 / kPi);
        put("yaw_rmse_deg", A.eYaw.rmse() * 180 / kPi);
        put("rot_rmse_deg", A.eRot.rmse() * 180 / kPi);
        put("rot_p99_deg", A.eRot.pctAbs(0.99) * 180 / kPi);
        put("acc_rmse", A.eAcc.rmse());
        put("acc_bias", A.eAcc.mean());
        put("ba_vert_rmse", A.eBa.rmse());
        put("ba_vert_final", A.eBa.v.empty() ? NAN : std::fabs(A.eBa.v.back()));
        put("bp_rmse", A.eBp.rmse());
        put("bp_final", A.eBp.v.empty() ? NAN : std::fabs(A.eBp.v.back()));
        put("ba_body_rmse", A.eBaBody.rmse());
        put("bg_body_rmse_dps", A.eBgBody.rmse() * 180 / kPi);
        put("nees_hv", A.nees2.mean());
        put("nees_full", A.neesF.mean());
        put("nees_full_dim", inst[i]->fullDim());
        {
            const char* bn[] = {"pos", "vel", "att", "ba", "bg"};
            for (int q = 0; q < 5; ++q)
                if (A.nb[q].n()) put(std::string("nees_") + bn[q], A.nb[q].mean());
        }
        put("cov_h_2s", A.covN ? double(A.covH) / A.covN : NAN);
        put("cov_v_2s", A.covN ? double(A.covV) / A.covN : NAN);
        put("availability", A.samples ? double(A.avail) / A.samples : NAN);
        put("host_us_per_frame", framesRun > 0 ? frameNs[i] * 1e-3 / framesRun : NAN);
        put("degraded_frac", A.samples ? double(A.degraded) / A.samples : NAN);
        put("unavailable_frac", A.samples ? double(A.unavailable) / A.samples : NAN);
        put("numerical_faults", A.faults);
        for (const auto& kv : inst[i]->stats) {
            const char* nm[] = {"imu", "vacc", "baro", "gnsspos", "gnssvel", "mag"};
            const std::string src = nm[kv.first];
            double mn = 0;
            for (float x : kv.second.nis) mn += x;
            put("nis_" + src, kv.second.nis.empty() ? NAN : mn / kv.second.nis.size());
            put("innov_ac1_" + src, lag1(kv.second.innov));
            const double tot = kv.second.accepted + kv.second.rejected;
            put("reject_" + src, tot > 0 ? kv.second.rejected / tot : NAN);
        }
        // outage recovery
        int wi = 0;
        for (const auto& w : outageWindows) {
            const double t0 = w.second.t0, t1 = w.second.t1;
            if (t0 < tEval) continue;
            double hEnd = NAN, vEnd = NAN, rec = NAN, jump = 0;
            double okSince = -1;
            double prevH = NAN, prevT = NAN;
            for (size_t k = 0; k < A.hv.size(); ++k) {
                const double t = A.hv[k].first;
                if (t <= t1 && t > t1 - 0.06) {
                    hEnd = std::fabs(A.hv[k].second);
                    vEnd = std::fabs(A.vv[k].second);
                }
                if (t > t1 && t <= t1 + 5.0 && std::isfinite(prevH) && t - prevT < 0.11)
                    jump = std::max(jump, std::fabs(A.hest[k].second - prevH));
                if (t > t1 && std::isnan(rec)) {
                    const bool ok = std::fabs(A.hv[k].second) < 2.0 && std::fabs(A.vv[k].second) < 0.3;
                    if (ok && okSince < 0) okSince = t;
                    if (!ok) okSince = -1;
                    if (okSince >= 0 && t - okSince >= 2.0) rec = okSince - t1;
                }
                prevH = A.hest[k].second;
                prevT = t;
            }
            const std::string k = "out" + std::to_string(wi++) + "_" + w.first + "_" + std::to_string(static_cast<int>(t1 - t0)) + "s";
            put(k + "_h_end", hEnd);
            put(k + "_v_end", vEnd);
            put(k + "_recovery_s", rec);
            put(k + "_jump_m", jump);
        }
        for (size_t s = 0; s < sc.bankSegments.size(); ++s) {
            put("seg" + std::to_string(s) + "_roll_rmse_deg", A.segRoll[s].rmse() * 180 / kPi);
            put("seg" + std::to_string(s) + "_v_rmse", A.segV[s].rmse());
        }
        // safety vs oracle
        if (opt.safety) {
            const auto& O = safety[nC].episodes;
            const auto& C = safety[i].episodes;
            for (int w : {0, 1, 2, 3, 5}) {
                int matched = 0, missed = 0, falseW = 0;
                double lat = 0;
                std::vector<bool> used(C.size(), false);
                for (const auto& oe : O) {
                    if (oe.type != w) continue;
                    bool hit = false;
                    for (size_t k = 0; k < C.size(); ++k) {
                        if (used[k] || C[k].type != w) continue;
                        if (C[k].t0 >= oe.t0 - 3.0 && C[k].t0 <= oe.t1 + 5.0) {
                            used[k] = true;
                            hit = true;
                            lat += C[k].t0 - oe.t0;
                            ++matched;
                            break;
                        }
                    }
                    if (!hit) ++missed;
                }
                for (size_t k = 0; k < C.size(); ++k)
                    if (!used[k] && C[k].type == w) {
                        // overlapping an oracle episode of the same type -> not a separate false warning
                        bool overl = false;
                        for (const auto& oe : O)
                            if (oe.type == w && C[k].t0 <= oe.t1 + 5.0 && C[k].t1 >= oe.t0 - 3.0) overl = true;
                        if (!overl) ++falseW;
                    }
                const char* wn[] = {"descent", "lowclear", "closure", "hazard", "terrain_unavail", "navdeg"};
                const std::string p = std::string("warn_") + wn[w];
                put(p + "_oracle", static_cast<double>(std::count_if(O.begin(), O.end(), [w](const WarningEpisode& e) { return e.type == w; })));
                put(p + "_matched", matched);
                put(p + "_missed", missed);
                put(p + "_false", falseW);
                put(p + "_latency_s", matched ? lat / matched : NAN);
            }
            put("clearance_invalid_frac", safety[i].clearanceSamplesNearGround
                                              ? double(safety[i].clearanceInvalidNearGround) / safety[i].clearanceSamplesNearGround
                                              : NAN);
        }
        res.metrics.push_back(m);
    }
    res.framesDropped = fb.dropped();
    res.madgwickUsPerFrame = framesRun > 0 ? madgNs * 1e-3 / framesRun : NAN;
    res.hostSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - clk0).count();
    return res;
}

}  // namespace m10run

#endif  // PARAGUARDIAN_TESTS_SIM_M10_EVALUATE_HPP
