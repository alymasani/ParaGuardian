/**
 ******************************************************************************
 * @file    KinematicRunner.hpp
 * @brief   Runs the kinematic vertical estimator over a simulated flight and
 *          computes error / consistency metrics against the hidden truth.
 *
 * NO GROUND-TRUTH LEAKAGE: estimate() receives ONLY the sensor events and the
 * output sample times (plain timestamps). The truth vector is touched only in
 * metrics(), after the estimator has finished. test_kinematic_vertical.cpp
 * additionally re-runs on a deep copy of the events with the truth destroyed
 * and requires bit-identical output.
 ******************************************************************************
 */
#ifndef PARAGUARDIAN_TESTS_SIM_KINEMATIC_RUNNER_HPP
#define PARAGUARDIAN_TESTS_SIM_KINEMATIC_RUNNER_HPP

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "Algorithms/Navigation/Kinematic/KinematicVerticalEstimator.hpp"
#include "sim/GliderFlightSimulator.hpp"

namespace krun {

enum class Mode { Base3 = 0, Air4NoAero, Air4Aero };
inline const char* modeName(Mode m)
{
    return m == Mode::Base3 ? "3-state" : (m == Mode::Air4NoAero ? "4-state aero off" : "4-state aero on");
}

struct Series {
    std::vector<uint32_t> t;
    std::vector<double> h, v, b, w, sh, sv, sb, sw, phv01;   ///< phv01 = P[h][v]
    std::vector<double> nisBaro, nisGnssAlt, nisGnssVel, nisPseudo;
    uint32_t pseudoAccepted = 0, pseudoRejected = 0, pseudoGatedOut = 0, baroRejected = 0, reanchors = 0,
             faults = 0, noInputSteps = 0;
};

template <size_t N>
Series estimate(const std::vector<gsim::Event>& sensors, const std::vector<uint32_t>& sampleTimes,
                const pg::kin::KinConfig& cfg)
{
    pg::kin::KinematicVerticalEstimator<N> est(cfg);
    Series s;
    size_t e = 0;
    uint32_t prevBaro = 0, prevGa = 0, prevGv = 0, prevPs = 0;
    for (uint32_t ts : sampleTimes) {
        for (; e < sensors.size() && static_cast<int32_t>(sensors[e].t - ts) <= 0; ++e) {
            const gsim::Event& ev = sensors[e];
            switch (ev.kind) {
                case gsim::Kind::Accel: est.accel(ev.t, ev.a, ev.valid); break;
                case gsim::Kind::Baro: est.baro(ev.t, ev.a, ev.valid); break;
                case gsim::Kind::GnssAlt: est.gnssAltitude(ev.t, ev.a, ev.b, ev.valid); break;
                case gsim::Kind::GnssVel: est.gnssVelocity(ev.t, ev.a, ev.b, ev.valid); break;
                case gsim::Kind::Attitude: est.attitude(ev.t, ev.a, ev.valid, ev.airborne); break;
            }
            const auto& k = est.estimate();
            if (k.baro.accepted != prevBaro) { s.nisBaro.push_back(k.baro.lastNis); prevBaro = k.baro.accepted; }
            if (k.gnssAlt.accepted != prevGa) { s.nisGnssAlt.push_back(k.gnssAlt.lastNis); prevGa = k.gnssAlt.accepted; }
            if (k.gnssVel.accepted != prevGv) { s.nisGnssVel.push_back(k.gnssVel.lastNis); prevGv = k.gnssVel.accepted; }
            if (k.pseudo.accepted != prevPs) { s.nisPseudo.push_back(k.pseudo.lastNis); prevPs = k.pseudo.accepted; }
        }
        est.advance(ts);
        const auto& k = est.estimate();
        s.t.push_back(ts);
        s.h.push_back(k.initialized ? k.h : NAN);
        s.v.push_back(k.initialized ? k.v : NAN);
        s.b.push_back(k.b);
        s.w.push_back(k.w);
        s.sh.push_back(k.sigmaH);
        s.sv.push_back(k.sigmaV);
        s.sb.push_back(k.sigmaB);
        s.sw.push_back(k.sigmaW);
        s.phv01.push_back(k.P.a[0][1]);
    }
    const auto& k = est.estimate();
    s.pseudoAccepted = k.pseudo.accepted;
    s.pseudoRejected = k.pseudo.rejectedGate;
    s.pseudoGatedOut = k.pseudoGatedOut;
    s.baroRejected = k.baro.rejectedGate;
    s.reanchors = k.baroReanchors;
    s.faults = k.numericalFaults;
    s.noInputSteps = k.noInputSteps;
    return s;
}

inline pg::kin::KinConfig configFor(Mode m)
{
    pg::kin::KinConfig c{};
    c.aeroPseudoEnabled = (m == Mode::Air4Aero);
    return c;
}

inline Series runMode(const gsim::Run& run, Mode m, const pg::kin::KinConfig* override = nullptr)
{
    std::vector<uint32_t> times;
    times.reserve(run.truth.size());
    for (const auto& tr : run.truth) times.push_back(tr.t);
    pg::kin::KinConfig c = override ? *override : configFor(m);
    c.aeroPseudoEnabled = (m == Mode::Air4Aero);
    return m == Mode::Base3 ? estimate<3>(run.sensors, times, c) : estimate<4>(run.sensors, times, c);
}

struct ErrStats {
    double mae = 0, rmse = 0, p95 = 0, max = 0, bias = 0;
    size_t n = 0;
};

inline ErrStats stats(std::vector<double> e)
{
    ErrStats s;
    s.n = e.size();
    if (e.empty()) return s;
    double sa = 0, s2 = 0, sb = 0;
    for (double x : e) {
        sa += std::fabs(x);
        s2 += x * x;
        sb += x;
        s.max = std::max(s.max, std::fabs(x));
    }
    s.mae = sa / e.size();
    s.rmse = std::sqrt(s2 / e.size());
    s.bias = sb / e.size();
    for (double& x : e) x = std::fabs(x);
    std::sort(e.begin(), e.end());
    s.p95 = e[static_cast<size_t>(0.95 * (e.size() - 1))];
    return s;
}

struct OutageResult {
    double length = 0, hEnd = 0, vEnd = 0, hMax = 0, vMax = 0;
};

struct Metrics {
    ErrStats h, v, w;
    double neesHV = 0;      ///< mean NEES of [h, v] (2 dof; consistent ~ 2)
    double neesW = 0;       ///< mean NEES of w (1 dof), N = 4 only
    double nisBaro = 0, nisGnssAlt = 0, nisGnssVel = 0, nisPseudo = 0;   ///< means (1 dof; consistent ~ 1)
    double biasErrFinal = 0;
    std::vector<OutageResult> outages;
};

inline double mean(const std::vector<double>& x)
{
    if (x.empty()) return NAN;
    double s = 0;
    for (double v : x) s += v;
    return s / x.size();
}

/// Truth is used ONLY here, after estimation. warmup: seconds excluded from the statistics.
inline Metrics metrics(const gsim::Run& run, const Series& s, bool fourState, double warmup = 30.0)
{
    Metrics m;
    std::vector<double> eh, ev, ew, nees, neesW;
    for (size_t i = 0; i < s.t.size(); ++i) {
        const double tSec = (s.t[i] - run.t0Ms) * 1e-3;
        if (tSec < warmup || !std::isfinite(s.h[i])) continue;
        const auto& tr = run.truth[i];
        const double dh = s.h[i] - (tr.h - run.h0), dv = s.v[i] - tr.v;   // baro frame = h - h0
        eh.push_back(dh);
        ev.push_back(dv);
        const double a = s.sh[i] * s.sh[i], d = s.sv[i] * s.sv[i], c = s.phv01[i];
        const double det = a * d - c * c;
        if (det > 0) nees.push_back((d * dh * dh - 2 * c * dh * dv + a * dv * dv) / det);
        if (fourState) {
            const double dw = s.w[i] - tr.w;
            ew.push_back(dw);
            neesW.push_back(dw * dw / (s.sw[i] * s.sw[i]));
        }
    }
    m.h = stats(eh);
    m.v = stats(ev);
    m.w = stats(ew);
    m.neesHV = mean(nees);
    m.neesW = fourState ? mean(neesW) : NAN;
    m.nisBaro = mean(s.nisBaro);
    m.nisGnssAlt = mean(s.nisGnssAlt);
    m.nisGnssVel = mean(s.nisGnssVel);
    m.nisPseudo = mean(s.nisPseudo);
    if (!s.t.empty()) m.biasErrFinal = s.b.back() - run.truth.back().bias;
    for (const auto& w : run.outages) {
        OutageResult o;
        o.length = w.t1 - w.t0;
        for (size_t i = 0; i < s.t.size(); ++i) {
            const double tSec = (s.t[i] - run.t0Ms) * 1e-3;
            if (!w.contains(tSec)) continue;
            const double dh = std::fabs(s.h[i] - (run.truth[i].h - run.h0)), dv = std::fabs(s.v[i] - run.truth[i].v);
            o.hMax = std::max(o.hMax, dh);
            o.vMax = std::max(o.vMax, dv);
            o.hEnd = dh;
            o.vEnd = dv;
        }
        m.outages.push_back(o);
    }
    return m;
}

}  // namespace krun

#endif  // PARAGUARDIAN_TESTS_SIM_KINEMATIC_RUNNER_HPP
