/**
 ******************************************************************************
 * @file    test_m10_estimators.cpp
 * @brief   Milestone 10 (EXPERIMENTAL, research branch): mathematical and
 *          behavioural verification of the comparative estimators.
 *
 *   C  BiasAwareVerticalLkf   exact discretisation vs Van Loan (double),
 *                             observability ranks, Joseph form, PSD /
 *                             symmetry / finiteness over long random runs,
 *                             bias convergence, init sensitivity, float/double.
 *   D/E ErrorStateKf          analytic vs numerical error-state Jacobian,
 *                             Qd vs Van Loan, ENU/FRD conventions, stationary
 *                             gravity, coordinated-turn specific force and
 *                             strapdown, injection / reset, heading-only
 *                             magnetometer cannot move roll/pitch.
 *   Front end                 duplicates, out-of-order, future stamps, clock
 *                             wraparound, exact replay equivalence, bounded
 *                             replay window.
 *   Simulator                 f_body = R^T (a_w - g_w), truth independent of
 *                             sensor-error settings (no truth leakage path).
 *
 * Nothing here touches the production estimator.
 ******************************************************************************
 */
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

#include "TestFramework.hpp"
#include "Algorithms/Navigation/Experimental/BiasAwareVerticalLkf.hpp"
#include "Algorithms/Navigation/Experimental/ErrorStateKf.hpp"
#include "Algorithms/Navigation/Experimental/M10Fusion.hpp"
#include "Algorithms/Navigation/Experimental/M10Math.hpp"
#include "sim/M10Scenarios.hpp"
#include "sim/M10Simulator.hpp"

using namespace pg::m10;

namespace {

constexpr double kGrav = 9.80665;

// ---------------------------------------------------------------------------- dense double helpers
using Dense = std::vector<std::vector<double>>;

Dense dzero(size_t n, size_t m) { return Dense(n, std::vector<double>(m, 0.0)); }

Dense dmul(const Dense& A, const Dense& B)
{
    Dense C = dzero(A.size(), B[0].size());
    for (size_t i = 0; i < A.size(); ++i)
        for (size_t k = 0; k < B.size(); ++k)
            for (size_t j = 0; j < B[0].size(); ++j) C[i][j] += A[i][k] * B[k][j];
    return C;
}

/// Matrix exponential: scaling and squaring with a 24-term Taylor series (double).
Dense expm(Dense A)
{
    const size_t n = A.size();
    double nrm = 0.0;
    for (const auto& r : A)
        for (double v : r) nrm = std::fmax(nrm, std::fabs(v));
    int s = 0;
    while (nrm * static_cast<double>(n) > 0.25) {
        nrm *= 0.5;
        ++s;
    }
    const double sc = std::ldexp(1.0, -s);
    for (auto& r : A)
        for (double& v : r) v *= sc;
    Dense E = dzero(n, n), term = dzero(n, n);
    for (size_t i = 0; i < n; ++i) E[i][i] = term[i][i] = 1.0;
    for (int k = 1; k <= 24; ++k) {
        term = dmul(term, A);
        for (auto& r : term)
            for (double& v : r) v /= k;
        for (size_t i = 0; i < n; ++i)
            for (size_t j = 0; j < n; ++j) E[i][j] += term[i][j];
    }
    for (int i = 0; i < s; ++i) E = dmul(E, E);
    return E;
}

/// Van Loan (1978): Phi = exp(F dt), Qd = int_0^dt exp(F s) Qc exp(F s)^T ds.
void vanLoan(const Dense& F, const Dense& Qc, double dt, Dense& Phi, Dense& Qd)
{
    const size_t n = F.size();
    Dense M = dzero(2 * n, 2 * n);
    for (size_t i = 0; i < n; ++i)
        for (size_t j = 0; j < n; ++j) {
            M[i][j] = -F[i][j] * dt;
            M[i][n + j] = Qc[i][j] * dt;
            M[n + i][n + j] = F[j][i] * dt;
        }
    const Dense E = expm(M);
    Phi = dzero(n, n);
    Dense B = dzero(n, n);
    for (size_t i = 0; i < n; ++i)
        for (size_t j = 0; j < n; ++j) {
            Phi[i][j] = E[n + j][n + i];   // (E22)^T
            B[i][j] = E[i][n + j];         // E12 = Phi^-1 Qd
        }
    Qd = dmul(Phi, B);
}

template <typename T, size_t N>
double maxAbsDiff(const MatT<T, N, N>& A, const Dense& B)
{
    double m = 0.0;
    for (size_t i = 0; i < N; ++i)
        for (size_t j = 0; j < N; ++j) m = std::fmax(m, std::fabs(static_cast<double>(A.a[i][j]) - B[i][j]));
    return m;
}

template <typename T, size_t N>
bool symmetricPsd(const MatT<T, N, N>& P, double relTol)
{
    for (size_t i = 0; i < N; ++i)
        for (size_t j = 0; j < N; ++j) {
            const double s = std::fabs(static_cast<double>(P.a[i][j]) - static_cast<double>(P.a[j][i]));
            const double scale = std::fmax(1e-12, std::fabs(static_cast<double>(P.a[i][j])));
            if (s > relTol * scale) return false;
        }
    MatT<double, N, N> D{};
    double tr = 0.0;
    for (size_t i = 0; i < N; ++i) tr += std::fabs(static_cast<double>(P.a[i][i]));
    for (size_t i = 0; i < N; ++i)
        for (size_t j = 0; j < N; ++j) D.a[i][j] = static_cast<double>(P.a[i][j]);
    // states with exactly zero variance (frozen / not yet activated) are allowed: PSD, not PD
    for (size_t i = 0; i < N; ++i) D.a[i][i] += 1e-9 * (tr + 1e-12);
    return choleskyOk(D) && allFinite(P);
}

struct Lcg {
    uint32_t s = 0x1234567u;
    double u()
    {
        s = s * 1664525u + 1013904223u;
        return ((s >> 8) + 0.5) * (1.0 / 16777216.0);
    }
    double n() { return std::sqrt(-2.0 * std::log(u())) * std::cos(6.283185307179586 * u()); }
};

FusionEvent ev(EvType t, uint32_t tAcq, uint32_t seq, float v0, float v1 = 0.0f, float v2 = 0.0f, float w0 = 0.0f,
               float w1 = 0.0f, float w2 = 0.0f)
{
    FusionEvent e{};
    e.type = t;
    e.valid = true;
    e.tAcq = tAcq;
    e.tDel = tAcq;
    e.seq = seq;
    e.v[0] = v0;
    e.v[1] = v1;
    e.v[2] = v2;
    e.w[0] = w0;
    e.w[1] = w1;
    e.w[2] = w2;
    return e;
}

/// Drives a C filter directly: baro at 25 Hz, GNSS at 5 Hz, input at 100 Hz from a truth model
/// h(t) = h0 + A sin(w t) with a constant accelerometer bias and a constant barometer bias.
template <typename T>
struct LkfDriver {
    BiasAwareVerticalLkf<T> f;
    uint32_t seq = 0;
    double h0, amp, om, ba, bp, gnssOff;
    Lcg rng;
    explicit LkfDriver(const LkfConfig& c, double h0_ = 50.0, double ba_ = 0.15, double bp_ = 2.0)
        : f(c), h0(h0_), amp(20.0), om(0.05), ba(ba_), bp(bp_), gnssOff(310.0)
    {
    }
    double h(double t) const { return h0 + amp * std::sin(om * t); }
    double v(double t) const { return amp * om * std::cos(om * t); }
    double a(double t) const { return -amp * om * om * std::sin(om * t); }
    void run(uint32_t t0, uint32_t t1, bool noise = true)
    {
        for (uint32_t t = t0; t <= t1; t += 10u) {
            const double ts = t * 1e-3;
            f.predictTo(t);
            f.apply(ev(EvType::VertAccel, t, ++seq, static_cast<float>(a(ts) + ba + (noise ? 0.05 * rng.n() : 0.0))),
                    0.0f, LatePolicy::AcqAtFilterTime);
            if (t % 40u == 0u)
                f.apply(ev(EvType::Baro, t, ++seq, static_cast<float>(h(ts) + bp + (noise ? 0.3 * rng.n() : 0.0))), 0.0f,
                        LatePolicy::AcqAtFilterTime);
            if (t % 200u == 0u) {
                f.apply(ev(EvType::GnssPos, t, ++seq, 0.0f, 0.0f,
                           static_cast<float>(h(ts) + gnssOff + (noise ? 1.0 * rng.n() : 0.0)), 2.0f, 2.0f, 3.0f),
                        0.0f, LatePolicy::AcqAtFilterTime);
                f.apply(ev(EvType::GnssVel, t, ++seq, 0.0f, 0.0f,
                           static_cast<float>(v(ts) + (noise ? 0.1 * rng.n() : 0.0)), 0.2f),
                        0.0f, LatePolicy::AcqAtFilterTime);
            }
        }
    }
};

Dense lkfContinuousF(bool withInput, bool ba)
{
    Dense F = dzero(4, 4);
    F[0][1] = 1.0;
    if (withInput && ba) F[1][2] = -1.0;
    return F;
}

Dense lkfContinuousQ(const LkfConfig& c, bool withInput, bool aligned)
{
    Dense Q = dzero(4, 4);
    Q[1][1] = withInput ? c.qa : c.qNoInput;
    if (c.estimateAccelBias) Q[2][2] = c.qba;
    if (aligned && c.estimateBaroBias) Q[3][3] = c.qbp;
    return Q;
}

}   // namespace

// ============================================================================ C: bias-aware LKF
TEST(m10_lkf_exact_discretisation_matches_van_loan_double)
{
    LkfConfig c;
    // unaligned filter (bp has no process noise yet) and an aligned one
    BiasAwareVerticalLkf<double> fu(c);
    LkfDriver<double> d(c);
    d.run(0u, 4000u, false);
    CHECK(d.f.aligned());
    for (int aligned = 0; aligned < 2; ++aligned) {
        const BiasAwareVerticalLkf<double>& f = aligned ? d.f : fu;
        for (int wi = 0; wi < 2; ++wi)
            for (double dt : {0.001, 0.01, 0.0137, 0.1, 0.25, 1.0}) {
                MatT<double, 4, 4> F, Q;
                f.discretise(dt, wi != 0, F, Q);
                Dense Fv, Qv;
                vanLoan(lkfContinuousF(wi != 0, true), lkfContinuousQ(c, wi != 0, aligned != 0), dt, Fv, Qv);
                CHECK(maxAbsDiff(F, Fv) < 1e-12);
                double qs = 0.0;
                for (auto& r : Qv)
                    for (double v : r) qs = std::fmax(qs, std::fabs(v));
                CHECK(maxAbsDiff(Q, Qv) < 1e-9 * std::fmax(1.0, qs));
            }
    }
}

TEST(m10_lkf_observability_ranks_match_theory)
{
    using L = BiasAwareVerticalLkf<double>;
    CHECK_EQ(L::observabilityRank(true, false, false), 3);   // baro only: h + bp inseparable
    CHECK_EQ(L::observabilityRank(true, true, false), 4);    // baro + GNSS height: all four
    CHECK_EQ(L::observabilityRank(true, false, true), 3);    // GNSS velocity adds no absolute height
    CHECK_EQ(L::observabilityRank(false, false, true), 2);   // v and ba only
    CHECK_EQ(L::observabilityRank(true, true, true), 4);
}

TEST(m10_joseph_scalar_update_equals_standard_form_when_well_conditioned)
{
    MatT<double, 4, 4> P{};
    const double L[4][4] = {{2, 0, 0, 0}, {0.3, 1.1, 0, 0}, {-0.2, 0.1, 0.4, 0}, {0.5, 0, 0.05, 1.5}};
    for (size_t i = 0; i < 4; ++i)
        for (size_t j = 0; j < 4; ++j)
            for (size_t k = 0; k < 4; ++k) P.a[i][j] += L[i][k] * L[j][k];
    MatT<double, 4, 4> Pj = P;
    VecT<double, 4> dx{};
    const size_t idx[2] = {0, 3};
    const double h[2] = {1.0, 1.0};
    const double R = 0.49, nu = 0.7;
    CHECK(josephScalarUpdate(Pj, dx, idx, h, nu, R));
    // standard form
    double PHt[4];
    for (size_t i = 0; i < 4; ++i) PHt[i] = P.a[i][0] + P.a[i][3];
    const double S = PHt[0] + PHt[3] + R;
    for (size_t i = 0; i < 4; ++i) {
        CHECK_NEAR(dx.v[i], PHt[i] / S * nu, 1e-12);
        for (size_t j = 0; j < 4; ++j) CHECK_NEAR(Pj.a[i][j], P.a[i][j] - PHt[i] * PHt[j] / S, 1e-12);
    }
}

TEST(m10_lkf_long_random_run_keeps_covariance_symmetric_psd_finite)
{
    LkfConfig c;
    LkfDriver<float> d(c);
    Lcg r;
    uint32_t t = 0u;
    for (int k = 0; k < 4000; ++k) {
        // irregular steps, input gaps and outages
        t += 1u + static_cast<uint32_t>(r.u() * 60.0);
        d.f.predictTo(t);
        if (r.u() > 0.1)
            d.f.apply(ev(EvType::VertAccel, t, ++d.seq, static_cast<float>(0.3 * r.n())), 0.0f, LatePolicy::AcqAtFilterTime);
        if (r.u() > 0.6)
            d.f.apply(ev(EvType::Baro, t, ++d.seq, static_cast<float>(5.0 * r.n())), 0.0f, LatePolicy::AcqAtFilterTime);
        if (r.u() > 0.9)
            d.f.apply(ev(EvType::GnssPos, t, ++d.seq, 0, 0, static_cast<float>(300.0 + 5.0 * r.n()), 2, 2, 4), 0.0f,
                      LatePolicy::AcqAtFilterTime);
        if (d.f.initialized()) CHECK(symmetricPsd(d.f.covariance(), 1e-6));
    }
    CHECK_EQ(d.f.numericalFaults(), 0u);
}

TEST(m10_lkf_estimates_accel_and_baro_bias_and_aligns_datum)
{
    LkfConfig c;
    LkfDriver<double> d(c, 50.0, 0.15, 2.0);
    d.run(0u, 300000u);
    CHECK(d.f.aligned());
    const auto& x = d.f.state();
    CHECK_NEAR(x.v[BiasAwareVerticalLkf<double>::kBa], 0.15, 0.03);
    // MSL height and baro bias: bp_true = baro bias + (datum error absorbed); h_MSL = h_baro + gnssOff
    const double t = 300.0;
    CHECK_NEAR(x.v[BiasAwareVerticalLkf<double>::kH], d.h(t) + d.gnssOff, 1.0);
    CHECK_NEAR(x.v[BiasAwareVerticalLkf<double>::kV], d.v(t), 0.15);
    // bp is expressed relative to the aligned datum: bp_state = bias + H_ref - (GNSS - baro-frame offset)
    CHECK_NEAR(x.v[BiasAwareVerticalLkf<double>::kBp] - d.f.hRef() + d.gnssOff, d.bp, 1.0);
}

TEST(m10_lkf_initialisation_sensitivity_converges_from_different_starts)
{
    LkfConfig c;
    double hEnd[3];
    int i = 0;
    for (double h0 : {0.0, 50.0, 1500.0}) {
        LkfDriver<double> d(c, h0);
        d.run(0u, 120000u);
        hEnd[i++] = d.f.state().v[0] - d.h(120.0);   // MSL error minus gnssOff
    }
    CHECK_NEAR(hEnd[0], hEnd[1], 1.5);
    CHECK_NEAR(hEnd[1], hEnd[2], 1.5);
}

TEST(m10_lkf_float_and_double_agree)
{
    LkfConfig c;
    LkfDriver<float> a(c);
    LkfDriver<double> b(c);
    a.run(0u, 200000u);
    b.run(0u, 200000u);
    for (size_t k = 0; k < 4; ++k) CHECK_NEAR(static_cast<double>(a.f.state().v[k]), b.f.state().v[k], 2e-2);
    CHECK_NEAR(static_cast<double>(a.f.covariance().a[0][0]), b.f.covariance().a[0][0],
               1e-3 + 1e-3 * b.f.covariance().a[0][0]);
}

// ============================================================================ conventions
TEST(m10_enu_frd_conventions_and_euler_round_trip)
{
    // level, heading north: body x (forward) = ENU north, body y (right) = ENU east, body z = down
    const QuatT<double> q = fromEulerNedZyx(0.0, 0.0, 0.0);
    const auto R = qtoR(q);
    const V3<double> fx = mul(R, V3<double>{1, 0, 0}), fy = mul(R, V3<double>{0, 1, 0}), fz = mul(R, V3<double>{0, 0, 1});
    CHECK_NEAR(fx.y, 1.0, 1e-12);
    CHECK_NEAR(fy.x, 1.0, 1e-12);
    CHECK_NEAR(fz.z, -1.0, 1e-12);
    // heading east (NED yaw +90) points body x to ENU +x
    const V3<double> e = mul(qtoR(fromEulerNedZyx(0.0, 0.0, kGrav * 0 + 1.5707963267948966)), V3<double>{1, 0, 0});
    CHECK_NEAR(e.x, 1.0, 1e-12);
    // right roll lowers the right wing: body y gets a negative ENU z component
    const V3<double> r = mul(qtoR(fromEulerNedZyx(0.3, 0.0, 0.0)), V3<double>{0, 1, 0});
    CHECK(r.z < -0.29);
    // nose-up pitch raises body x
    const V3<double> p = mul(qtoR(fromEulerNedZyx(0.0, 0.2, 0.0)), V3<double>{1, 0, 0});
    CHECK(p.z > 0.19);
    Lcg g;
    for (int k = 0; k < 200; ++k) {
        const double ro = (g.u() - 0.5) * 3.0, pi = (g.u() - 0.5) * 3.0, ya = (g.u() - 0.5) * 6.2;
        const V3<double> eu = eulerNedZyx(fromEulerNedZyx(ro, pi, ya));
        CHECK_NEAR(eu.x, ro, 1e-9);
        CHECK_NEAR(eu.y, pi, 1e-9);
        CHECK_NEAR(wrapPi(eu.z - ya), 0.0, 1e-9);
        const V3<double> rv{(g.u() - 0.5) * 2, (g.u() - 0.5) * 2, (g.u() - 0.5) * 2};
        const V3<double> back = qlog(qexp(rv));
        CHECK_NEAR(back.x, rv.x, 1e-12);
        CHECK_NEAR(back.y, rv.y, 1e-12);
        CHECK_NEAR(back.z, rv.z, 1e-12);
    }
}

TEST(m10_coordinated_turn_specific_force_and_strapdown)
{
    // right turn, NED yaw rate g tan(phi) / V, pitch 0: specific force lies on body -z with |f| = g / cos(phi)
    const double V = 10.0, phi = 0.5236, psiDot = kGrav * std::tan(phi) / V, dt = 0.001;
    auto qAt = [&](double t) { return fromEulerNedZyx(phi, 0.0, psiDot * t); };
    auto vAt = [&](double t) { return V3<double>{V * std::sin(psiDot * t), V * std::cos(psiDot * t), 0.0}; };
    auto aAt = [&](double t) {
        return V3<double>{V * psiDot * std::cos(psiDot * t), -V * psiDot * std::sin(psiDot * t), 0.0};
    };
    using E = ErrorStateKf<double, false>;
    E::Nominal s{V3<double>{0, 0, 100}, vAt(0), qAt(0), V3<double>{0, 0, 0}, V3<double>{0, 0, 0}, 0.0};
    V3<double> pTrue{0, 0, 100};
    for (int k = 0; k < 20000; ++k) {
        const double t = k * dt;
        const auto R = qtoR(qAt(t + dt / 2));
        const V3<double> f = mulT(R, add(aAt(t + dt / 2), V3<double>{0, 0, kGrav}));   // f = R^T (a - g_w)
        if (k == 0) {
            CHECK_NEAR(f.x, 0.0, 1e-3);
            CHECK_NEAR(f.y, 0.0, 1e-3);
            CHECK_NEAR(f.z, -kGrav / std::cos(phi), 1e-3);
        }
        const V3<double> w = scale(qlog(qmul(qconj(qAt(t)), qAt(t + dt))), 1.0 / dt);
        s = E::propagateNominal(s, f, w, dt, kGrav);
        // truth by exact circle integration (closed form)
        pTrue = V3<double>{V / psiDot * (1 - std::cos(psiDot * (t + dt))), V / psiDot * std::sin(psiDot * (t + dt)), 100};
    }
    CHECK_NEAR(s.p.x, pTrue.x, 0.5);
    CHECK_NEAR(s.p.y, pTrue.y, 0.5);
    CHECK_NEAR(s.p.z, pTrue.z, 0.5);
    CHECK(qangle(s.q, qAt(20.0)) < 1e-3);
}

// ============================================================================ D/E: error-state KF
TEST(m10_eskf_analytic_jacobian_matches_numerical)
{
    using E = ErrorStateKf<double, false>;
    Lcg g;
    for (int trial = 0; trial < 5; ++trial) {
        E::Nominal s{V3<double>{0, 0, 0}, V3<double>{8 * g.n(), 8 * g.n(), g.n()},
                     fromEulerNedZyx(0.5 * g.n(), 0.3 * g.n(), 3 * g.n()), V3<double>{0.1 * g.n(), 0.1 * g.n(), 0.1 * g.n()},
                     V3<double>{0.01 * g.n(), 0.01 * g.n(), 0.01 * g.n()}, 0.0};
        const V3<double> fm{2 * g.n(), 2 * g.n(), -kGrav + g.n()}, wm{0.5 * g.n(), 0.5 * g.n(), 0.5 * g.n()};
        const double h = 1e-5, eps = 1e-5;
        const V3<double> f = sub(fm, s.ba), w = sub(wm, s.bg);
        const auto F = E::continuousF(qtoR(s.q), f, w);
        auto errOf = [&](const E::Nominal& a, const E::Nominal& b, double* e) {   // b relative to a
            e[0] = b.p.x - a.p.x;
            e[1] = b.p.y - a.p.y;
            e[2] = b.p.z - a.p.z;
            e[3] = b.v.x - a.v.x;
            e[4] = b.v.y - a.v.y;
            e[5] = b.v.z - a.v.z;
            const V3<double> th = qlog(qmul(qconj(a.q), b.q));
            e[6] = th.x;
            e[7] = th.y;
            e[8] = th.z;
            e[9] = b.ba.x - a.ba.x;
            e[10] = b.ba.y - a.ba.y;
            e[11] = b.ba.z - a.ba.z;
            e[12] = b.bg.x - a.bg.x;
            e[13] = b.bg.y - a.bg.y;
            e[14] = b.bg.z - a.bg.z;
        };
        const E::Nominal s1 = E::propagateNominal(s, fm, wm, h, kGrav);
        for (size_t j = 0; j < 15; ++j) {
            E::Nominal sp = s;
            double d[15] = {};
            d[j] = eps;
            sp.p = add(sp.p, V3<double>{d[0], d[1], d[2]});
            sp.v = add(sp.v, V3<double>{d[3], d[4], d[5]});
            sp.q = qmul(sp.q, qexp(V3<double>{d[6], d[7], d[8]}));
            sp.ba = add(sp.ba, V3<double>{d[9], d[10], d[11]});
            sp.bg = add(sp.bg, V3<double>{d[12], d[13], d[14]});
            const E::Nominal sp1 = E::propagateNominal(sp, fm, wm, h, kGrav);
            double e1[15];
            errOf(s1, sp1, e1);
            for (size_t i = 0; i < 15; ++i) {
                const double num = (e1[i] - d[i]) / (h * eps);   // d(delta x_i)/dt per unit delta x_j
                CHECK_NEAR(num, F.a[i][j], 2e-3 * (1.0 + std::fabs(F.a[i][j])));
            }
        }
    }
}

TEST(m10_eskf_discrete_qd_close_to_van_loan)
{
    using E = ErrorStateKf<double, true>;
    EskfConfig c;
    E f(c);
    // Phi and Qd at the initial (identity) attitude with a non-trivial input
    const V3<double> fb{0.5, -0.3, -kGrav}, wb{0.2, -0.1, 0.3};
    for (double dt : {0.001, 0.005, 0.01}) {
        MatT<double, 16, 16> Phi, Qd;
        f.discretise(dt, true, fb, wb, Phi, Qd);
        const auto Fc = E::continuousF(qtoR(f.quaternion()), fb, wb);
        const auto Qc = f.continuousQ(true);
        Dense Fd = dzero(16, 16), Qcd = dzero(16, 16), Pv, Qv;
        for (size_t i = 0; i < 16; ++i)
            for (size_t j = 0; j < 16; ++j) {
                Fd[i][j] = Fc.a[i][j];
                Qcd[i][j] = Qc.a[i][j];
            }
        vanLoan(Fd, Qcd, dt, Pv, Qv);
        // second-order Taylor transition: the residual is the third-order term, O(|F|^3 dt^3 / 6)
        CHECK(maxAbsDiff(Phi, Pv) < 20.0 * dt * dt * dt);
        double qs = 0.0;
        for (auto& r : Qv)
            for (double v : r) qs = std::fmax(qs, std::fabs(v));
        CHECK(maxAbsDiff(Qd, Qv) < 2e-3 * qs);
    }
}

namespace {
/// Feeds a stationary, level, north-facing ESKF with consistent IMU, magnetometer and barometer data.
template <typename E>
void runStationary(E& f, const EskfConfig& c, uint32_t t0, uint32_t t1, uint32_t& seq, double yawNed = 0.0)
{
    // field in ENU from declination / inclination; body field = R^T m_w
    const double D = static_cast<double>(c.magDeclinationRad), I = static_cast<double>(c.magInclinationRad);
    const double F = static_cast<double>(c.magFieldUt);
    const V3<double> mw{F * std::cos(I) * std::sin(D), F * std::cos(I) * std::cos(D), -F * std::sin(I)};
    const auto R = qtoR(fromEulerNedZyx(0.0, 0.0, yawNed));
    const V3<double> mb = mulT(R, mw);
    const V3<double> fb = mulT(R, V3<double>{0, 0, kGrav});
    for (uint32_t t = t0; t <= t1; t += 10u) {
        f.predictTo(t);
        f.apply(ev(EvType::Imu, t, ++seq, 0, 0, 0, static_cast<float>(fb.x), static_cast<float>(fb.y),
                   static_cast<float>(fb.z)),
                0.0f, LatePolicy::AcqAtFilterTime);
        if (t % 40u == 0u) f.apply(ev(EvType::Baro, t, ++seq, 100.0f), 0.0f, LatePolicy::AcqAtFilterTime);
        if (t % 50u == 0u)
            f.apply(ev(EvType::Mag, t, ++seq, static_cast<float>(mb.x), static_cast<float>(mb.y), static_cast<float>(mb.z)),
                    0.0f, LatePolicy::AcqAtFilterTime);
    }
}
}   // namespace

TEST(m10_eskf_stationary_gravity_holds_level_and_zero_velocity)
{
    EskfConfig c;
    c.useGnssHorizontal = false;
    ErrorStateKf<double, false> f(c);
    uint32_t seq = 0;
    runStationary(f, c, 0u, 60000u, seq, 0.4);
    CHECK(f.initialized());
    const V3<double> eu = eulerNedZyx(f.quaternion());
    CHECK_NEAR(eu.x, 0.0, 1e-3);
    CHECK_NEAR(eu.y, 0.0, 1e-3);
    CHECK_NEAR(wrapPi(eu.z - 0.4), 0.0, 0.02);
    CHECK_NEAR(f.velocity().z, 0.0, 0.02);
    CHECK_NEAR(f.position().z, 100.0, 0.2);
    CHECK(symmetricPsd(f.covariance(), 1e-6));
    CHECK_EQ(f.numericalFaults(), 0u);
}

TEST(m10_eskf_injection_and_reset_jacobian)
{
    EskfConfig c;
    ErrorStateKf<double, true> f(c);
    uint32_t seq = 0;
    runStationary(f, c, 0u, 3000u, seq);
    CHECK(f.initialized());
    const QuatT<double> q0 = f.quaternion();
    const auto P0 = f.covariance();
    VecT<double, 16> dx{};
    dx.v[6] = 0.01;
    dx.v[7] = -0.02;
    dx.v[8] = 0.03;
    dx.v[2] = 0.5;
    CHECK(f.injectForTest(dx));
    const QuatT<double> qe = qmul(q0, qexp(V3<double>{0.01, -0.02, 0.03}));
    CHECK(qangle(f.quaternion(), qe) < 1e-12);
    CHECK_NEAR(f.position().z, P0.a[0][0] * 0 + 100.0 + 0.5, 0.25);
    // P_th <- G P_th G^T with G = I - [dth/2]x
    const auto S = skew(V3<double>{0.005, -0.01, 0.015});
    double G[3][3];
    for (size_t i = 0; i < 3; ++i)
        for (size_t j = 0; j < 3; ++j) G[i][j] = (i == j ? 1.0 : 0.0) - S.a[i][j];
    for (size_t i = 0; i < 3; ++i)
        for (size_t j = 0; j < 3; ++j) {
            double e = 0.0;
            for (size_t k = 0; k < 3; ++k)
                for (size_t l = 0; l < 3; ++l) e += G[i][k] * P0.a[6 + k][6 + l] * G[j][l];
            CHECK_NEAR(f.covariance().a[6 + i][6 + j], e, 1e-15 + 1e-9 * std::fabs(e));
        }
    // cross terms with non-attitude states: P[th, x] <- G P[th, x]
    for (size_t i = 0; i < 3; ++i) {
        double e = 0.0;
        for (size_t k = 0; k < 3; ++k) e += G[i][k] * P0.a[6 + k][3];
        CHECK_NEAR(f.covariance().a[6 + i][3], e, 1e-15 + 1e-9 * std::fabs(e));
    }
}

TEST(m10_eskf_heading_only_magnetometer_cannot_change_roll_or_pitch)
{
    EskfConfig c;
    c.useGnssHorizontal = false;
    ErrorStateKf<double, false> f(c);
    uint32_t seq = 0;
    // initialise level facing 0, then present a field that says the heading is 0.3 rad with a tilted body
    runStationary(f, c, 0u, 3000u, seq, 0.0);
    CHECK(f.initialized());
    const V3<double> e0 = eulerNedZyx(f.quaternion());
    const double F = static_cast<double>(c.magFieldUt);
    const double D = static_cast<double>(c.magDeclinationRad), I = static_cast<double>(c.magInclinationRad);
    const V3<double> mw{F * std::cos(I) * std::sin(D), F * std::cos(I) * std::cos(D), -F * std::sin(I)};
    const V3<double> mb = mulT(qtoR(fromEulerNedZyx(0.0, 0.0, 0.1)), mw);
    f.predictTo(3010u);
    f.apply(ev(EvType::Mag, 3010u, ++seq, static_cast<float>(mb.x), static_cast<float>(mb.y), static_cast<float>(mb.z)),
            0.0f, LatePolicy::AcqAtFilterTime);
    const V3<double> e1 = eulerNedZyx(f.quaternion());
    CHECK_NEAR(e1.x, e0.x, 1e-9);
    CHECK_NEAR(e1.y, e0.y, 1e-9);
    CHECK(wrapPi(e1.z - e0.z) > 0.0);   // moved toward the measured heading
    CHECK(symmetricPsd(f.covariance(), 1e-6));
}

TEST(m10_eskf_float_and_double_agree_on_stationary_run)
{
    EskfConfig c;
    ErrorStateKf<float, true> a(c);
    ErrorStateKf<double, true> b(c);
    uint32_t sa = 0, sb = 0;
    runStationary(a, c, 0u, 30000u, sa, 0.2);
    runStationary(b, c, 0u, 30000u, sb, 0.2);
    CHECK(qangle(QuatT<double>{a.quaternion().w, a.quaternion().x, a.quaternion().y, a.quaternion().z}, b.quaternion()) <
          1e-3);
    CHECK_NEAR(static_cast<double>(a.position().z), b.position().z, 1e-2);
}

// ============================================================================ front end
namespace {
using LkfD = BiasAwareVerticalLkf<double>;
using FeD = FusionFrontEnd<LkfD, 192, 10>;

/// Builds an event stream (input 100 Hz, baro 25 Hz, GNSS 5 Hz) starting at @p t0 (may wrap).
std::vector<FusionEvent> stream(uint32_t t0, uint32_t gnssDelayMs)
{
    std::vector<FusionEvent> out;
    Lcg r;
    uint32_t seq[6] = {};
    for (uint32_t k = 0; k <= 30000u; k += 10u) {
        const uint32_t t = t0 + k;
        const double ts = k * 1e-3;
        FusionEvent a = ev(EvType::VertAccel, t, ++seq[1], static_cast<float>(-0.2 * std::sin(0.1 * ts) + 0.05 * r.n()));
        out.push_back(a);
        if (k % 40u == 0u) out.push_back(ev(EvType::Baro, t, ++seq[2], static_cast<float>(20.0 * std::sin(0.1 * ts) + 0.3 * r.n())));
        if (k % 200u == 0u) {
            FusionEvent g = ev(EvType::GnssPos, t, ++seq[3], 0, 0, static_cast<float>(300 + 20.0 * std::sin(0.1 * ts)), 2, 2, 3);
            g.tDel = t + gnssDelayMs;
            FusionEvent v = ev(EvType::GnssVel, t, ++seq[4], 0, 0, static_cast<float>(2.0 * std::cos(0.1 * ts)), 0.2f);
            v.tDel = t + gnssDelayMs;
            out.push_back(g);
            out.push_back(v);
        }
    }
    // deliver in delivery order, keeping generation order for equal stamps. std::sort on an explicit
    // (delivery time, index) key instead of std::stable_sort: stable_sort's temporary buffer comes from
    // the nothrow operator new, which the allocation-counting operator delete in another test file of
    // this single test binary does not pair with (ASan alloc-dealloc-mismatch).
    std::vector<std::pair<uint32_t, size_t>> key(out.size());
    for (size_t i = 0; i < out.size(); ++i) key[i] = {static_cast<uint32_t>(out[i].tDel - t0), i};
    std::sort(key.begin(), key.end());
    std::vector<FusionEvent> sorted;
    sorted.reserve(out.size());
    for (const auto& k : key) sorted.push_back(out[k.second]);
    return sorted;
}

void runFe(FeD& fe, const std::vector<FusionEvent>& s)
{
    for (const auto& e : s) fe.process(e);
}
}   // namespace

TEST(m10_frontend_rejects_duplicates_out_of_order_and_future_stamps)
{
    FeD fe(LkfD(LkfConfig{}), FeD::Config{LatePolicy::AcqAtFilterTime, 300u, 50u});
    fe.process(ev(EvType::Baro, 1000u, 1u, 10.0f));
    fe.process(ev(EvType::Baro, 1040u, 2u, 10.0f));
    fe.process(ev(EvType::Baro, 1040u, 2u, 10.0f));   // duplicate (same sequence)
    fe.process(ev(EvType::Baro, 1020u, 3u, 10.0f));   // older than the last baro tag
    FusionEvent fut = ev(EvType::Baro, 2000u, 4u, 10.0f);
    fut.tDel = 1900u;                                  // acquired after delivery: impossible
    fe.process(fut);
    const auto& c = fe.counters(EvType::Baro);
    CHECK_EQ(c.received, 5u);
    CHECK_EQ(c.duplicates, 1u);
    CHECK_EQ(c.outOfOrder, 1u);
    CHECK_EQ(c.future, 1u);
}

TEST(m10_frontend_clock_wraparound_is_transparent)
{
    const uint32_t wrapStart = 0xFFFFFFFFu - 12000u;   // wraps 12 s into the 30 s run
    FeD a(LkfD(LkfConfig{}), FeD::Config{LatePolicy::AcqReplay, 300u, 50u});
    FeD b(LkfD(LkfConfig{}), FeD::Config{LatePolicy::AcqReplay, 300u, 50u});
    runFe(a, stream(1000u, 120u));
    runFe(b, stream(wrapStart, 120u));
    CHECK(a.filter().aligned());
    CHECK(b.filter().aligned());
    for (size_t i = 0; i < 4; ++i) CHECK_NEAR(a.filter().state().v[i], b.filter().state().v[i], 1e-9);
    CHECK_EQ(a.counters(EvType::GnssPos).tooLate, 0u);
    CHECK_EQ(b.counters(EvType::GnssPos).tooLate, 0u);
}

TEST(m10_frontend_replay_reproduces_in_order_processing_exactly)
{
    // reference: GNSS delivered on time; candidate: GNSS delivered 120 ms late and replayed
    FeD ref(LkfD(LkfConfig{}), FeD::Config{LatePolicy::AcqAtFilterTime, 300u, 50u});
    FeD rep(LkfD(LkfConfig{}), FeD::Config{LatePolicy::AcqReplay, 300u, 50u});
    runFe(ref, stream(5000u, 0u));
    runFe(rep, stream(5000u, 120u));
    CHECK(rep.counters(EvType::GnssPos).replays > 100u);
    rep.advance(ref.filter().timeMs());
    for (size_t i = 0; i < 4; ++i) CHECK_NEAR(rep.filter().state().v[i], ref.filter().state().v[i], 1e-9);
    for (size_t i = 0; i < 4; ++i)
        for (size_t j = 0; j < 4; ++j)
            CHECK_NEAR(rep.filter().covariance().a[i][j], ref.filter().covariance().a[i][j], 1e-12);
}

TEST(m10_frontend_replay_window_is_bounded)
{
    // 3 s late GNSS is older than any snapshot / log entry: it must be refused, not replayed
    FeD rep(LkfD(LkfConfig{}), FeD::Config{LatePolicy::AcqReplay, 300u, 50u});
    runFe(rep, stream(5000u, 3000u));
    CHECK(rep.counters(EvType::GnssPos).tooLate > 100u);
    // only the last few fixes, delivered after the other sources stopped (so barely late), may replay
    CHECK(rep.counters(EvType::GnssPos).replays <= 3u);
    CHECK(FeD::replayMemoryBytes() < 64u * 1024u);
}

// ============================================================================ simulator
TEST(m10_simulator_specific_force_is_rotated_kinematic_acceleration_minus_gravity)
{
    m10sim::Scenario s = m10sim::base("T1", "unit", "test", 20);
    s.imu = m10sim::ImuErrors{};
    s.imu.accelNoise = s.imu.accelBiasSigma = s.imu.accelBiasRw = 0.0;
    s.imu.gyroNoise = s.imu.gyroBiasSigma = s.imu.gyroBiasRw = 0.0;
    s.bankCmd = [](double t) { return t > 30.0 && t < 40.0 ? 0.5 : 0.0; };
    m10sim::Simulator sim(s, 7);
    const m10sim::RunData d = sim.run();
    size_t ti = 0, checked = 0;
    double worst = 0.0;
    for (const auto& e : d.events) {
        if (e.type != EvType::Imu) continue;
        while (ti + 1 < d.truth.size() && d.truth[ti].tMcu < e.tAcq) ++ti;
        const auto& tr = d.truth[ti];
        if (tr.tMcu != e.tAcq || tr.phase != 2) continue;
        const V3<double> f = mulT(qtoR(tr.q), add(tr.a, V3<double>{0, 0, kGrav}));
        worst = std::fmax(worst, std::fabs(f.x - e.w[0]) + std::fabs(f.y - e.w[1]) + std::fabs(f.z - e.w[2]));
        ++checked;
    }
    CHECK(checked > 500u);
    CHECK(worst < 0.05);
}

TEST(m10_simulator_truth_is_independent_of_sensor_error_settings)
{
    const auto all = m10sim::allScenarios();
    m10sim::Scenario a = all[1];   // S02
    a.flightTime = 30;
    m10sim::Scenario b = a;
    b.imu.accelNoise *= 5.0;
    b.baro.noise *= 5.0;
    b.gnss.vSigma *= 3.0;
    b.mag.noise *= 4.0;
    const m10sim::RunData da = m10sim::Simulator(a, 11).run();
    const m10sim::RunData db = m10sim::Simulator(b, 11).run();
    CHECK_EQ(da.truth.size(), db.truth.size());
    double dmax = 0.0;
    for (size_t i = 0; i < da.truth.size(); ++i)
        dmax = std::fmax(dmax, std::fabs(da.truth[i].p.z - db.truth[i].p.z) + std::fabs(da.truth[i].v.x - db.truth[i].v.x));
    CHECK(dmax == 0.0);
    // and the sensor stream does change (the estimators only ever see events, never truth)
    bool differs = false;
    for (size_t i = 0; i < da.events.size() && i < db.events.size(); ++i)
        if (da.events[i].type == EvType::Baro && da.events[i].v[0] != db.events[i].v[0]) differs = true;
    CHECK(differs);
}
