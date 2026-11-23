/**
 ******************************************************************************
 * @file    test_kinematic_vertical.cpp
 * @brief   Kinematic vertical estimator (3-state baseline, 4-state air-mass,
 *          experimental aerodynamic pseudo-measurement): mathematics, UKF vs
 *          independent linear KF, timing / validity / reference handling,
 *          observability, consistency, and synthetic-flight behaviour.
 ******************************************************************************
 */
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include "TestFramework.hpp"
#include "Algorithms/Navigation/Kinematic/KinematicVerticalEstimator.hpp"
#include "sim/GliderScenarios.hpp"
#include "sim/KinematicRunner.hpp"
#include "sim/LinearKalmanReferenceN.hpp"

using namespace pg;
using namespace pg::kin;

namespace {
KinNoise noise() { return KinConfig{}.noise; }

lkfn::Params refParams(int n)
{
    const KinNoise k = noise();
    lkfn::Params p;
    p.n = n;
    p.qa = k.accelPsd;
    p.qaNoInput = k.noInputPsd;
    p.qb = k.biasPsd;
    p.sigmaW = k.airMassSigma;
    p.tauW = k.airMassTau_s;
    return p;
}

/// Simple deterministic generator for test sequences.
struct Lcg {
    uint32_t s = 12345u;
    double u()
    {
        s = s * 1664525u + 1013904223u;
        return (s >> 8) * (1.0 / 16777216.0);
    }
    double n() { return std::sqrt(-2 * std::log(u() + 1e-12)) * std::cos(6.283185307 * u()); }
};

template <size_t N>
void compareToReference(bool withPseudo)
{
    KinematicModel<N> model(noise());
    nav::UnscentedKalmanFilter<N> ukf;
    CHECK(ukf.configure(nav::UkfParams{1.0f, 2.0f, 0.0f}));
    nav::Vec<N> x0{};
    x0.v[kH] = 120.0f;
    x0.v[kV] = -1.0f;
    nav::Mat<N, N> P0{};
    P0.a[0][0] = 0.5f;
    P0.a[1][1] = 4.0f;
    P0.a[2][2] = 0.09f;
    if (N == 4) P0.a[3][3] = 2.25f;
    CHECK(ukf.initialize(x0, P0));
    lkfn::Reference ref;
    std::vector<double> rx(N);
    lkfn::Mat rP = lkfn::zeros(N, N);
    for (size_t i = 0; i < N; ++i) {
        rx[i] = x0.v[i];
        rP[i][i] = P0.a[i][i];
    }
    ref.init(refParams(N), rx, rP);
    Lcg g;
    double maxDx = 0, maxDp = 0;
    for (int k = 0; k < 600; ++k) {
        const double dt = 0.005 + 0.045 * g.u();               // variable steps 5..50 ms
        const bool inputValid = (k / 40) % 5 != 3;              // periods without accelerometer input
        const double a = 0.6 * std::sin(k * 0.05) + 0.1 * g.n();
        CHECK(ukf.predict(model, static_cast<float>(dt), KinInput{static_cast<float>(a), inputValid}) == nav::UkfStatus::Ok);
        ref.predict(dt, a, inputValid);
        auto upd = [&](std::vector<double> H, double z, double R) {
            nav::Vec<1> zz{};
            zz.v[0] = static_cast<float>(z);
            nav::Mat<1, 1> RR{};
            RR.a[0][0] = static_cast<float>(R);
            nav::Innovation<N, 1> in{};
            const auto h = [&H](const nav::Vec<N>& x) {
                nav::Vec<1> r{};
                for (size_t i = 0; i < N; ++i) r.v[0] += static_cast<float>(H[i]) * x.v[i];
                return r;
            };
            CHECK(ukf.evaluate(zz, RR, h, in) == nav::UkfStatus::Ok);
            CHECK(ukf.apply(in) == nav::UkfStatus::Ok);
            const double nisRef = ref.update(H, z, R);
            CHECK(std::fabs(in.nis - nisRef) <= 1e-3 * (1 + nisRef));
        };
        std::vector<double> Hh(N, 0.0), Hv(N, 0.0), Hp(N, 0.0);
        Hh[0] = 1;
        Hv[1] = 1;
        Hp[1] = 1;
        if (N == 4) Hp[3] = -1;
        if (k % 2 == 0) upd(Hh, 120.0 - 0.01 * k + 0.5 * g.n(), 0.49);
        if (k % 10 == 3) upd(Hv, -1.0 + 0.2 * g.n(), 0.04);
        if (withPseudo && k % 20 == 7) upd(Hp, -1.1, 0.49);
        for (size_t i = 0; i < N; ++i) {
            maxDx = std::fmax(maxDx, std::fabs(ukf.state().v[i] - ref.x[i]) / (1.0 + std::fabs(ref.x[i])));
            for (size_t j = 0; j < N; ++j)
                maxDp = std::fmax(maxDp, std::fabs(ukf.covariance().a[i][j] - ref.P[i][j]) /
                                             (std::sqrt(ref.P[i][i] * ref.P[j][j]) + 1e-12));
        }
    }
    std::printf("    [kin] UKF<%zu> vs double linear KF (Van Loan), 600 variable steps%s: max rel state diff %.2e, "
                "max normalised P diff %.2e\n", N, withPseudo ? " + pseudo" : "", maxDx, maxDp);
    CHECK(maxDx < 2e-4);
    CHECK(maxDp < 2e-3);
}
}  // namespace

// ---------------------------------------------------------------------------
TEST(kin_closed_form_F_G_Q_match_van_loan_discretisation)
{
    for (int n : {3, 4}) {
        lkfn::Reference ref;
        ref.init(refParams(n), std::vector<double>(n, 0.0), lkfn::eye(n));
        for (double dt : {0.001, 0.01, 0.05, 0.1, 1.0}) {
            for (bool inputValid : {true, false}) {
                lkfn::Mat F, Q;
                std::vector<double> G;
                ref.discretize(dt, inputValid, F, Q, G);
                double maxQ = 0, maxF = 0;
                if (n == 3) {
                    KinematicModel<3> m(noise());
                    nav::Mat<3, 3> q{};
                    m.processNoise(static_cast<float>(dt), nav::Vec<3>{}, KinInput{0.0f, inputValid}, q);
                    for (int i = 0; i < 3; ++i)
                        for (int j = 0; j < 3; ++j)
                            maxQ = std::fmax(maxQ, std::fabs(q.a[i][j] - Q[i][j]) / (std::sqrt(Q[i][i] * Q[j][j]) + 1e-30));
                    // F, G from the model's propagate(): columns by unit perturbation (linear model)
                    const nav::Vec<3> base = m.propagate(nav::Vec<3>{}, static_cast<float>(dt), KinInput{0.0f, inputValid});
                    for (int j = 0; j < 3; ++j) {
                        nav::Vec<3> e{};
                        e.v[j] = 1.0f;
                        const nav::Vec<3> y = m.propagate(e, static_cast<float>(dt), KinInput{0.0f, inputValid});
                        for (int i = 0; i < 3; ++i) maxF = std::fmax(maxF, std::fabs((y.v[i] - base.v[i]) - F[i][j]));
                    }
                    if (inputValid) {
                        const nav::Vec<3> y = m.propagate(nav::Vec<3>{}, static_cast<float>(dt), KinInput{1.0f, true});
                        for (int i = 0; i < 3; ++i) maxF = std::fmax(maxF, std::fabs(y.v[i] - G[i]));
                    }
                } else {
                    KinematicModel<4> m(noise());
                    nav::Mat<4, 4> q{};
                    m.processNoise(static_cast<float>(dt), nav::Vec<4>{}, KinInput{0.0f, inputValid}, q);
                    for (int i = 0; i < 4; ++i)
                        for (int j = 0; j < 4; ++j)
                            maxQ = std::fmax(maxQ, std::fabs(q.a[i][j] - Q[i][j]) / (std::sqrt(Q[i][i] * Q[j][j]) + 1e-30));
                    nav::Vec<4> e{};
                    e.v[3] = 1.0f;
                    maxF = std::fmax(maxF, std::fabs(m.propagate(e, static_cast<float>(dt), KinInput{0.0f, true}).v[3] - F[3][3]));
                }
                CHECK(maxQ < 1e-4);
                CHECK(maxF < 1e-5 * (1 + dt * dt));
            }
        }
    }
}

TEST(kin_ukf_matches_linear_kf_three_state) { compareToReference<3>(false); }
TEST(kin_ukf_matches_linear_kf_four_state_with_pseudo) { compareToReference<4>(true); }

TEST(kin_observability_air_mass_needs_the_pseudo_measurement)
{
    lkfn::Reference ref;
    for (int n : {3, 4}) {
        ref.init(refParams(n), std::vector<double>(n, 0.0), lkfn::eye(n));
        lkfn::Mat F, Q;
        std::vector<double> G;
        ref.discretize(0.02, true, F, Q, G);
        auto obs = [&](const std::vector<std::vector<double>>& Hs) {
            lkfn::Mat O;
            lkfn::Mat Fk = lkfn::eye(n);
            for (int k = 0; k < n; ++k) {
                for (const auto& H : Hs) {
                    std::vector<double> row(n, 0.0);
                    for (int j = 0; j < n; ++j)
                        for (int i = 0; i < n; ++i) row[j] += H[i] * Fk[i][j];
                    O.push_back(row);
                }
                Fk = lkfn::mul(F, Fk);
            }
            return lkfn::rank(O);
        };
        std::vector<double> baro(n, 0.0), gvel(n, 0.0), pseudo(n, 0.0);
        baro[0] = 1;
        gvel[1] = 1;
        pseudo[1] = 1;
        if (n == 4) pseudo[3] = -1;
        if (n == 3) {
            CHECK_EQ(obs({baro}), 3);           // barometer alone observes h, v AND the bias
            CHECK_EQ(obs({gvel}), 2);           // velocity alone cannot fix the altitude
        } else {
            CHECK_EQ(obs({baro}), 3);           // w is NOT observable from barometer ...
            CHECK_EQ(obs({baro, gvel}), 3);     // ... nor from GNSS velocity
            CHECK_EQ(obs({baro, pseudo}), 4);   // only the aerodynamic pseudo-measurement links it
        }
    }
}

TEST(kin_four_state_without_aero_reproduces_three_state_and_flag_defaults_off)
{
    CHECK(!KinConfig{}.aeroPseudoEnabled);
    KinematicVerticalEstimator<4> e4(KinConfig{});
    CHECK(!e4.aeroActive());
    const gsim::Run run = gsim::Simulator(gsim::thermal(), 3).run();
    const krun::Series s3 = krun::runMode(run, krun::Mode::Base3);
    const krun::Series s4 = krun::runMode(run, krun::Mode::Air4NoAero);
    double dh = 0, dv = 0, db = 0, wmax = 0;
    for (size_t i = 0; i < s3.t.size(); ++i) {
        dh = std::fmax(dh, std::fabs(s3.h[i] - s4.h[i]));
        dv = std::fmax(dv, std::fabs(s3.v[i] - s4.v[i]));
        db = std::fmax(db, std::fabs(s3.b[i] - s4.b[i]));
        wmax = std::fmax(wmax, std::fabs(s4.w[i]));
    }
    std::printf("    [kin] 4-state (aero off) vs 3-state on the thermal flight: max |dh| %.1e m, |dv| %.1e m/s, |db| %.1e, |w| %.1e\n",
                dh, dv, db, wmax);
    CHECK(dh < 1e-3 && dv < 1e-3 && db < 1e-4);
    CHECK(wmax < 1e-6);                          // unobservable: never moves from its prior
    CHECK_EQ(s4.pseudoAccepted, 0u);
    CHECK(std::fabs(s4.sw.back() - noise().airMassSigma) < 1e-3);   // and its sigma stays the prior
}

TEST(kin_async_variable_dt_late_and_wraparound)
{
    KinematicVerticalEstimator<3> e(KinConfig{});
    const uint32_t t0 = 0xFFFFF000u;             // wraps through 0 after 4 s
    e.baro(t0, 10.0f, true);
    CHECK(e.estimate().initialized);
    for (uint32_t k = 1; k <= 1000; ++k) {
        const uint32_t t = t0 + k * 10u + (k % 7);   // irregular
        e.accel(t, 0.0f, true);
        if (k % 2 == 0) e.baro(t + 3u, 10.0f, true);
        if (k % 20 == 5) e.gnssVelocity(t + 1u, 0.0f, 0.2f, true);
    }
    const KinEstimate<3> k = e.estimate();   // a copy: estimate() returns a live reference
    CHECK(std::fabs(k.h - 10.0f) < 0.2f);
    CHECK(std::fabs(k.v) < 0.1f);
    CHECK_EQ(k.numericalFaults, 0u);
    const uint32_t tf = e.filterTimeMs();
    e.baro(tf - 20u, 10.0f, true);               // late, within tolerance: applied
    e.baro(tf - 500u, 10.0f, true);              // too late: rejected, counted
    CHECK_EQ(e.estimate().baro.tooLate, 1u);
    e.advance(tf + 2000u);                       // long gap: split into <= 50 ms steps, sigma grows
    CHECK(e.estimate().sigmaH > k.sigmaH);
    CHECK(e.estimate().noInputSteps > 0u);       // accelerometer input aged out
}

TEST(kin_validity_checks_gating_and_reanchoring)
{
    KinematicVerticalEstimator<3> e(KinConfig{});
    e.baro(1000u, NAN, true);
    e.baro(1000u, 5.0f, false);
    CHECK(!e.estimate().initialized);
    CHECK_EQ(e.estimate().baro.rejectedInvalid, 2u);
    e.baro(1000u, 5.0f, true);
    for (uint32_t t = 1010u; t < 4000u; t += 10u) {
        e.accel(t, 0.0f, true);
        if (t % 20 == 0) e.baro(t, 5.0f, true);
    }
    e.gnssVelocity(4000u, 0.0f, 0.0f, true);     // sAcc 0: invalid
    e.gnssVelocity(4000u, INFINITY, 0.2f, true);
    CHECK_EQ(e.estimate().gnssVel.rejectedInvalid, 2u);
    e.accel(4005u, NAN, true);                   // ignored, next interval runs without input
    e.baro(4010u, 25.0f, true);                  // 20 m step: gated
    CHECK_EQ(e.estimate().baro.rejectedGate, 1u);
    CHECK(std::fabs(e.estimate().h - 5.0f) < 0.5f);
    for (uint32_t t = 4020u; t < 4800u; t += 20u) e.baro(t, 25.0f, true);   // persistent: re-anchored
    CHECK_EQ(e.estimate().baroReanchors, 1u);
    CHECK(std::fabs(e.estimate().h - 25.0f) < 1.0f);
    KinConfig bad{};
    bad.baroSigma_m = 0.0f;
    KinematicVerticalEstimator<3> invalid(bad);
    CHECK(!invalid.configValid());
    invalid.baro(0u, 1.0f, true);
    CHECK(!invalid.estimate().initialized);
}

TEST(kin_gnss_reference_learned_frozen_and_rebase_consistent)
{
    KinConfig c{};
    c.gnssRefFixes = 10u;
    KinematicVerticalEstimator<3> e(c);
    e.baro(0u, 0.0f, true);
    uint32_t t = 0;
    for (; t < 10000u; t += 10u) {
        e.accel(t, 0.0f, true);
        if (t % 20 == 0) e.baro(t, 0.0f, true);
        if (t % 200 == 0) e.gnssAltitude(t, 1250.0f, 3.0f, true);
    }
    CHECK(e.estimate().gnssReferenceKnown);
    CHECK(std::fabs(e.estimate().gnssReferenceOffset_m - 1250.0f) < 0.5f);
    const float offset = e.estimate().gnssReferenceOffset_m;
    // barometer drifts by +3 m (weather): the frozen offset lets GNSS pull back part of it
    for (; t < 70000u; t += 10u) {
        e.accel(t, 0.0f, true);
        if (t % 20 == 0) e.baro(t, 3.0f, true);
        if (t % 200 == 0) e.gnssAltitude(t, 1250.0f, 3.0f, true);
    }
    CHECK(std::fabs(e.estimate().gnssReferenceOffset_m - offset) < 1e-6f);   // frozen
    CHECK(e.estimate().h < 3.0f);                                          // pulled toward GNSS
    // preprocessing re-zeroes the barometer by +2 m: h and the offset move together
    const float hBefore = e.estimate().h;
    e.rebaseBaro(2.0f);
    CHECK(std::fabs(e.estimate().h - (hBefore - 2.0f)) < 1e-4f);
    CHECK(std::fabs(e.estimate().gnssReferenceOffset_m - (offset + 2.0f)) < 1e-4f);
}

TEST(kin_bias_convergence_steady_glide)
{
    gsim::Spec s = gsim::steadyGlide();
    s.accelBias = 0.20;
    s.accelBiasWalk = 0.0;
    s.baroDrift_mps = 0.0;
    double worst60 = 0, worstEnd = 0;
    for (uint64_t seed = 1; seed <= 3; ++seed) {
        const gsim::Run run = gsim::Simulator(s, seed).run();
        const krun::Series r = krun::runMode(run, krun::Mode::Base3);
        const size_t i60 = 6000;
        // in straight flight the effective bias is the sensor bias minus the mean -g delta^2/2 leakage
        worst60 = std::fmax(worst60, std::fabs(r.b[i60] - run.truth[i60].bias));
        worstEnd = std::fmax(worstEnd, std::fabs(r.b.back() - run.truth.back().bias));
    }
    std::printf("    [kin] bias 0.20 m/s^2, 3 seeds: worst |b error| %.3f at 60 s, %.3f at 240 s\n", worst60, worstEnd);
    CHECK(worst60 < 0.05);
    CHECK(worstEnd < 0.03);
}

TEST(kin_no_ground_truth_leakage)
{
    std::vector<gsim::Event> sensors;
    std::vector<uint32_t> times;
    krun::Series first;
    {
        auto run = std::make_unique<gsim::Run>(gsim::Simulator(gsim::mixed(), 7).run());
        first = krun::runMode(*run, krun::Mode::Air4Aero);
        sensors = run->sensors;                  // deep copy of what a real device would see
        for (const auto& tr : run->truth) times.push_back(tr.t);
    }   // truth destroyed
    KinConfig c = krun::configFor(krun::Mode::Air4Aero);
    const krun::Series second = krun::estimate<4>(sensors, times, c);
    bool identical = first.t.size() == second.t.size();
    for (size_t i = 0; identical && i < first.t.size(); ++i)   // bitwise (NaN before initialisation)
        identical = std::memcmp(&first.h[i], &second.h[i], sizeof(double)) == 0 &&
                    std::memcmp(&first.v[i], &second.v[i], sizeof(double)) == 0 &&
                    std::memcmp(&first.w[i], &second.w[i], sizeof(double)) == 0;
    CHECK(identical);
}

TEST(kin_pseudo_measurement_error_is_time_correlated)
{
    // What the pseudo-measurement assumes (white error) vs the truth: the polar error, sampled at
    // the estimator's 1 Hz pseudo rate, in the brake-change flight.
    const gsim::Run run = gsim::Simulator(gsim::brakeChanges(), 2).run();
    SinkPolar polar{};
    std::vector<double> e;
    for (size_t i = 3000; i < run.truth.size(); i += 100) e.push_back(-polar.sinkAt(run.truth[i].bank) - run.truth[i].airRelV);
    double m = 0;
    for (double x : e) m += x;
    m /= e.size();
    double c0 = 0, c1 = 0;
    for (size_t i = 0; i < e.size(); ++i) {
        c0 += (e[i] - m) * (e[i] - m);
        if (i + 1 < e.size()) c1 += (e[i] - m) * (e[i + 1] - m);
    }
    const double rho = c1 / c0;
    const double whiteBand = 1.96 / std::sqrt(static_cast<double>(e.size()));   // 95 % band for white noise
    std::printf("    [kin] pseudo-measurement error (polar - truth) at 1 Hz, brake flight: mean %+.2f m/s, lag-1 "
                "autocorrelation %.2f (white-noise 95%% band +-%.2f)\n", m, rho, whiteBand);
    CHECK(rho > 3.0 * whiteBand);                // NOT white: the measurement must stay weak
    CHECK(std::fabs(m) > 0.1);                   // and biased when the brake is used
    const krun::Series s = krun::runMode(run, krun::Mode::Air4Aero);
    CHECK(s.pseudoAccepted + s.pseudoRejected + s.pseudoGatedOut <= 241u);   // at most 1 Hz
}

TEST(kin_uncertainty_consistency_matched_conditions)
{
    // Matched-ish conditions: white barometer noise only, no drift, no airflow error, small attitude error.
    gsim::Spec s = gsim::steadyGlide();
    s.name = "matched";
    s.baroDrift_mps = 0.0;
    s.baroAirflowSigma = 0.0;
    s.baroNoise = 0.6;
    s.attErrStraightDeg = 0.2;
    s.accelBiasWalk = 0.0;
    s.gnssAltCorrSigma = 0.0;
    s.gnssVelCorrSigma = 0.0;
    s.gnssAltNoise = 2.5;
    s.gnssReportedVAcc = 2.5;
    s.gnssVelNoise = 0.2;
    s.gnssReportedSAcc = 0.2;
    double nees = 0, nisB = 0, neesW = 0;
    const int seeds = 4;
    for (int seed = 1; seed <= seeds; ++seed) {
        const gsim::Run run = gsim::Simulator(s, static_cast<uint64_t>(seed)).run();
        const krun::Metrics m3 = krun::metrics(run, krun::runMode(run, krun::Mode::Base3), false);
        const krun::Metrics m4 = krun::metrics(run, krun::runMode(run, krun::Mode::Air4Aero), true);
        nees += m3.neesHV / seeds;
        nisB += m3.nisBaro / seeds;
        neesW += m4.neesW / seeds;
    }
    std::printf("    [kin] matched conditions, 4 seeds: mean NEES(h,v) %.2f (2 dof), mean NIS baro %.2f, NEES(w) %.2f\n",
                nees, nisB, neesW);
    CHECK(nees > 0.5 && nees < 6.0);
    CHECK(nisB > 0.5 && nisB < 1.5);
    CHECK(neesW < 3.0);                          // w uncertainty not over-confident
}

TEST(kin_all_scenarios_all_configurations_bounded_and_fault_free)
{
    for (const gsim::Spec& spec : gsim::standardScenarios()) {
        const gsim::Run run = gsim::Simulator(spec, 1).run();
        for (krun::Mode m : {krun::Mode::Base3, krun::Mode::Air4NoAero, krun::Mode::Air4Aero}) {
            const krun::Series s = krun::runMode(run, m);
            const krun::Metrics x = krun::metrics(run, s, m != krun::Mode::Base3);
            CHECK_EQ(s.faults, 0u);
            const bool hasLongOutage = !run.outages.empty();
            if (!hasLongOutage) {
                CHECK(x.v.rmse < 0.4);
                CHECK(x.h.rmse < (spec.name == "baro_drift" ? 12.0 : 5.0));
            }
        }
    }
}
