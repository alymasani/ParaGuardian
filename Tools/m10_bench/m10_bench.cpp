/**
 * Milestone 10 benchmark runner (host only).
 *
 *   m10_bench list
 *   m10_bench run <scenario> <seed> [set]            one run, metrics to stdout
 *   m10_bench mc <set> <seedFrom> <seedTo> <shard> <nShards> <out.csv> [scenarioFilter]
 *   m10_bench traces <scenario> <seed> <out.csv> [set]
 *   m10_bench tune <out.csv> <shard> <nShards>       covariance tuning, round 1 (TUNING seeds only)
 *   m10_bench tune2 <out.csv> <shard> <nShards>      tuning round 2: baro-bias walk, GNSS-height floor
 *   m10_bench perf <out.csv>                         host timing, operation counts, object sizes
 *   m10_bench reftrace <out.csv>                     event/state trace for the NumPy reference
 *
 * Sets: main (A-E + ablations), timing (delayed-measurement policies), redundant (production voter path),
 *       bank, noise, bias (sensitivity sweeps).
 * Seeds: development 1-99, tuning 1000-1009, held-out 5000-5099 (see M10_ESTIMATOR_VALIDATION_REPORT.md).
 * Output is long-format CSV: scenario,category,seed,candidate,metric,value
 */
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "sim/M10Evaluate.hpp"
#include "sim/M10Scenarios.hpp"

using namespace m10run;
using pg::m10::LatePolicy;

static std::vector<Candidate> mainSet()
{
    std::vector<Candidate> c;
    c.push_back(Candidate{"A_prod", Kind::ProdUkf});
    c.push_back(Candidate{"B_m9", Kind::Kin3});
    c.push_back(Candidate{"C_lkf4", Kind::Lkf});
    c.push_back(Candidate{"D_eskf15", Kind::Eskf15});
    c.push_back(Candidate{"E_eskf16", Kind::Eskf16});
    Candidate b = c[1];
    b.name = "B_noGnssH";
    b.kin.useGnssAltitude = false;
    c.push_back(b);
    Candidate x = c[2];
    x.name = "C_noBa";
    x.lkf.estimateAccelBias = false;
    c.push_back(x);
    x = c[2];
    x.name = "C_noBp";
    x.lkf.estimateBaroBias = false;
    c.push_back(x);
    Candidate d = c[3];
    d.name = "D_vert";
    d.eskf.useGnssHorizontal = false;
    c.push_back(d);
    Candidate e = c[4];
    e.name = "E_vert";
    e.eskf.useGnssHorizontal = false;
    c.push_back(e);
    return c;
}

static std::vector<Candidate> timingSet()
{
    std::vector<Candidate> c;
    c.push_back(Candidate{"A_prod", Kind::ProdUkf});
    c.push_back(Candidate{"B_m9", Kind::Kin3});
    Candidate b{"B_m9_acq300", Kind::Kin3};
    b.kinAcqTag = true;
    b.kin.maxLateMs = 300u;
    c.push_back(b);
    for (LatePolicy p : {LatePolicy::TagAtDelivery, LatePolicy::AcqAtFilterTime, LatePolicy::AcqExtrapolate, LatePolicy::AcqReplay}) {
        Candidate x{std::string("C_lkf4_") + pg::m10::latePolicyName(p), Kind::Lkf};
        x.policy = p;
        c.push_back(x);
        Candidate y{std::string("E_eskf16_") + pg::m10::latePolicyName(p), Kind::Eskf16};
        y.policy = p;
        c.push_back(y);
    }
    return c;
}

static std::vector<Candidate> setByName(const std::string& s)
{
    if (s == "timing") return timingSet();
    return mainSet();
}

static std::vector<m10sim::Scenario> scenariosFor(const std::string& set)
{
    const auto all = m10sim::allScenarios();
    if (set == "main" || set == "timing") return all;
    if (set == "bank") return m10sim::bankSweep();
    if (set == "noise") return m10sim::noiseSweep(all);
    if (set == "bias") return m10sim::biasSweep(all);
    if (set == "redundant") return m10sim::redundantScenarios(all);
    return all;
}

static const m10sim::Scenario* findScenario(const std::vector<m10sim::Scenario>& v, const std::string& id)
{
    for (const auto& s : v)
        if (s.id == id) return &s;
    return nullptr;
}

static std::vector<m10sim::Scenario> everyScenario()
{
    auto all = m10sim::allScenarios();
    for (auto& s : m10sim::bankSweep()) all.push_back(s);
    for (auto& s : m10sim::noiseSweep(m10sim::allScenarios())) all.push_back(s);
    for (auto& s : m10sim::biasSweep(m10sim::allScenarios())) all.push_back(s);
    for (auto& s : m10sim::redundantScenarios(m10sim::allScenarios())) all.push_back(s);
    return all;
}

static void writeRows(std::FILE* f, const m10sim::Scenario& s, uint64_t seed, const RunResult& r)
{
    for (size_t i = 0; i < r.names.size(); ++i)
        for (const auto& kv : r.metrics[i])
            std::fprintf(f, "%s,%s,%llu,%s,%s,%.6g\n", s.id.c_str(), s.category.c_str(), static_cast<unsigned long long>(seed),
                         r.names[i].c_str(), kv.first.c_str(), kv.second);
    std::fprintf(f, "%s,%s,%llu,_run,host_seconds,%.4g\n", s.id.c_str(), s.category.c_str(),
                 static_cast<unsigned long long>(seed), r.hostSeconds);
    std::fprintf(f, "%s,%s,%llu,_run,frames_dropped,%u\n", s.id.c_str(), s.category.c_str(),
                 static_cast<unsigned long long>(seed), r.framesDropped);
    std::fprintf(f, "%s,%s,%llu,_run,madgwick_us_per_frame,%.4g\n", s.id.c_str(), s.category.c_str(),
                 static_cast<unsigned long long>(seed), r.madgwickUsPerFrame);
}

int perfMain(const char* out);
int tuneMain(const char* out, int shard, int nShards);
int refTraceMain(const char* out);
int tune2Main(const char* out, int shard, int nShards);

int main(int argc, char** argv)
{
    if (argc < 2) {
        std::fprintf(stderr, "usage: see file header\n");
        return 2;
    }
    const std::string cmd = argv[1];
    if (cmd == "list") {
        for (const auto& s : everyScenario())
            std::printf("%s\t%s\t%.0f s\t%s\n", s.id.c_str(), s.category.c_str(), s.duration(), s.name.c_str());
        return 0;
    }
    if (cmd == "run" && argc >= 4) {
        const auto all = everyScenario();
        const m10sim::Scenario* s = findScenario(all, argv[2]);
        if (!s) return 3;
        const RunResult r = runOne(*s, std::strtoull(argv[3], nullptr, 10), setByName(argc > 4 ? argv[4] : "main"));
        writeRows(stdout, *s, std::strtoull(argv[3], nullptr, 10), r);
        return 0;
    }
    if (cmd == "mc" && argc >= 8) {
        const std::string set = argv[2];
        const uint64_t s0 = std::strtoull(argv[3], nullptr, 10), s1 = std::strtoull(argv[4], nullptr, 10);
        const int shard = std::atoi(argv[5]), nSh = std::atoi(argv[6]);
        const std::string filter = argc > 8 ? argv[8] : "";
        std::FILE* f = std::fopen(argv[7], "w");
        if (!f) return 4;
        const auto sc = scenariosFor(set);
        const auto cands = setByName(set);
        int job = 0;
        for (const auto& s : sc) {
            if (!filter.empty() && filter.find("," + s.id + ",") == std::string::npos) continue;
            for (uint64_t seed = s0; seed <= s1; ++seed, ++job) {
                if (job % nSh != shard) continue;
                const RunResult r = runOne(s, seed, cands);
                writeRows(f, s, seed, r);
                std::fflush(f);
            }
        }
        std::fclose(f);
        return 0;
    }
    if (cmd == "traces" && argc >= 5) {
        const auto all = everyScenario();
        const m10sim::Scenario* s = findScenario(all, argv[2]);
        if (!s) return 3;
        RunOptions o;
        o.traces = true;
        const RunResult r = runOne(*s, std::strtoull(argv[3], nullptr, 10), setByName(argc > 5 ? argv[5] : "main"), o);
        std::FILE* f = std::fopen(argv[4], "w");
        if (!f) return 4;
        std::fprintf(f, "t");
        for (const auto& h : r.traceHeader) std::fprintf(f, ",%s", h.c_str());
        std::fprintf(f, "\n");
        for (const auto& row : r.traces) {
            std::fprintf(f, "%.2f", row.t);
            for (double v : row.vals) std::fprintf(f, ",%.5g", v);
            std::fprintf(f, "\n");
        }
        std::fclose(f);
        return 0;
    }
    if (cmd == "perf" && argc >= 3) return perfMain(argv[2]);
    if (cmd == "reftrace" && argc >= 3) return refTraceMain(argv[2]);
    if (cmd == "tune" && argc >= 5) return tuneMain(argv[2], std::atoi(argv[3]), std::atoi(argv[4]));
    if (cmd == "tune2" && argc >= 5) return tune2Main(argv[2], std::atoi(argv[3]), std::atoi(argv[4]));
    std::fprintf(stderr, "bad command\n");
    return 2;
}

// ============================================================================ tuning (tuning seeds only)
int tuneMain(const char* out, int shard, int nShards)
{
    std::FILE* f = std::fopen(out, "w");
    if (!f) return 4;
    const auto all = m10sim::allScenarios();
    const char* ids[] = {"S02", "S05", "S11", "S18", "S19", "S24"};
    std::vector<Candidate> c;
    // Parameter families and the selection rule (fixed BEFORE the tuning run; see the validation report):
    //   C/E qbp, GNSS-height floor : minimise mean relative-altitude RMSE (h_rmse) over the tuning set
    //   D qAcc, qBa, C qba          : minimise mean vertical-velocity RMSE (v_rmse)
    //   D magnetometer sigma        : minimise mean yaw RMSE
    // Only TUNING seeds 1000-1009 are used. Held-out seeds 5000+ are never run before freezing.
    for (float qbp : {2.5e-5f, 1e-4f, 1e-3f, 4e-3f, 1.6e-2f}) {
        Candidate x{"C_qbp_" + std::to_string(qbp), Kind::Lkf};
        x.lkf.qbp = qbp;
        c.push_back(x);
        Candidate y{"E_qbp_" + std::to_string(qbp), Kind::Eskf16};
        y.eskf.qBp = qbp;
        c.push_back(y);
    }
    for (float hmin : {5.0f, 10.0f}) {
        Candidate x{"C_ghmin_" + std::to_string(hmin), Kind::Lkf};
        x.lkf.gnssHMinSigma = hmin;
        c.push_back(x);
        Candidate y{"E_ghmin_" + std::to_string(hmin), Kind::Eskf16};
        y.eskf.gnssVMinSigma = hmin;
        c.push_back(y);
    }
    for (float ms : {0.1f, 0.2f}) {
        Candidate y{"D_magsig_" + std::to_string(ms), Kind::Eskf15};
        y.eskf.magSigmaRad = ms;
        c.push_back(y);
    }
    for (float qacc : {0.005f, 0.02f, 0.08f}) {
        Candidate y{"D_qacc_" + std::to_string(qacc), Kind::Eskf15};
        y.eskf.qAcc = qacc;
        c.push_back(y);
    }
    for (float qba : {1e-6f, 1e-5f, 1e-4f}) {
        Candidate y{"D_qba_" + std::to_string(qba), Kind::Eskf15};
        y.eskf.qBa = qba;
        c.push_back(y);
    }
    for (float qba : {1e-5f, 1e-4f, 1e-3f}) {
        Candidate x{"C_qba_" + std::to_string(qba), Kind::Lkf};
        x.lkf.qba = qba;
        c.push_back(x);
    }
    int job = 0;
    for (const char* id : ids) {
        const m10sim::Scenario* s = findScenario(all, id);
        for (uint64_t seed = 1000; seed <= 1009; ++seed, ++job) {
            if (job % nShards != shard) continue;
            RunOptions o;
            o.safety = false;
            const RunResult r = runOne(*s, seed, c, o);
            writeRows(f, *s, seed, r);
            std::fflush(f);
        }
    }
    std::fclose(f);
    return 0;
}

// ============================================================================ performance
template <class Fn>
static double timeIt(Fn fn, int reps)
{
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < reps; ++i) fn(i);
    return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / reps;
}

template <typename T, class Filter>
static void perfEskf(std::FILE* f, const char* name)
{
    using namespace pg::m10;
    Filter k{EskfConfig{}};
    // initialise with a quasi-static window
    uint32_t t = 1000;
    FusionEvent e{};
    e.type = EvType::Imu;
    e.valid = true;
    for (int i = 0; i < 80; ++i, t += 10) {
        e.tAcq = e.tDel = t;
        e.seq = static_cast<uint32_t>(i + 1);
        e.w[2] = -9.80665f;
        e.v[0] = 0.001f;
        k.apply(e, 0, LatePolicy::AcqAtFilterTime);
    }
    volatile double sink = 0;
    const double tp = timeIt(
        [&](int i) {
            e.tAcq = t + static_cast<uint32_t>(i) * 10u;
            e.v[0] = 0.01f * static_cast<float>(i % 7);
            k.apply(e, 0, LatePolicy::AcqAtFilterTime);
            k.predictTo(e.tAcq);
            sink = sink + static_cast<double>(k.position().z);
        },
        20000);
    t += 200000;
    FusionEvent b{};
    b.type = EvType::Baro;
    b.valid = true;
    const double tb = timeIt(
        [&](int i) {
            b.tAcq = t;
            b.v[0] = 0.1f * static_cast<float>(i % 5);
            k.apply(b, 0, LatePolicy::AcqAtFilterTime);
        },
        20000);
    FusionEvent g{};
    g.type = EvType::GnssVel;
    g.valid = true;
    g.w[0] = 0.3f;
    const double tg = timeIt(
        [&](int i) {
            g.tAcq = t;
            g.v[0] = 0.01f * static_cast<float>(i % 5);
            k.apply(g, 0, LatePolicy::AcqAtFilterTime);
        },
        20000);
    std::fprintf(f, "%s,sizeof_bytes,%zu\n%s,predict_us,%.3f\n%s,baro_update_us,%.3f\n%s,gnss_vel3_update_us,%.3f\n", name,
                 sizeof(Filter), name, tp, name, tb, name, tg);
    (void)sink;
}

template <typename T>
static void perfLkf(std::FILE* f, const char* name)
{
    using namespace pg::m10;
    BiasAwareVerticalLkf<T> k{LkfConfig{}};
    FusionEvent b{};
    b.type = EvType::Baro;
    b.valid = true;
    b.tAcq = 1000;
    k.apply(b, 0, LatePolicy::AcqAtFilterTime);
    FusionEvent a{};
    a.type = EvType::VertAccel;
    a.valid = true;
    uint32_t t = 1000;
    volatile double sink = 0;
    const double tp = timeIt(
        [&](int i) {
            t += 10;
            a.tAcq = t;
            a.v[0] = 0.01f * static_cast<float>(i % 7);
            k.apply(a, 0, LatePolicy::AcqAtFilterTime);
            k.predictTo(t);
            sink = sink + static_cast<double>(k.state().v[0]);
        },
        200000);
    const double tb = timeIt(
        [&](int i) {
            b.tAcq = t;
            b.v[0] = 0.1f * static_cast<float>(i % 5);
            k.apply(b, 0, LatePolicy::AcqAtFilterTime);
        },
        200000);
    std::fprintf(f, "%s,sizeof_bytes,%zu\n%s,predict_us,%.4f\n%s,baro_update_us,%.4f\n", name, sizeof(k), name, tp, name, tb);
    (void)sink;
}

int perfMain(const char* out)
{
    std::FILE* f = std::fopen(out, "w");
    if (!f) return 4;
    std::fprintf(f, "estimator,metric,value\n");
    perfLkf<float>(f, "C_lkf4_float");
    perfLkf<double>(f, "C_lkf4_double");
    perfEskf<float, pg::m10::ErrorStateKf<float, false>>(f, "D_eskf15_float");
    perfEskf<double, pg::m10::ErrorStateKf<double, false>>(f, "D_eskf15_double");
    perfEskf<float, pg::m10::ErrorStateKf<float, true>>(f, "E_eskf16_float");
    perfEskf<double, pg::m10::ErrorStateKf<double, true>>(f, "E_eskf16_double");
    std::fprintf(f, "frontend_replay_eskf16,memory_bytes,%zu\n",
                 pg::m10::FusionFrontEnd<pg::m10::ErrorStateKf<float, true>, 192, 8>::replayMemoryBytes());
    std::fprintf(f, "frontend_replay_lkf4,memory_bytes,%zu\n", pg::m10::FusionFrontEnd<pg::m10::BiasAwareVerticalLkf<float>>::replayMemoryBytes());
    std::fprintf(f, "A_prod_ukf,sizeof_bytes,%zu\n", sizeof(pg::VerticalNavigationEstimator));
    std::fprintf(f, "B_m9_kin3,sizeof_bytes,%zu\n", sizeof(pg::kin::KinematicVerticalEstimator<3>));
    std::fprintf(f, "madgwick_attitude,sizeof_bytes,%zu\n", sizeof(pg::AttitudeEstimator));
    std::fclose(f);
    return 0;
}

// ============================================================================ reference trace (Python cross-check)
/// Runs candidate C in double precision on the S02 / seed 1 barometer + GNSS stream with a synthetic
/// vertical-acceleration input (truth + 0.1 m/s^2 bias + noise) and logs every processed event with the
/// state and covariance after it. Tools/m10_bench/reference/m10_reference.py re-implements the filter
/// independently in NumPy and replays this file.
int refTraceMain(const char* out)
{
    const auto all = m10sim::allScenarios();
    const m10sim::Scenario* s = findScenario(all, "S02");
    m10sim::Simulator sim(*s, 1);
    const m10sim::RunData d = sim.run();
    std::vector<pg::m10::FusionEvent> ev;
    gsim::Rng rng(99);
    uint32_t seq = 0;
    for (const auto& tr : d.truth) {
        pg::m10::FusionEvent a{};
        a.type = pg::m10::EvType::VertAccel;
        a.valid = true;
        a.tAcq = a.tDel = tr.tMcu;
        a.seq = ++seq;
        a.v[0] = static_cast<float>(tr.a.z + 0.1 + 0.05 * rng.gauss());
        ev.push_back(a);
    }
    for (const auto& e : d.events)
        if (e.type == pg::m10::EvType::Baro || e.type == pg::m10::EvType::GnssPos || e.type == pg::m10::EvType::GnssVel) {
            pg::m10::FusionEvent x = e;
            x.tDel = x.tAcq;   // on time: the reference checks the filter, not the delay policy
            ev.push_back(x);
        }
    std::stable_sort(ev.begin(), ev.end(), [](const pg::m10::FusionEvent& a, const pg::m10::FusionEvent& b) {
        return a.tAcq < b.tAcq || (a.tAcq == b.tAcq && static_cast<int>(a.type) < static_cast<int>(b.type));
    });
    using L = pg::m10::BiasAwareVerticalLkf<double>;
    pg::m10::FusionFrontEnd<L, 8, 2> fe(L(pg::m10::LkfConfig{}), {LatePolicy::AcqAtFilterTime, 300u, 50u});
    std::FILE* f = std::fopen(out, "w");
    if (!f) return 4;
    std::fprintf(f, "type,t,v0,v2,w0,w2,outcome,h,v,ba,bp,href");
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) std::fprintf(f, ",P%d%d", i, j);
    std::fprintf(f, "\n");
    for (const auto& e : ev) {
        const auto r = fe.process(e);
        const L& F = fe.filter();
        std::fprintf(f, "%d,%u,%.9g,%.9g,%.9g,%.9g,%d", static_cast<int>(e.type), e.tAcq, static_cast<double>(e.v[0]),
                     static_cast<double>(e.v[2]), static_cast<double>(e.w[0]), static_cast<double>(e.w[2]),
                     static_cast<int>(r.outcome));
        for (size_t i = 0; i < 4; ++i) std::fprintf(f, ",%.17g", F.initialized() ? F.state().v[i] : NAN);
        std::fprintf(f, ",%.17g", static_cast<double>(F.hRef()));
        for (size_t i = 0; i < 4; ++i)
            for (size_t j = 0; j < 4; ++j) std::fprintf(f, ",%.17g", F.initialized() ? F.covariance().a[i][j] : NAN);
        std::fprintf(f, "\n");
    }
    std::fclose(f);
    return 0;
}

// ============================================================================ tuning round 2 (tuning seeds only)
/// Joint grid of the two altitude parameters that round 1 found to interact (barometer-bias random walk
/// and GNSS-height variance floor), for C and E. Same seeds, scenarios and selection rule as round 1.
int tune2Main(const char* out, int shard, int nShards)
{
    std::FILE* f = std::fopen(out, "w");
    if (!f) return 4;
    const auto all = m10sim::allScenarios();
    const char* ids[] = {"S02", "S05", "S11", "S18", "S19", "S24"};
    std::vector<Candidate> c;
    for (float qbp : {6e-6f, 2.5e-5f, 1e-4f})
        for (float hmin : {2.5f, 5.0f, 10.0f, 20.0f}) {
            char nm[64];
            std::snprintf(nm, sizeof nm, "C_qbp%.1e_gh%.1f", static_cast<double>(qbp), static_cast<double>(hmin));
            Candidate x{nm, Kind::Lkf};
            x.lkf.qbp = qbp;
            x.lkf.gnssHMinSigma = hmin;
            c.push_back(x);
            nm[0] = 'E';
            Candidate y{nm, Kind::Eskf16};
            y.eskf.qBp = qbp;
            y.eskf.gnssVMinSigma = hmin;
            c.push_back(y);
        }
    int job = 0;
    for (const char* id : ids) {
        const m10sim::Scenario* s = findScenario(all, id);
        for (uint64_t seed = 1000; seed <= 1009; ++seed, ++job) {
            if (job % nShards != shard) continue;
            RunOptions o;
            o.safety = false;
            const RunResult r = runOne(*s, seed, c, o);
            writeRows(f, *s, seed, r);
            std::fflush(f);
        }
    }
    std::fclose(f);
    return 0;
}
