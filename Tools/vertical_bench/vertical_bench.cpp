/**
 * vertical_bench: runs the three estimator configurations on IDENTICAL synthetic sensor data
 * (Tests/sim/GliderScenarios.hpp, independent 3-DoF glider dynamics) over many seeds and writes
 *   <out>/metrics.csv, <out>/outages.csv, <out>/timeseries_<scenario>.csv (seed 1), <out>/summary.md
 * Host tool (not firmware). Build + run: sh Tools/vertical_bench/run.sh [out_dir] [seeds]
 */
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

#include "sim/GliderScenarios.hpp"
#include "sim/KinematicRunner.hpp"

using namespace krun;

namespace {
const Mode kModes[3] = {Mode::Base3, Mode::Air4NoAero, Mode::Air4Aero};

/// two-sided 95 % Student t quantile
double tq(int dof)
{
    static const double t[] = {0, 12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228,
                               2.201, 2.179, 2.160, 2.145, 2.131, 2.120, 2.110, 2.101, 2.093, 2.086};
    return dof <= 20 ? t[dof] : 1.96;
}

struct Paired {
    double mean = 0, lo = 0, hi = 0;
};
Paired pairedCI(const std::vector<double>& d)
{
    Paired p;
    const int n = static_cast<int>(d.size());
    if (n < 2) return p;
    double s = 0;
    for (double x : d) s += x;
    p.mean = s / n;
    double v = 0;
    for (double x : d) v += (x - p.mean) * (x - p.mean);
    const double se = std::sqrt(v / (n - 1) / n);
    p.lo = p.mean - tq(n - 1) * se;
    p.hi = p.mean + tq(n - 1) * se;
    return p;
}
const char* verdict(const Paired& p, double practical)
{
    if (p.hi < -practical) return "aero HELPS";
    if (p.lo > practical) return "aero HURTS";
    if (p.hi < 0) return "aero slightly better (below practical threshold)";
    if (p.lo > 0) return "aero slightly worse (below practical threshold)";
    return "no significant difference";
}
}  // namespace

int main(int argc, char** argv)
{
    const std::string out = argc > 1 ? argv[1] : "vertical_bench_out";
    const int seeds = argc > 2 ? std::atoi(argv[2]) : 10;
    std::FILE* fm = std::fopen((out + "/metrics.csv").c_str(), "w");
    std::FILE* fo = std::fopen((out + "/outages.csv").c_str(), "w");
    std::FILE* fs = std::fopen((out + "/summary.md").c_str(), "w");
    if (!fm || !fo || !fs) {
        std::fprintf(stderr, "cannot write to %s\n", out.c_str());
        return 1;
    }
    std::fprintf(fm, "scenario,seed,mode,h_mae,h_rmse,h_p95,h_max,h_bias,v_mae,v_rmse,v_p95,v_max,v_bias,nees_hv,"
                     "w_rmse,nees_w,nis_baro,nis_gnss_alt,nis_gnss_vel,nis_pseudo,pseudo_accepted,pseudo_rejected,"
                     "pseudo_gated,bias_err_final,faults\n");
    std::fprintf(fo, "scenario,seed,mode,length_s,h_end,v_end,h_max,v_max\n");

    // results[scenario][mode] -> per-seed metrics
    std::map<std::string, std::vector<std::vector<Metrics>>> res;
    std::vector<std::string> order;
    for (const gsim::Spec& spec : gsim::standardScenarios()) {
        order.push_back(spec.name);
        auto& r = res[spec.name];
        r.assign(3, {});
        for (int seed = 1; seed <= seeds; ++seed) {
            const gsim::Run run = gsim::Simulator(spec, static_cast<uint64_t>(seed)).run();
            Series series[3];
            for (int mi = 0; mi < 3; ++mi) {
                series[mi] = runMode(run, kModes[mi]);
                const Metrics m = metrics(run, series[mi], kModes[mi] != Mode::Base3);
                r[mi].push_back(m);
                std::fprintf(fm, "%s,%d,%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%u,%u,%u,%.4f,%u\n",
                             spec.name.c_str(), seed, modeName(kModes[mi]), m.h.mae, m.h.rmse, m.h.p95, m.h.max, m.h.bias,
                             m.v.mae, m.v.rmse, m.v.p95, m.v.max, m.v.bias, m.neesHV, m.w.rmse, m.neesW, m.nisBaro,
                             m.nisGnssAlt, m.nisGnssVel, m.nisPseudo, series[mi].pseudoAccepted,
                             series[mi].pseudoRejected, series[mi].pseudoGatedOut, m.biasErrFinal, series[mi].faults);
                for (const auto& o : m.outages)
                    std::fprintf(fo, "%s,%d,%s,%.1f,%.4f,%.4f,%.4f,%.4f\n", spec.name.c_str(), seed,
                                 modeName(kModes[mi]), o.length, o.hEnd, o.vEnd, o.hMax, o.vMax);
            }
            if (seed == 1) {
                std::FILE* ft = std::fopen((out + "/timeseries_" + spec.name + ".csv").c_str(), "w");
                std::fprintf(ft, "t,outage,h_true,v_true,w_true,bias_true,bank_deg,h3,v3,b3,sh3,sv3,h4,v4,w4,h4a,v4a,b4a,w4a,sh4a,sv4a,sw4a\n");
                for (size_t i = 0; i < run.truth.size(); i += 10) {
                    const auto& tr = run.truth[i];
                    const double ts = (tr.t - run.t0Ms) * 1e-3;
                    int outage = 0;
                    for (const auto& w : run.outages) outage |= w.contains(ts) ? 1 : 0;
                    std::fprintf(ft, "%.2f,%d,%.3f,%.3f,%.3f,%.4f,%.2f,%.3f,%.3f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.3f,%.3f,%.3f,%.3f\n",
                                 ts, outage, tr.h - run.h0, tr.v, tr.w, tr.bias, tr.bank * 57.29578,
                                 series[0].h[i], series[0].v[i], series[0].b[i], series[0].sh[i], series[0].sv[i],
                                 series[1].h[i], series[1].v[i], series[1].w[i], series[2].h[i], series[2].v[i],
                                 series[2].b[i], series[2].w[i], series[2].sh[i], series[2].sv[i], series[2].sw[i]);
                }
                std::fclose(ft);
            }
        }
        std::fprintf(stderr, "%-16s done\n", spec.name.c_str());
    }

    // ---------------- summary ----------------
    auto avg = [](const std::vector<Metrics>& v, double Metrics::*, double (*f)(const Metrics&)) {
        double s = 0;
        int n = 0;
        for (const auto& m : v) {
            const double x = f(m);
            if (std::isfinite(x)) { s += x; ++n; }
        }
        return n ? s / n : NAN;
    };
    (void)avg;
    auto mean = [](const std::vector<Metrics>& v, double (*f)(const Metrics&)) {
        double s = 0;
        int n = 0;
        for (const auto& m : v) {
            const double x = f(m);
            if (std::isfinite(x)) { s += x; ++n; }
        }
        return n ? s / n : NAN;
    };
    std::fprintf(fs, "# Vertical estimator benchmark (%d seeds per scenario)\n\n", seeds);
    std::fprintf(fs, "Means over seeds; errors after a 30 s warm-up. h in m, v in m/s. NEES(h,v) consistent ~ 2, NIS ~ 1.\n\n");
    std::fprintf(fs, "| scenario | config | h MAE | h RMSE | h P95 | h max | h bias | v MAE | v RMSE | v P95 | v max | v bias | NEES hv | w RMSE | NEES w | NIS baro | NIS pseudo |\n");
    std::fprintf(fs, "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
    for (const auto& name : order) {
        for (int mi = 0; mi < 3; ++mi) {
            const auto& v = res[name][mi];
            std::fprintf(fs, "| %s | %s | %.2f | %.2f | %.2f | %.2f | %+.2f | %.3f | %.3f | %.3f | %.3f | %+.3f | %.2f | %s | %s | %.2f | %s |\n",
                         name.c_str(), modeName(kModes[mi]), mean(v, [](const Metrics& m) { return m.h.mae; }),
                         mean(v, [](const Metrics& m) { return m.h.rmse; }), mean(v, [](const Metrics& m) { return m.h.p95; }),
                         mean(v, [](const Metrics& m) { return m.h.max; }), mean(v, [](const Metrics& m) { return m.h.bias; }),
                         mean(v, [](const Metrics& m) { return m.v.mae; }), mean(v, [](const Metrics& m) { return m.v.rmse; }),
                         mean(v, [](const Metrics& m) { return m.v.p95; }), mean(v, [](const Metrics& m) { return m.v.max; }),
                         mean(v, [](const Metrics& m) { return m.v.bias; }), mean(v, [](const Metrics& m) { return m.neesHV; }),
                         mi == 0 ? "-" : std::to_string(mean(v, [](const Metrics& m) { return m.w.rmse; })).substr(0, 5).c_str(),
                         mi == 0 ? "-" : std::to_string(mean(v, [](const Metrics& m) { return m.neesW; })).substr(0, 5).c_str(),
                         mean(v, [](const Metrics& m) { return m.nisBaro; }),
                         mi == 2 ? std::to_string(mean(v, [](const Metrics& m) { return m.nisPseudo; })).substr(0, 5).c_str() : "-");
        }
    }
    std::fprintf(fs, "\n## Paired comparison: 4-state aero ON minus 3-state (same data, per seed), 95 %% CI\n\n");
    std::fprintf(fs, "Practical thresholds: 0.05 m altitude RMSE, 0.01 m/s velocity RMSE.\n\n");
    std::fprintf(fs, "| scenario | d h RMSE (m) [95%% CI] | verdict h | d v RMSE (m/s) [95%% CI] | verdict v |\n|---|---|---|---|---|\n");
    for (const auto& name : order) {
        std::vector<double> dh, dv;
        for (int s = 0; s < seeds; ++s) {
            dh.push_back(res[name][2][s].h.rmse - res[name][0][s].h.rmse);
            dv.push_back(res[name][2][s].v.rmse - res[name][0][s].v.rmse);
        }
        const Paired ph = pairedCI(dh), pv = pairedCI(dv);
        std::fprintf(fs, "| %s | %+.3f [%+.3f, %+.3f] | %s | %+.4f [%+.4f, %+.4f] | %s |\n", name.c_str(), ph.mean, ph.lo,
                     ph.hi, verdict(ph, 0.05), pv.mean, pv.lo, pv.hi, verdict(pv, 0.01));
    }
    std::fprintf(fs, "\n## Outages (barometer AND GNSS lost): mean over seeds\n\n");
    std::fprintf(fs, "| scenario | outage | config | h error at end (m) | h max (m) | v error at end (m/s) | v max (m/s) |\n|---|---|---|---|---|---|---|\n");
    for (const auto& name : order) {
        const auto& ov = res[name];
        if (ov.empty() || ov[0].empty() || ov[0][0].outages.empty()) continue;
        const size_t nOut = ov[0][0].outages.size();
        for (size_t k = 0; k < nOut; ++k)
            for (int mi = 0; mi < 3; ++mi) {
                double he = 0, hm = 0, ve = 0, vm = 0;
                for (const auto& m : ov[mi]) {
                    he += m.outages[k].hEnd;
                    hm += m.outages[k].hMax;
                    ve += m.outages[k].vEnd;
                    vm += m.outages[k].vMax;
                }
                const double n = static_cast<double>(ov[mi].size());
                std::fprintf(fs, "| %s | %.0f s (#%zu) | %s | %.2f | %.2f | %.3f | %.3f |\n", name.c_str(),
                             ov[mi][0].outages[k].length, k + 1, modeName(kModes[mi]), he / n, hm / n, ve / n, vm / n);
            }
        // paired: aero on - 3-state, error at the end of each outage
        for (size_t k = 0; k < nOut; ++k) {
            std::vector<double> d;
            for (size_t s2 = 0; s2 < ov[0].size(); ++s2) d.push_back(ov[2][s2].outages[k].hEnd - ov[0][s2].outages[k].hEnd);
            const Paired p = pairedCI(d);
            std::fprintf(fs, "| %s | %.0f s (#%zu) | **paired d h-end (aero on - 3-state)** | %+.2f [%+.2f, %+.2f] | %s | | |\n",
                         name.c_str(), ov[0][0].outages[k].length, k + 1, p.mean, p.lo, p.hi, verdict(p, 0.5));
        }
    }
    std::fclose(fm);
    std::fclose(fo);
    std::fclose(fs);
    std::fprintf(stderr, "wrote %s/{metrics.csv,outages.csv,summary.md,timeseries_*.csv}\n", out.c_str());
    return 0;
}
