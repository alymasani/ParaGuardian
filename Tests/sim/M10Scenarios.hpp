/**
 ******************************************************************************
 * @file    M10Scenarios.hpp
 * @brief   Milestone 10 benchmark scenarios S01-S40 and the sensitivity families
 *          (bank-angle sweep, noise-level sweep, accelerometer-bias sweep).
 *
 * Every sensor-error magnitude here is a PROVISIONAL assumption (data-sheet
 * orders of magnitude and engineering judgement), NOT a measurement of
 * ParaGuardian hardware. Times are absolute simulation seconds; flight starts
 * at fs = groundTime + takeoffTime = 26 s.
 ******************************************************************************
 */
#ifndef PARAGUARDIAN_TESTS_SIM_M10_SCENARIOS_HPP
#define PARAGUARDIAN_TESTS_SIM_M10_SCENARIOS_HPP

#include <cmath>
#include <cstdio>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "sim/M10Simulator.hpp"

namespace m10sim {

/// Piecewise-linear schedule through (t, value) points; value in DEGREES for bank, raw for brake.
inline std::function<double(double)> schedule(std::vector<std::pair<double, double>> pts, bool degrees)
{
    return [pts, degrees](double t) {
        double v;
        if (t <= pts.front().first) v = pts.front().second;
        else if (t >= pts.back().first) v = pts.back().second;
        else {
            v = pts.back().second;
            for (size_t i = 0; i + 1 < pts.size(); ++i)
                if (t >= pts[i].first && t < pts[i + 1].first) {
                    const double a = (t - pts[i].first) / (pts[i + 1].first - pts[i].first);
                    v = pts[i].second + a * (pts[i + 1].second - pts[i].second);
                    break;
                }
        }
        return degrees ? deg(v) : v;
    };
}

/// Sustained turns: list of (start, duration, bank deg); 3 s ramps.
inline std::function<double(double)> turns(const std::vector<std::tuple<double, double, double>>& ts,
                                           std::vector<std::pair<double, double>>* segs = nullptr)
{
    std::vector<std::pair<double, double>> pts{{0, 0}};
    for (const auto& x : ts) {
        const double t0 = std::get<0>(x), d = std::get<1>(x), b = std::get<2>(x);
        pts.emplace_back(t0, 0);
        pts.emplace_back(t0 + 3, b);
        pts.emplace_back(t0 + d - 3, b);
        pts.emplace_back(t0 + d, 0);
        if (segs) segs->emplace_back(t0 + 8, t0 + d - 3);   // steady part (after roll-in + pendulum settling)
    }
    return schedule(pts, true);
}

inline Scenario base(const std::string& id, const std::string& name, const std::string& cat, double flight = 180)
{
    Scenario s;
    s.id = id;
    s.name = name;
    s.category = cat;
    s.flightTime = flight;
    return s;
}

constexpr double FS = 26.0;   ///< flight start (ground 20 s + take-off 6 s)

inline std::vector<Scenario> allScenarios()
{
    std::vector<Scenario> v;
    // ------------------------------------------------------------------ nominal flight
    {
        Scenario s = base("S01", "Stationary initialisation and calibration", "nominal", 120);
        s.groundOnly = true;
        v.push_back(s);
    }
    v.push_back(base("S02", "Straight steady glide", "nominal"));
    {
        Scenario s = base("S03", "Constant climb inside a thermal (35 deg circling)", "nominal", 200);
        s.bankCmd = turns({{FS + 30, 165, 35}}, &s.bankSegments);
        s.thermals.push_back(Thermal3{FS + 33, 3.0, 60});
        v.push_back(s);
    }
    {
        Scenario s = base("S04", "Thermal entry and exit (straight passes)", "nominal", 180);
        s.thermals.push_back(Thermal3{FS + 35, 3.5, 45, 120});
        s.thermals.push_back(Thermal3{FS + 100, 2.5, 35, 110});
        s.downdrafts.push_back(Downdraft3{FS + 60, FS + 80, -1.5});
        v.push_back(s);
    }
    {
        Scenario s = base("S05", "Sustained 25, 30 and 40 deg coordinated turns", "nominal", 260);
        s.bankCmd = turns({{FS + 40, 60, 25}, {FS + 120, 60, 30}, {FS + 195, 60, 40}}, &s.bankSegments);
        v.push_back(s);
    }
    {
        Scenario s = base("S06", "45 and 60 deg banked descending turns", "nominal", 180);
        s.bankCmd = turns({{FS + 40, 45, 45}, {FS + 110, 40, 60}}, &s.bankSegments);
        v.push_back(s);
    }
    {
        Scenario s = base("S07", "Pendulum pilot/harness oscillations (brake pumping, weight shift)", "nominal", 180);
        s.brakeCmd = [](double t) { return (t > FS + 40 && t < FS + 100) ? 0.35 + 0.35 * std::sin(2 * kPi * t / 5.3) : 0.0; };
        s.bankCmd = [](double t) { return (t > FS + 110 && t < FS + 160) ? deg(12) * std::sin(2 * kPi * t / 5.3) : 0.0; };
        s.tauRoll = 0.6;
        s.turbSigma = 0.5;
        v.push_back(s);
    }
    {
        Scenario s = base("S08", "Rapid roll and pitch transitions", "nominal", 150);
        s.bankCmd = [](double t) {
            if (t < FS + 40 || t > FS + 130) return 0.0;
            const int k = static_cast<int>((t - FS - 40) / 4.0);
            return deg(k % 2 == 0 ? 40.0 : -40.0);
        };
        s.brakeCmd = [](double t) {
            if (t < FS + 40 || t > FS + 130) return 0.0;
            return (static_cast<int>((t - FS - 40) / 6.0) % 2 == 0) ? 0.7 : -0.2;
        };
        s.tauRoll = 0.5;
        v.push_back(s);
    }
    {
        Scenario s = base("S09", "Landing flare with rapidly changing vertical acceleration", "nominal", 200);
        s.launchAlt = 1000;
        s.valleyAlt = 920;
        s.landing = true;
        s.flareHeight = 3.5;
        s.evalSettle = 20;
        v.push_back(s);
    }
    {
        Scenario s = base("S10", "Long mixed flight: repeated thermals and glides", "nominal", 600);
        std::vector<std::tuple<double, double, double>> ts;
        for (int i = 0; i < 4; ++i) {
            const double t0 = FS + 40 + i * 140;
            ts.emplace_back(t0, 75, (i % 2 == 0) ? 33 : -30);
            s.thermals.push_back(Thermal3{t0 + 3, 2.5 + 0.3 * i, 55});
            s.thermals.back().tFade = t0 + 70;
            s.downdrafts.push_back(Downdraft3{t0 + 90, t0 + 120, -1.2});
        }
        s.bankCmd = turns(ts, &s.bankSegments);
        v.push_back(s);
    }
    // ------------------------------------------------------------------ sensor errors
    auto mildTurns = [](Scenario& s) { s.bankCmd = turns({{FS + 50, 50, 30}, {FS + 130, 40, -30}}, &s.bankSegments); };
    {
        Scenario s = base("S11", "Constant accelerometer bias (0.25 m/s^2 class)", "sensor");
        s.imu.accelBiasExtra = V3d{0.15, -0.10, 0.25};
        mildTurns(s);
        v.push_back(s);
    }
    {
        Scenario s = base("S12", "Slowly drifting accelerometer bias", "sensor");
        s.imu.accelBiasRamp = V3d{0.0005, 0.0005, 0.0015};
        s.imu.accelBiasRw = 1e-3;
        mildTurns(s);
        v.push_back(s);
    }
    {
        Scenario s = base("S13", "Temperature-dependent IMU bias (20 degC change)", "sensor");
        s.imu.accelTempCoef = 0.005;   // ~0.5 mg/degC (pessimistic data-sheet order)
        s.imu.gyroTempCoef = deg(0.02);
        s.tempDelta = -20;
        s.tempTau = 60;
        mildTurns(s);
        v.push_back(s);
    }
    {
        Scenario s = base("S14", "Gyroscope bias and random walk", "sensor");
        s.imu.gyroBiasExtra = V3d{0.008, -0.006, 0.01};
        s.imu.gyroBiasRw = 2e-4;
        mildTurns(s);
        v.push_back(s);
    }
    {
        Scenario s = base("S15", "Correlated vibration and acceleration noise", "sensor");
        s.imu.vibAccelSigma = 0.8;
        s.imu.vibSineAmp = 1.0;
        s.imu.vibGyroSigma = 0.02;
        s.turbSigma = 0.6;
        mildTurns(s);
        v.push_back(s);
    }
    {
        Scenario s = base("S16", "Accelerometer and gyroscope saturation (low full-scale)", "sensor", 200);
        s.bankCmd = turns({{FS + 40, 40, 60}, {FS + 110, 40, -55}}, &s.bankSegments);
        s.imuSatWindows.push_back(gsim::Window{FS, FS + 200});
        s.satAccelFs = 1.6 * kG;
        s.satGyroFs = deg(30);
        v.push_back(s);
    }
    {
        Scenario s = base("S17", "Barometric white noise (1 m)", "sensor");
        s.baro.noise = 1.0;
        mildTurns(s);
        v.push_back(s);
    }
    {
        Scenario s = base("S18", "Correlated barometer airflow error", "sensor");
        s.baro.airflowSigma = 1.0;
        s.baro.airflowTau = 5.0;
        s.baro.speedCoef = 0.3;
        s.bankCmd = turns({{FS + 40, 40, 40}, {FS + 110, 30, -45}}, &s.bankSegments);
        s.brakeCmd = schedule({{0, 0}, {FS + 150, 0}, {FS + 152, -0.3}, {FS + 170, -0.3}, {FS + 172, 0}}, false);
        v.push_back(s);
    }
    {
        Scenario s = base("S19", "Slow atmospheric pressure drift (2 m/min)", "sensor");
        s.baro.driftRate = 2.0 / 60.0;
        mildTurns(s);
        v.push_back(s);
    }
    {
        Scenario s = base("S20", "Abrupt common-mode barometer offset (+15 m)", "sensor");
        s.baro.stepTime = FS + 90;
        s.baro.stepSize = 15.0;
        v.push_back(s);
    }
    {
        Scenario s = base("S21", "GNSS vertical multipath and outliers", "sensor");
        s.gnss.vSigma = 6.0;
        s.gnss.vTau = 20;
        s.gnss.outlierProb = 0.05;
        mildTurns(s);
        v.push_back(s);
    }
    {
        Scenario s = base("S22", "GNSS velocity errors", "sensor");
        s.gnss.velNoise = 0.4;
        s.gnss.velVNoise = 0.5;
        s.gnss.velBiasSigma = 0.3;
        s.gnss.velOutlierProb = 0.03;
        mildTurns(s);
        v.push_back(s);
    }
    {
        Scenario s = base("S23", "Magnetometer hard/soft-iron disturbance and transient interference", "sensor");
        s.mag.hardIronExtra = V3d{6, -4, 5};
        s.mag.softIronExtra = 0.05;
        s.mag.interference = {gsim::Window{FS + 50, FS + 58}, gsim::Window{FS + 100, FS + 108}, gsim::Window{FS + 150, FS + 158}};
        mildTurns(s);
        v.push_back(s);
    }
    // ------------------------------------------------------------------ outages and timing
    {
        Scenario s = base("S24", "GNSS outages of 5, 10, 30 and 60 s", "outage", 330);
        s.gnssOut = {gsim::Window{FS + 40, FS + 45}, gsim::Window{FS + 80, FS + 90}, gsim::Window{FS + 130, FS + 160},
                     gsim::Window{FS + 210, FS + 270}};
        s.bankCmd = turns({{FS + 135, 20, 30}, {FS + 220, 30, -35}}, &s.bankSegments);
        s.baro.driftRate = 0.01;
        v.push_back(s);
    }
    {
        Scenario s = base("S25", "Barometer outages of 5, 10 and 30 s", "outage", 220);
        s.baroOut = {gsim::Window{FS + 40, FS + 45}, gsim::Window{FS + 80, FS + 90}, gsim::Window{FS + 130, FS + 160}};
        s.bankCmd = turns({{FS + 135, 20, 30}}, &s.bankSegments);
        v.push_back(s);
    }
    {
        Scenario s = base("S26", "Combined GNSS and barometer outages (5, 10, 30 s)", "outage", 220);
        s.baroOut = {gsim::Window{FS + 40, FS + 45}, gsim::Window{FS + 80, FS + 90}, gsim::Window{FS + 130, FS + 160}};
        s.gnssOut = s.baroOut;
        s.bankCmd = turns({{FS + 135, 20, 30}}, &s.bankSegments);
        v.push_back(s);
    }
    {
        Scenario s = base("S27", "IMU data loss and saturation-induced unavailability", "outage", 200);
        s.imuOut = {gsim::Window{FS + 40, FS + 40.2}, gsim::Window{FS + 70, FS + 71}, gsim::Window{FS + 100, FS + 103}};
        s.bankCmd = turns({{FS + 95, 30, 35}, {FS + 140, 30, 60}}, &s.bankSegments);
        s.imuSatWindows.push_back(gsim::Window{FS + 140, FS + 170});
        s.satAccelFs = 1.6 * kG;
        s.satGyroFs = deg(30);
        v.push_back(s);
    }
    {
        Scenario s = base("S28", "Asynchronous sensor rates (baro 37 Hz, mag 33 Hz, GNSS 4 Hz)", "timing");
        s.timing.baroPeriodMs = 27;
        s.timing.baroPhaseMs = 7;
        s.timing.magPeriodMs = 30;
        s.timing.magPhaseMs = 13;
        s.gnss.periodMs = 250;
        mildTurns(s);
        v.push_back(s);
    }
    {
        Scenario s = base("S29", "GNSS delays of 50-250 ms", "timing");
        s.gnss.latencyMin = 0.05;
        s.gnss.latencyMax = 0.25;
        s.bankCmd = turns({{FS + 50, 50, 35}}, &s.bankSegments);
        s.thermals.push_back(Thermal3{FS + 53, 3.0, 55});
        v.push_back(s);
    }
    {
        Scenario s = base("S30", "Timestamp jitter, dropped, duplicated and out-of-order samples; clock wrap", "timing");
        s.timing.imuJitterMs = 3;
        s.timing.dropProb = 0.03;
        s.timing.reorderProb = 0.02;
        s.timing.duplicateProb = 0.02;
        s.timing.clockOffsetMs = 0xFFFFFFFFu - 100000u;   // wraps 100 s into the run
        mildTurns(s);
        v.push_back(s);
    }
    {
        Scenario s = base("S31", "Sensor recovery after prolonged outages (GNSS 120 s, baro 25 s)", "outage", 260);
        s.gnssOut = {gsim::Window{FS + 40, FS + 160}};
        s.baroOut = {gsim::Window{FS + 135, FS + 160}};
        s.baro.driftRate = 0.01;
        s.bankCmd = turns({{FS + 60, 40, 30}, {FS + 120, 30, -30}}, &s.bankSegments);
        v.push_back(s);
    }
    {
        Scenario s = base("S32", "Magnetic interference + GNSS outage + pressure drift", "outage", 240);
        s.mag.interference = {gsim::Window{FS + 60, FS + 90}};
        s.mag.hardIronExtra = V3d{4, 3, -3};
        s.gnssOut = {gsim::Window{FS + 60, FS + 120}};
        s.baro.driftRate = 2.0 / 60.0;
        s.bankCmd = turns({{FS + 70, 40, 35}}, &s.bankSegments);
        v.push_back(s);
    }
    // ------------------------------------------------------------------ ground clearance and safety
    {
        Scenario s = base("S33", "Flat-ground landing approach", "safety", 200);
        s.launchAlt = 1000;
        s.valleyAlt = 900;
        s.landing = true;
        s.evalSettle = 20;
        v.push_back(s);
    }
    {
        Scenario s = base("S34", "Rising and falling terrain", "safety", 200);
        s.launchAlt = 1000;
        s.valleyAlt = 905;
        s.terrainExtra = [](double x, double y) {
            const double a = x * std::cos(deg(30)) + y * std::sin(deg(30));
            return 12.0 * std::sin(2 * kPi * a / 260.0) + 6.0 * std::sin(2 * kPi * a / 90.0);
        };
        s.landing = true;
        s.evalSettle = 20;
        v.push_back(s);
    }
    {
        Scenario s = base("S35", "Steep-bank LiDAR dropout at low altitude", "safety", 200);
        s.launchAlt = 1000;
        s.valleyAlt = 940;
        s.bankCmd = turns({{FS + 35, 25, 45}, {FS + 70, 25, -50}}, &s.bankSegments);
        s.landing = true;
        s.evalSettle = 20;
        v.push_back(s);
    }
    {
        Scenario s = base("S36", "Weak or intermittent LiDAR returns", "safety", 200);
        s.launchAlt = 1000;
        s.valleyAlt = 900;
        s.lidar.maxRange = 22;
        s.lidar.dropoutProb = 0.35;
        s.landing = true;
        s.evalSettle = 20;
        v.push_back(s);
    }
    {
        Scenario s = base("S37", "Unexpected high descent rate (spiral, ~8-10 m/s sink)", "safety", 160);
        s.bankCmd = turns({{FS + 50, 30, 62}}, &s.bankSegments);
        v.push_back(s);
    }
    {
        Scenario s = base("S38", "Benign manoeuvres that must not trigger warnings", "safety", 220);
        s.bankCmd = turns({{FS + 40, 50, 30}, {FS + 110, 40, -35}}, &s.bankSegments);
        s.downdrafts.push_back(Downdraft3{FS + 160, FS + 190, -1.6});
        s.brakeCmd = [](double t) { return (t > FS + 195 && t < FS + 215) ? 0.25 + 0.25 * std::sin(2 * kPi * t / 5.3) : 0.0; };
        v.push_back(s);
    }
    {
        Scenario s = base("S39", "SYNTHETIC severe inertial disturbance (adversarial trace, NOT a collapse model)", "safety", 160);
        s.severeDisturbance = {gsim::Window{FS + 60, FS + 66}};
        s.bankCmd = turns({{FS + 66, 20, 45}}, &s.bankSegments);
        v.push_back(s);
    }
    {
        Scenario s = base("S40", "Mixed worst case: biases, vibration, airflow, drift, multipath, delay, outage, interference", "safety", 260);
        s.imu.accelBiasExtra = V3d{0.1, 0.1, 0.2};
        s.imu.gyroBiasExtra = V3d{0.004, -0.004, 0.005};
        s.imu.vibAccelSigma = 0.5;
        s.imu.vibSineAmp = 0.6;
        s.baro.airflowSigma = 0.8;
        s.baro.speedCoef = 0.3;
        s.baro.driftRate = 1.5 / 60.0;
        s.gnss.vSigma = 5.0;
        s.gnss.outlierProb = 0.03;
        s.gnss.latencyMin = 0.12;
        s.gnss.latencyMax = 0.18;
        s.gnssOut = {gsim::Window{FS + 120, FS + 150}};
        s.mag.interference = {gsim::Window{FS + 80, FS + 95}};
        s.bankCmd = turns({{FS + 40, 60, 40}, {FS + 125, 40, -40}, {FS + 190, 30, 50}}, &s.bankSegments);
        s.thermals.push_back(Thermal3{FS + 43, 3.0, 55});
        s.turbSigma = 0.5;
        v.push_back(s);
    }
    return v;
}

/// Bank-angle sweep: one sustained turn per scenario (for "performance versus bank angle").
inline std::vector<Scenario> bankSweep()
{
    std::vector<Scenario> v;
    for (double b : {10.0, 20.0, 25.0, 30.0, 40.0, 45.0, 50.0, 60.0}) {
        Scenario s = base("SB" + std::to_string(static_cast<int>(b)), "Sustained turn sweep", "sweep", 140);
        s.bankCmd = turns({{FS + 35, 90, b}}, &s.bankSegments);
        v.push_back(s);
    }
    return v;
}

/// Noise-level sweep on representative scenarios: optimistic, nominal, pessimistic.
inline std::vector<Scenario> noiseSweep(const std::vector<Scenario>& all)
{
    std::vector<Scenario> v;
    for (const char* id : {"S02", "S05", "S10"})
        for (const Scenario& s0 : all)
            if (s0.id == id)
                for (int lvl = 0; lvl < 3; ++lvl) {
                    Scenario s = s0;
                    const double k = lvl == 0 ? 0.5 : (lvl == 1 ? 1.0 : 2.5);
                    s.id = s0.id + (lvl == 0 ? "_opt" : (lvl == 1 ? "_nom" : "_pes"));
                    s.category = "noise";
                    s.imu.accelNoise *= k;
                    s.imu.accelBiasSigma *= k;
                    s.imu.gyroNoise *= k;
                    s.imu.gyroBiasSigma *= k;
                    s.imu.accelBiasRw *= k;
                    s.imu.gyroBiasRw *= k;
                    s.baro.noise *= k;
                    s.baro.airflowSigma *= k;
                    s.baro.driftRate *= k;
                    s.gnss.vSigma *= k;
                    s.gnss.hSigma *= k;
                    s.gnss.velNoise *= k;
                    s.gnss.velVNoise *= k;
                    s.mag.noise *= k;
                    s.mag.hardIronSigma *= k;
                    s.turbSigma *= k;
                    if (s0.id == std::string("S10")) s.flightTime = 300;
                    v.push_back(s);
                }
    return v;
}

/// Accelerometer-bias magnitude sweep (vertical body axis), S11 manoeuvres.
inline std::vector<Scenario> biasSweep(const std::vector<Scenario>& all)
{
    std::vector<Scenario> v;
    for (const Scenario& s0 : all)
        if (s0.id == "S11")
            for (double b : {0.0, 0.1, 0.2, 0.4, 0.8}) {
                Scenario s = s0;
                char buf[32];
                std::snprintf(buf, sizeof buf, "BA%03d", static_cast<int>(b * 100));
                s.id = buf;
                s.category = "biassweep";
                s.imu.accelBiasExtra = V3d{0.5 * b, -0.3 * b, b};
                v.push_back(s);
            }
    return v;
}

/// Redundant-sensor comparison (3 IMUs + 2 barometers through the production voter). R00-R03 are fault
/// free copies of S02 / S05 / S09 / S37; RF1-RF4 inject one sensor fault 60 s into S05 (turning flight).
inline std::vector<Scenario> redundantScenarios(const std::vector<Scenario>& all)
{
    std::vector<Scenario> v;
    const char* src[] = {"S02", "S05", "S09", "S37"};
    int k = 0;
    for (const char* id : src) {
        for (const auto& s0 : all)
            if (s0.id == id) {
                Scenario s = s0;
                s.id = "R0" + std::to_string(k++) + "_" + id;
                s.name = "Redundant sensors: " + s0.name;
                s.category = "redundant";
                s.redundantFault = 0;
                v.push_back(s);
            }
    }
    const char* fn[] = {"", "IMU#1 accelerometer step fault (+3 m/s^2 on x and z)", "IMU#2 gyroscope bias step (0.05 rad/s)",
                        "Barometer#0 offset step (+300 Pa, ~25 m)", "IMU#0 NaN output"};
    for (int f = 1; f <= 4; ++f)
        for (const auto& s0 : all)
            if (s0.id == "S05") {
                Scenario s = s0;
                s.id = "RF" + std::to_string(f);
                s.name = std::string("Redundant sensors, ") + fn[f];
                s.category = "redundant";
                s.redundantFault = f;
                s.redundantFaultTime = FS + 60.0;
                v.push_back(s);
            }
    return v;
}

}  // namespace m10sim

#endif  // PARAGUARDIAN_TESTS_SIM_M10_SCENARIOS_HPP
