/**
 ******************************************************************************
 * @file    GliderScenarios.hpp
 * @brief   The synthetic flight scenarios used by test_kinematic_vertical.cpp
 *          and Tools/vertical_bench (one definition for both).
 ******************************************************************************
 */
#ifndef PARAGUARDIAN_TESTS_SIM_GLIDER_SCENARIOS_HPP
#define PARAGUARDIAN_TESTS_SIM_GLIDER_SCENARIOS_HPP

#include <vector>

#include "sim/GliderFlightSimulator.hpp"

namespace gsim {

/// Smooth transition helper for pilot inputs: value a until t0, b after t0 + T.
inline double ramp(double t, double t0, double T, double a, double b)
{
    if (t <= t0) return a;
    if (t >= t0 + T) return b;
    const double x = (t - t0) / T;
    return a + (b - a) * (3 * x * x - 2 * x * x * x);
}

inline Spec steadyGlide()
{
    Spec s;
    s.name = "steady_glide";
    return s;
}

inline Spec thermal()
{
    Spec s;
    s.name = "thermal";
    s.bankDeg = [](double t) { return t < 60 ? 0.0 : (t < 180 ? ramp(t, 60, 3, 0, 35) : ramp(t, 180, 3, 35, 0)); };
    s.thermals.push_back(Thermal{58.0, 3.2, 70.0, 175.0});
    return s;
}

inline Spec downdraft()
{
    Spec s;
    s.name = "downdraft";
    s.downdrafts.push_back(Downdraft{80.0, 160.0, -2.5});
    return s;
}

inline Spec turns()
{
    Spec s;
    s.name = "turns";
    s.bankDeg = [](double t) {
        if (t < 40) return 0.0;
        const double ph = std::fmod(t - 40, 60.0);
        if (ph < 20) return ramp(ph, 0, 3, 0, 40);
        if (ph < 30) return ramp(ph, 20, 3, 40, 0);
        if (ph < 50) return ramp(ph, 30, 3, 0, -40);
        return ramp(ph, 50, 3, -40, 0);
    };
    return s;
}

inline Spec brakeChanges()
{
    Spec s;
    s.name = "brake_changes";
    s.brake = [](double t) {
        if (t < 60) return 0.0;
        if (t < 120) return ramp(t, 60, 2, 0, 0.6);
        if (t < 170) return ramp(t, 120, 2, 0.6, 1.0);
        return ramp(t, 170, 2, 1.0, 0.0);
    };
    return s;
}

inline Spec imuBias()
{
    Spec s = turns();
    s.name = "imu_bias";
    s.accelBias = 0.30;
    s.accelBiasWalk = 0.01;
    return s;
}

inline Spec attitudeError()
{
    Spec s = turns();
    s.name = "attitude_error";
    s.attErrStraightDeg = 2.0;
    s.attErrTurnDeg = 6.0;
    return s;
}

inline Spec baroDrift()
{
    Spec s = thermal();
    s.name = "baro_drift";
    s.baroDrift_mps = 0.05;   // 3 m / min (fast weather change)
    s.baroAirflowSigma = 1.0;
    return s;
}

inline Spec gnssNoise()
{
    Spec s = thermal();
    s.name = "gnss_noise";
    s.gnssAltNoise = 5.0;
    s.gnssAltCorrSigma = 5.0;
    s.gnssVelNoise = 0.4;
    s.gnssReportedVAcc = 7.0;
    s.gnssReportedSAcc = 0.5;
    return s;
}

/// Baro + GNSS outages of 5, 10 and 30 s during varied flight (+ short IMU gaps).
inline Spec outages()
{
    Spec s;
    s.name = "outages";
    s.duration = 260.0;
    s.bankDeg = [](double t) {
        if (t >= 120 && t < 200) return t < 197 ? ramp(t, 120, 3, 0, 35) : ramp(t, 197, 3, 35, 0);
        return 0.0;
    };
    s.thermals.push_back(Thermal{118.0, 2.8, 70.0, 210.0});
    s.downdrafts.push_back(Downdraft{40.0, 75.0, -2.0});
    s.brake = [](double t) { return t > 215 && t < 245 ? 0.7 : 0.0; };
    s.baroOut = {Window{60, 65}, Window{100, 110}, Window{150, 180}, Window{225, 235}};
    s.gnssOut = s.baroOut;
    s.accelOut = {Window{205, 205.3}};
    return s;
}

/// Adversarial for the polar: straight flight, brakes held (sink > polar), released DURING a 30 s outage.
inline Spec outageBrakeRelease()
{
    Spec s;
    s.name = "outage_brake_release";
    s.brake = [](double t) { return t < 50 ? 0.0 : (t < 110 ? ramp(t, 50, 2, 0, 0.9) : ramp(t, 110, 2, 0.9, 0)); };
    s.baroOut = {Window{100, 130}};
    s.gnssOut = s.baroOut;
    return s;
}

/// Adversarial for the air-mass state: a downdraft starts DURING a 30 s outage (w changes unseen).
inline Spec outageAirmassChange()
{
    Spec s;
    s.name = "outage_airmass_change";
    s.downdrafts.push_back(Downdraft{82.0, 160.0, -2.5});
    s.baroOut = {Window{75, 105}};
    s.gnssOut = s.baroOut;
    return s;
}

inline Spec mixed()
{
    Spec s = thermal();
    s.name = "mixed";
    s.duration = 300.0;
    s.downdrafts.push_back(Downdraft{200.0, 240.0, -2.0});
    s.brake = [](double t) { return t > 250 && t < 280 ? 0.8 : 0.0; };
    s.accelBias = 0.15;
    s.baroDrift_mps = 0.02;
    s.attErrTurnDeg = 3.0;
    s.gnssOut = {Window{100, 130}};
    return s;
}

inline std::vector<Spec> standardScenarios()
{
    return {steadyGlide(), thermal(), downdraft(), turns(), brakeChanges(), imuBias(),
            attitudeError(), baroDrift(), gnssNoise(), outages(), outageBrakeRelease(), outageAirmassChange(),
            mixed()};
}

}  // namespace gsim

#endif  // PARAGUARDIAN_TESTS_SIM_GLIDER_SCENARIOS_HPP
