/**
 ******************************************************************************
 * @file    GliderFlightSimulator.hpp
 * @brief   Independent synthetic paraglider flights with hidden ground truth
 *          and realistic sensor streams (host only; heap / std::function OK).
 *
 * DYNAMICS (3-DoF point mass, air-relative, RK4 at 1 ms, double precision):
 *   V' = -D/m - g sin(gamma)
 *   gamma' = (L cos(phi)/m - g cos(gamma)) / V
 *   psi' = L sin(phi) / (m V cos(gamma))
 *   CL' = (CL_cmd(brake) - CL) / tau_CL        (pitch / brake response lag)
 *   phi' = (phi_cmd - phi) / tau_phi           (roll response)
 *   x' = V cos(gamma) cos(psi), y' = V cos(gamma) sin(psi)
 *   z' = V sin(gamma) + w_air(x, y, t)
 *   L = 1/2 rho V^2 S CL,  D = 1/2 rho V^2 S (CD0 + k CL^2 + CD_brake brake)
 * The estimator never sees any of this: it has a kinematic model plus, in the
 * experimental mode, a bank-only sink polar that ignores brake, speed and the
 * pitch/brake transients. The truth deliberately violates its assumptions.
 *
 * AIR MASS: spatial Gaussian thermals (centre placed under the pilot's turn
 * circle when the thermal is entered), time-windowed downdrafts with smooth
 * edges, and smooth (second-order Gauss-Markov) turbulence.
 *
 * SENSORS (events in time order; the estimator only receives these):
 *   accel 100 Hz:  a_true + bias(t) (constant + random walk) + white noise
 *                  + attitude-error leakage of the centripetal acceleration
 *                  (delta(t) Gauss-Markov, larger in turns) - g delta^2 / 2
 *   baro 50 Hz:    h + weather drift + correlated airflow error + white noise
 *   GNSS 5 Hz:     MSL height (offset 1250 m) + correlated + white error, vAcc;
 *                  vertical velocity + noise, sAcc
 *   attitude 50 Hz: bank estimate (truth + attitude error + noise), airborne
 *   outage windows per sensor
 * Truth is recorded every 10 ms in a SEPARATE vector.
 ******************************************************************************
 */
#ifndef PARAGUARDIAN_TESTS_SIM_GLIDER_FLIGHT_SIMULATOR_HPP
#define PARAGUARDIAN_TESTS_SIM_GLIDER_FLIGHT_SIMULATOR_HPP

#include <cmath>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace gsim {

constexpr double kG = 9.80665;
constexpr double kPi = 3.14159265358979323846;
inline double deg(double d) { return d * kPi / 180.0; }

class Rng {
public:
    explicit Rng(uint64_t seed) : s_(seed * 0x9E3779B97F4A7C15ull + 0x1234567ull) { for (int i = 0; i < 8; ++i) next(); }
    uint64_t next()
    {
        s_ ^= s_ << 13;
        s_ ^= s_ >> 7;
        s_ ^= s_ << 17;
        return s_;
    }
    double uniform() { return (static_cast<double>(next() >> 11) + 0.5) * (1.0 / 9007199254740992.0); }
    double gauss()
    {
        if (have_) {
            have_ = false;
            return spare_;
        }
        const double u1 = uniform(), u2 = uniform();
        const double r = std::sqrt(-2.0 * std::log(u1));
        spare_ = r * std::sin(2 * kPi * u2);
        have_ = true;
        return r * std::cos(2 * kPi * u2);
    }

private:
    uint64_t s_;
    bool have_ = false;
    double spare_ = 0.0;
};

struct GaussMarkov {
    double sigma = 0.0, tau = 1.0, x = 0.0;
    double step(Rng& r, double dt)
    {
        if (sigma <= 0.0) return x = 0.0;
        const double phi = std::exp(-dt / tau);
        x = phi * x + sigma * std::sqrt(1.0 - phi * phi) * r.gauss();
        return x;
    }
};

struct Window {
    double t0, t1;
    bool contains(double t) const { return t >= t0 && t < t1; }
};

struct Thermal {
    double tEnter;      ///< the centre is placed under the turn circle at this time
    double wCore;       ///< m/s at the core
    double radius;      ///< Gaussian radius (m)
    double tFade = 1e9; ///< thermal dies (smoothly over 10 s) from this time
};

struct Downdraft {
    double t0, t1, w;   ///< w < 0, smooth 5 s edges
};

struct Spec {
    std::string name;
    double duration = 240.0;
    // pilot inputs (truth)
    std::function<double(double)> bankDeg = [](double) { return 0.0; };
    std::function<double(double)> brake = [](double) { return 0.0; };
    // air mass
    std::vector<Thermal> thermals;
    std::vector<Downdraft> downdrafts;
    double turbSigma = 0.15, turbTau = 3.0;
    // accelerometer (vertical, after gravity compensation)
    double accelBias = 0.08, accelBiasWalk = 0.002, accelNoise = 0.15;
    double attErrStraightDeg = 0.7, attErrTurnDeg = 2.0, attErrTau = 8.0;
    std::vector<Window> accelOut;
    // barometer
    double baroNoise = 0.25, baroDrift_mps = 0.005, baroAirflowSigma = 0.3, baroAirflowTau = 10.0;
    std::vector<Window> baroOut;
    // GNSS
    double gnssAltNoise = 1.5, gnssAltCorrSigma = 2.0, gnssAltCorrTau = 60.0;
    double gnssVelNoise = 0.15, gnssVelCorrSigma = 0.05;
    double gnssReportedVAcc = 3.0, gnssReportedSAcc = 0.25;
    std::vector<Window> gnssOut;
    // attitude output
    double bankNoiseDeg = 1.0;
    // glider
    double mass = 100.0, area = 25.0, rho = 1.11, cd0 = 0.03, kInd = 0.0912, cdBrake = 0.05;
    double clTrim = 0.643, clBrakeGain = 0.36, tauCl = 1.0, tauPhi = 1.5;
    double h0 = 800.0;
};

enum class Kind : uint8_t { Accel, Baro, GnssAlt, GnssVel, Attitude };

struct Event {
    Kind kind;
    uint32_t t;
    float a, b;         ///< value, sigma / bank
    bool valid;
    bool airborne;
};

struct Truth {
    uint32_t t;
    double h, v, a, w, bias, bank, airRelV;
};

struct Run {
    std::string name;
    uint32_t t0Ms;
    double h0;                    ///< barometric frame origin (true altitude at start)
    std::vector<Event> sensors;   ///< what the estimator may use
    std::vector<Truth> truth;     ///< hidden ground truth (10 ms)
    std::vector<Window> outages;  ///< windows where BOTH baro and GNSS are out (for reporting)
};

inline bool inAny(const std::vector<Window>& w, double t)
{
    for (const auto& x : w)
        if (x.contains(t)) return true;
    return false;
}

class Simulator {
public:
    Simulator(const Spec& s, uint64_t seed) : s_(s), r_(seed) {}

    Run run(uint32_t t0Ms = 1000000u)
    {
        Run out;
        out.name = s_.name;
        out.t0Ms = t0Ms;
        out.h0 = s_.h0;
        // trim equilibrium
        st_.cl = s_.clTrim;
        const double cd = s_.cd0 + s_.kInd * st_.cl * st_.cl;
        st_.gamma = -std::atan(cd / st_.cl);
        st_.V = std::sqrt(2 * s_.mass * kG * std::cos(st_.gamma) / (s_.rho * s_.area * st_.cl));
        st_.psi = 0.0;
        st_.phi = deg(s_.bankDeg(0.0));
        st_.x = st_.y = 0.0;
        st_.z = s_.h0;
        prev_ = st_;
        thermalCx_.assign(s_.thermals.size(), 1e12);
        thermalCy_.assign(s_.thermals.size(), 1e12);
        turb1_ = GaussMarkov{s_.turbSigma, s_.turbTau, 0.0};
        att_ = GaussMarkov{1.0, s_.attErrTau, 0.0};
        airflow_ = GaussMarkov{s_.baroAirflowSigma, s_.baroAirflowTau, 0.0};
        gAlt_ = GaussMarkov{s_.gnssAltCorrSigma, s_.gnssAltCorrTau, 0.0};
        gVel_ = GaussMarkov{s_.gnssVelCorrSigma, 20.0, 0.0};
        bias_ = s_.accelBias;
        const double dt = 0.001;
        const int steps = static_cast<int>(s_.duration * 1000.0);
        double vzPrev = vz(0.0), vzPrev2 = vzPrev;
        for (int k = 0; k <= steps; ++k) {
            const double t = k * dt;
            placeThermals(t);
            const double vzNow = vz(t);
            // central difference for the acceleration at t - 1 ms; use backward at k = 0
            const double aTrue = k >= 2 ? (vzNow - vzPrev2) / (2 * dt) : 0.0;
            emit(out, t - dt, k >= 1 ? aTrue : 0.0, vzPrev, t0Ms, k);   // uses prev_ = state at t - dt
            vzPrev2 = vzPrev;
            vzPrev = vzNow;
            prev_ = st_;
            stepDynamics(t, dt);
            turbStep(dt);
        }
        for (const auto& b : s_.baroOut)
            for (const auto& g : s_.gnssOut) {
                const double a = std::fmax(b.t0, g.t0), e = std::fmin(b.t1, g.t1);
                if (e > a) out.outages.push_back(Window{a, e});
            }
        return out;
    }

private:
    struct State {
        double V, gamma, psi, cl, phi, x, y, z;
    };

    double airMass(double x, double y, double t) const
    {
        double w = turb2_;
        for (size_t i = 0; i < s_.thermals.size(); ++i) {
            if (thermalCx_[i] > 1e11) continue;
            const Thermal& th = s_.thermals[i];
            const double dx = x - thermalCx_[i], dy = y - thermalCy_[i];
            double fade = 1.0;
            // a thermal is entered gradually (8 s), never as a step: a step in w would put an
            // unphysical ~1000 m/s^2 spike into the true acceleration
            if (t < th.tEnter + 8.0) fade = 0.5 * (1 - std::cos(kPi * std::fmax(0.0, t - th.tEnter) / 8.0));
            if (t > th.tFade) fade = t > th.tFade + 10 ? 0.0 : 0.5 * (1 + std::cos(kPi * (t - th.tFade) / 10));
            w += fade * th.wCore * std::exp(-(dx * dx + dy * dy) / (th.radius * th.radius));
        }
        for (const auto& d : s_.downdrafts) {
            double f = 0.0;
            if (t >= d.t0 && t <= d.t1) {
                f = 1.0;
                if (t < d.t0 + 5) f = 0.5 * (1 - std::cos(kPi * (t - d.t0) / 5));
                if (t > d.t1 - 5) f = 0.5 * (1 - std::cos(kPi * (d.t1 - t) / 5));
            }
            w += f * d.w;
        }
        return w;
    }

    double vz(double t) const { return st_.V * std::sin(st_.gamma) + airMass(st_.x, st_.y, t); }

    void placeThermals(double t)
    {
        for (size_t i = 0; i < s_.thermals.size(); ++i) {
            if (thermalCx_[i] < 1e11 || t < s_.thermals[i].tEnter) continue;
            const double phiCmd = deg(s_.bankDeg(t + 5.0));
            const double tp = std::tan(std::fabs(phiCmd) < deg(5) ? deg(30) : std::fabs(phiCmd));
            const double r = st_.V * st_.V / (kG * tp);
            const double side = phiCmd >= 0 ? 1.0 : -1.0;   // positive bank turns toward +psi (left normal)
            thermalCx_[i] = st_.x - side * r * std::sin(st_.psi);
            thermalCy_[i] = st_.y + side * r * std::cos(st_.psi);
        }
    }

    State deriv(const State& s, double t) const
    {
        const double brake = s_.brake(t);
        const double clCmd = s_.clTrim + s_.clBrakeGain * brake;
        const double q = 0.5 * s_.rho * s.V * s.V * s_.area;
        const double L = q * s.cl;
        const double D = q * (s_.cd0 + s_.kInd * s.cl * s.cl + s_.cdBrake * brake);
        State d{};
        d.V = -D / s_.mass - kG * std::sin(s.gamma);
        d.gamma = (L * std::cos(s.phi) / s_.mass - kG * std::cos(s.gamma)) / s.V;
        d.psi = L * std::sin(s.phi) / (s_.mass * s.V * std::cos(s.gamma));
        d.cl = (clCmd - s.cl) / s_.tauCl;
        d.phi = (deg(s_.bankDeg(t)) - s.phi) / s_.tauPhi;
        d.x = s.V * std::cos(s.gamma) * std::cos(s.psi);
        d.y = s.V * std::cos(s.gamma) * std::sin(s.psi);
        d.z = s.V * std::sin(s.gamma) + airMass(s.x, s.y, t);
        return d;
    }

    static State axpy(const State& a, const State& d, double h)
    {
        return State{a.V + h * d.V, a.gamma + h * d.gamma, a.psi + h * d.psi, a.cl + h * d.cl,
                     a.phi + h * d.phi, a.x + h * d.x, a.y + h * d.y, a.z + h * d.z};
    }

    void stepDynamics(double t, double dt)
    {
        const State k1 = deriv(st_, t);
        const State k2 = deriv(axpy(st_, k1, dt / 2), t + dt / 2);
        const State k3 = deriv(axpy(st_, k2, dt / 2), t + dt / 2);
        const State k4 = deriv(axpy(st_, k3, dt), t + dt);
        st_ = State{st_.V + dt / 6 * (k1.V + 2 * k2.V + 2 * k3.V + k4.V),
                    st_.gamma + dt / 6 * (k1.gamma + 2 * k2.gamma + 2 * k3.gamma + k4.gamma),
                    st_.psi + dt / 6 * (k1.psi + 2 * k2.psi + 2 * k3.psi + k4.psi),
                    st_.cl + dt / 6 * (k1.cl + 2 * k2.cl + 2 * k3.cl + k4.cl),
                    st_.phi + dt / 6 * (k1.phi + 2 * k2.phi + 2 * k3.phi + k4.phi),
                    st_.x + dt / 6 * (k1.x + 2 * k2.x + 2 * k3.x + k4.x),
                    st_.y + dt / 6 * (k1.y + 2 * k2.y + 2 * k3.y + k4.y),
                    st_.z + dt / 6 * (k1.z + 2 * k2.z + 2 * k3.z + k4.z)};
    }

    /// Smooth turbulence: Gauss-Markov driven, then first-order smoothed (tau 0.7 s).
    void turbStep(double dt)
    {
        turb1_.step(r_, dt);
        const double a = std::exp(-dt / 0.7);
        turb2_ = a * turb2_ + (1 - a) * turb1_.x;
    }

    void emit(Run& out, double t, double aTrue, double vzTrue, uint32_t t0Ms, int k)
    {
        if (k < 1) return;
        const uint32_t ms = t0Ms + static_cast<uint32_t>(std::lround(t * 1000.0));
        const int msi = static_cast<int>(std::lround(t * 1000.0));
        const State& st = prev_;   // the state at the stamped time t
        // attitude error grows with bank (Madgwick turn behaviour)
        const double attSigma = deg(s_.attErrStraightDeg +
                                    (s_.attErrTurnDeg - s_.attErrStraightDeg) * std::fmin(1.0, std::fabs(st.phi) / deg(35)));
        if (msi % 10 == 0) {
            att_.step(r_, 0.01);
            bias_ += s_.accelBiasWalk * std::sqrt(0.01) * r_.gauss();
            airflow_.step(r_, 0.01);
            const double delta = attSigma * att_.x;
            const double horiz = kG * std::tan(std::fabs(st.phi));   // level-turn centripetal acceleration
            const double leak = horiz * delta - kG * delta * delta * 0.5;
            const double am = aTrue + bias_ + leak + s_.accelNoise * r_.gauss();
            out.sensors.push_back(Event{Kind::Accel, ms, static_cast<float>(am), 0.0f, !inAny(s_.accelOut, t), true});
            const double w = airMass(st.x, st.y, t);
            out.truth.push_back(Truth{ms, st.z, vzTrue, aTrue, w, bias_, st.phi, vzTrue - w});
        }
        if (msi % 20 == 5) {
            const double hb = st.z + s_.baroDrift_mps * t + airflow_.x + s_.baroNoise * r_.gauss();
            out.sensors.push_back(Event{Kind::Baro, ms, static_cast<float>(hb - s_.h0), 0.0f, !inAny(s_.baroOut, t), true});
            const double bank = st.phi + attSigma * att_.x + deg(s_.bankNoiseDeg) * r_.gauss();
            out.sensors.push_back(Event{Kind::Attitude, ms, static_cast<float>(bank), 0.0f, true, true});
        }
        if (msi % 200 == 37) {
            gAlt_.step(r_, 0.2);
            gVel_.step(r_, 0.2);
            const bool ok = !inAny(s_.gnssOut, t);
            const double alt = st.z + 1250.0 + gAlt_.x + s_.gnssAltNoise * r_.gauss();
            out.sensors.push_back(Event{Kind::GnssAlt, ms, static_cast<float>(alt),
                                        static_cast<float>(s_.gnssReportedVAcc), ok, true});
            const double v = vzTrue + gVel_.x + s_.gnssVelNoise * r_.gauss();
            out.sensors.push_back(Event{Kind::GnssVel, ms, static_cast<float>(v),
                                        static_cast<float>(s_.gnssReportedSAcc), ok, true});
        }
    }

    Spec s_;
    Rng r_;
    State st_{};
    State prev_{};
    std::vector<double> thermalCx_, thermalCy_;
    GaussMarkov turb1_, att_, airflow_, gAlt_, gVel_;
    double turb2_ = 0.0;
    double bias_ = 0.0;
};

}  // namespace gsim

#endif  // PARAGUARDIAN_TESTS_SIM_GLIDER_FLIGHT_SIMULATOR_HPP
