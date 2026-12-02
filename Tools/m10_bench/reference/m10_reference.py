#!/usr/bin/env python3
"""
Milestone 10 independent numerical reference (NumPy / SciPy).

Written from Docs/M10_ESTIMATOR_MATHEMATICS.md, NOT from the C++ source, so that an
error in the C++ code and an error in this file are unlikely to coincide. Checks:

  1. Candidate C closed-form discretisation (F, Q incl. the bias cross terms) against
     scipy.linalg.expm Van Loan, for several dt, with and without an input.
  2. Candidate C full filter: an independent NumPy implementation replays the C++
     reference trace (m10_bench reftrace) event by event; state and covariance must
     agree to round-off.
  3. Candidates D/E: the analytic error-state Jacobian F(R, f, w) (from the mathematics
     document) against a numerical Jacobian of an independent strapdown integrator,
     and the second-order transition / trapezoidal Qd against Van Loan.
  4. Observability: rank of the LKF observability matrix per sensor set, and of the
     15-state ESKF linearised along straight-and-level flight vs a coordinated turn
     (yaw and horizontal accelerometer bias observability depend on manoeuvring).

Usage:  python3 m10_reference.py <reftrace.csv> <out.json>
"""
import json
import sys

import numpy as np
from scipy.linalg import expm

G = 9.80665
f32 = lambda x: float(np.float32(x))  # noqa: E731  (C++ config fields are float)


# ----------------------------------------------------------------------------- generic
def van_loan(F, Qc, dt):
    n = F.shape[0]
    M = np.zeros((2 * n, 2 * n))
    M[:n, :n] = -F * dt
    M[:n, n:] = Qc * dt
    M[n:, n:] = F.T * dt
    E = expm(M)
    Phi = E[n:, n:].T
    return Phi, Phi @ E[:n, n:]


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def qexp(r):
    a = np.linalg.norm(r)
    if a < 1e-12:
        return np.array([1.0, *(0.5 * r)]) / np.linalg.norm([1.0, *(0.5 * r)])
    return np.array([np.cos(a / 2), *(np.sin(a / 2) * r / a)])


def qlog(q):
    q = q / np.linalg.norm(q)
    if q[0] < 0:
        q = -q
    s = np.linalg.norm(q[1:])
    if s < 1e-12:
        return 2 * q[1:]
    return 2 * np.arctan2(s, q[0]) * q[1:] / s


def qtoR(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


# ----------------------------------------------------------------------------- 1. C discretisation
LKF = dict(qa=f32(0.05), qNoInput=f32(2.0), qba=f32(1e-5), qbp=f32(2.5e-5), baroVar=f32(np.float32(0.7) * np.float32(0.7)),
           baroGate=16.0, rejectRecovery=25, gnssHMin=20.0, gnssVMin=f32(0.15), gnssGate=16.0, alignFixes=10,
           alignMaxSigma=2.0, alignMinSigma=3.0, initV=2.0, initBaVar=f32(np.float32(0.3) * np.float32(0.3)), inputMaxAge=60, maxStep=50)


def lkf_closed_form(dt, with_input, aligned, c=LKF):
    F = np.eye(4)
    Q = np.zeros((4, 4))
    F[0, 1] = dt
    if with_input:
        F[0, 2] = -dt ** 2 / 2
        F[1, 2] = -dt
    qa = c['qa'] if with_input else c['qNoInput']
    Q[0, 0] += qa * dt ** 3 / 3
    Q[0, 1] += qa * dt ** 2 / 2
    Q[1, 0] += qa * dt ** 2 / 2
    Q[1, 1] += qa * dt
    qb = c['qba']
    if with_input:
        Q[0, 0] += qb * dt ** 5 / 20
        Q[0, 1] += qb * dt ** 4 / 8
        Q[1, 0] += qb * dt ** 4 / 8
        Q[1, 1] += qb * dt ** 3 / 3
        Q[0, 2] += -qb * dt ** 3 / 6
        Q[2, 0] += -qb * dt ** 3 / 6
        Q[1, 2] += -qb * dt ** 2 / 2
        Q[2, 1] += -qb * dt ** 2 / 2
    Q[2, 2] += qb * dt
    if aligned:
        Q[3, 3] += c['qbp'] * dt
    return F, Q


def check_lkf_discretisation():
    worst_F = worst_Q = 0.0
    for wi in (False, True):
        for al in (False, True):
            Fc = np.zeros((4, 4))
            Fc[0, 1] = 1
            if wi:
                Fc[1, 2] = -1
            Qc = np.diag([0.0, LKF['qa'] if wi else LKF['qNoInput'], LKF['qba'], LKF['qbp'] if al else 0.0])
            for dt in (0.001, 0.01, 0.0137, 0.05, 0.25, 1.0):
                F, Q = lkf_closed_form(dt, wi, al)
                Fv, Qv = van_loan(Fc, Qc, dt)
                worst_F = max(worst_F, np.abs(F - Fv).max())
                worst_Q = max(worst_Q, (np.abs(Q - Qv).max()) / max(1e-30, np.abs(Qv).max()))
    return dict(max_abs_F_err=worst_F, max_rel_Q_err=worst_Q, passed=bool(worst_F < 1e-12 and worst_Q < 1e-9))


# ----------------------------------------------------------------------------- 2. C replay
class RefLkf:
    """Independent NumPy implementation of candidate C (mathematics document section 3)."""

    def __init__(self, c=LKF):
        self.c = c
        self.init = False
        self.aligned = False
        self.href = 0.0
        self.have_u = False
        self.u = 0.0
        self.u_ms = 0
        self.tf = 0
        self.reject_run = 0
        self.res = []
        self.acc_sum = 0.0

    def _joseph(self, H, z, R):
        nu = z - H @ self.x
        S = H @ self.P @ H + R
        K = self.P @ H / S
        A = np.eye(4) - np.outer(K, H)
        self.P = A @ self.P @ A.T + np.outer(K, K) * R
        self.P = 0.5 * (self.P + self.P.T)
        self.x = self.x + K * nu
        if not self.aligned:
            self.x[3] = 0.0

    def _update(self, H, z, R, gate, recovery):
        nu = z - H @ self.x
        S = H @ self.P @ H + R
        nis = nu * nu / S
        out = 1
        if nis > gate:
            if not recovery:
                return 3
            self.reject_run += 1
            if self.reject_run < self.c['rejectRecovery']:
                return 3
            self.P[0, 0] += nu * nu
            out = 2
        if recovery:
            self.reject_run = 0
        self._joseph(H, z, R)
        return out

    def _predict(self, t):
        while t > self.tf:
            step = min(t - self.tf, self.c['maxStep'])
            fresh = self.have_u and max(0, self.tf - self.u_ms) <= self.c['inputMaxAge']
            dt = step * 1e-3
            F, Q = lkf_closed_form(dt, fresh, self.aligned)
            u = self.u if fresh else 0.0
            ba = self.x[2] if fresh else 0.0
            x = self.x.copy()
            x[0] = self.x[0] + self.x[1] * dt + (u - ba) * dt * dt / 2
            x[1] = self.x[1] + (u - ba) * dt
            self.x = x
            self.P = F @ self.P @ F.T + Q
            self.P = 0.5 * (self.P + self.P.T)
            self.tf += step

    def event(self, typ, t, v0, v2, w0, w2):
        c = self.c
        if self.init:
            self._predict(t)
        if typ == 1:  # vertical acceleration input
            self.u = v0
            self.u_ms = self.tf if (self.init and t < self.tf) else t
            self.have_u = True
            return 0
        if typ == 2:  # baro
            if not self.init:
                self.x = np.array([v0, 0.0, 0.0, 0.0])
                self.P = np.diag([c['baroVar'], c['initV'] ** 2, c['initBaVar'], 0.0])
                self.tf = t
                self.init = True
                return 6
            H = np.array([1.0, 0, 0, 1.0 if self.aligned else 0.0])
            return self._update(H, v0 + self.href, c['baroVar'], c['baroGate'], True)
        if typ == 3:  # GNSS height
            if not self.init:
                return 5
            if not self.aligned:
                if np.sqrt(self.P[0, 0]) <= c['alignMaxSigma']:
                    self.res.append(v2 - self.x[0])
                    self.acc_sum += w2
                    if len(self.res) >= c['alignFixes']:
                        self.href = float(np.median(self.res))
                        sa = max(self.acc_sum / len(self.res), c['alignMinSigma'])
                        self.x[0] += self.href
                        self.aligned = True
                        self.P[3, 3] = sa * sa
                        self.P[0, 0] += sa * sa
                        self.P[0, 3] = self.P[3, 0] = -sa * sa
                return 5
            s = max(w2, c['gnssHMin'])
            return self._update(np.array([1.0, 0, 0, 0]), v2, s * s, c['gnssGate'], False)
        if typ == 4:  # GNSS vertical velocity
            if not self.init:
                return 5
            s = max(w0, c['gnssVMin'])
            return self._update(np.array([0, 1.0, 0, 0]), v2, s * s, c['gnssGate'], False)
        return 5


def check_lkf_replay(path):
    import csv
    ref = RefLkf()
    worst_x = worst_P = 0.0
    mismatched_outcomes = 0
    n = 0
    with open(path) as fh:
        for row in csv.DictReader(fh):
            typ = int(row['type'])
            out = ref.event(typ, int(row['t']), *(f32(row[k]) for k in ('v0', 'v2', 'w0', 'w2')))  # events are float32
            if not ref.init:
                continue
            if out != int(row['outcome']):
                mismatched_outcomes += 1
            x = np.array([float(row[k]) for k in ('h', 'v', 'ba', 'bp')])
            P = np.array([[float(row[f'P{i}{j}']) for j in range(4)] for i in range(4)])
            sc = np.maximum(1.0, np.abs(x))
            worst_x = max(worst_x, float(np.max(np.abs(x - ref.x) / sc)))
            worst_P = max(worst_P, float(np.max(np.abs(P - ref.P)) / max(1e-12, np.abs(P).max())))
            n += 1
    return dict(events=n, max_rel_state_err=worst_x, max_rel_cov_err=worst_P, outcome_mismatches=mismatched_outcomes,
                aligned=bool(ref.aligned),
                passed=bool(worst_x < 1e-6 and worst_P < 1e-6 and mismatched_outcomes == 0 and ref.aligned))


# ----------------------------------------------------------------------------- 3. ESKF Jacobian / Qd
def eskf_F(R, f, w):
    F = np.zeros((15, 15))
    F[0:3, 3:6] = np.eye(3)
    F[3:6, 6:9] = -R @ skew(f)
    F[3:6, 9:12] = -R
    F[6:9, 6:9] = -skew(w)
    F[6:9, 12:15] = -np.eye(3)
    return F


def strapdown(s, fm, wm, dt):
    p, v, q, ba, bg = s
    w = wm - bg
    f = fm - ba
    qm = qmul(q, qexp(w * dt / 2))
    q1 = qmul(q, qexp(w * dt))
    q1 /= np.linalg.norm(q1)
    a = qtoR(qm) @ f + np.array([0, 0, -G])
    return (p + v * dt + a * dt * dt / 2, v + a * dt, q1, ba.copy(), bg.copy())


def err(a, b):
    return np.concatenate([b[0] - a[0], b[1] - a[1], qlog(qmul(np.array([a[2][0], *-a[2][1:]]), b[2])), b[3] - a[3],
                           b[4] - a[4]])


def check_eskf_jacobian():
    rng = np.random.default_rng(3)
    worst = 0.0
    for _ in range(10):
        q = qexp(rng.normal(size=3))
        s = (np.zeros(3), rng.normal(size=3) * 8, q, rng.normal(size=3) * 0.1, rng.normal(size=3) * 0.01)
        fm = rng.normal(size=3) * 2 + np.array([0, 0, -G])
        wm = rng.normal(size=3) * 0.5
        F = eskf_F(qtoR(q), fm - s[3], wm - s[4])
        h, eps = 1e-5, 1e-5
        s1 = strapdown(s, fm, wm, h)
        Fn = np.zeros((15, 15))
        for j in range(15):
            d = np.zeros(15)
            d[j] = eps
            sp = (s[0] + d[0:3], s[1] + d[3:6], qmul(s[2], qexp(d[6:9])), s[3] + d[9:12], s[4] + d[12:15])
            Fn[:, j] = (err(s1, strapdown(sp, fm, wm, h)) - d) / (h * eps)
        worst = max(worst, float(np.max(np.abs(Fn - F) / (1 + np.abs(F)))))
    return dict(max_rel_jacobian_err=worst, passed=bool(worst < 2e-3))


def check_eskf_qd():
    q = qexp(np.array([0.2, -0.1, 0.7]))
    f = np.array([0.5, -0.3, -G])
    w = np.array([0.2, -0.1, 0.3])
    Qc = np.diag([0, 0, 0] + [f32(0.08)] * 3 + [f32(1e-6)] * 3 + [f32(1e-6)] * 3 + [f32(1e-9)] * 3)
    out = {}
    for dt in (0.001, 0.005, 0.01, 0.05):
        Fc = eskf_F(qtoR(q), f, w)
        Phi = np.eye(15) + Fc * dt + (Fc @ Fc) * dt * dt / 2
        Phi[6:9, 6:9] = qtoR(qexp(w * dt)).T
        Qd = 0.5 * dt * (Phi @ Qc @ Phi.T + Qc)
        Pv, Qv = van_loan(Fc, Qc, dt)
        out[f'dt_{dt}'] = dict(max_abs_phi_err=float(np.abs(Phi - Pv).max()),
                               max_rel_qd_err=float(np.abs(Qd - Qv).max() / np.abs(Qv).max()))
    out['passed'] = bool(out['dt_0.01']['max_abs_phi_err'] < 2e-5 and out['dt_0.01']['max_rel_qd_err'] < 2e-3)
    return out


# ----------------------------------------------------------------------------- 4. observability
def lkf_obs_rank(baro, gh, gv, dt=0.1):
    F = np.array([[1, dt, -dt * dt / 2, 0], [0, 1, -dt, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])
    H = []
    if baro:
        H.append([1, 0, 0, 1])
    if gh:
        H.append([1, 0, 0, 0])
    if gv:
        H.append([0, 1, 0, 0])
    H = np.array(H, float)
    O = np.vstack([H @ np.linalg.matrix_power(F, k) for k in range(4)])
    return int(np.linalg.matrix_rank(O, tol=1e-9))


def eskf_obs(turning, with_mag, T=20.0, dt=0.1):
    """Rank and weakest directions of the stacked observability matrix along a trajectory."""
    V, phi = 10.0, (0.5 if turning else 0.0)
    psid = G * np.tan(phi) / V
    O = []
    Phi_acc = np.eye(15)
    for k in range(int(T / dt)):
        t = k * dt
        psi = psid * t
        # NED yaw psi -> ENU_from_FRD quaternion: q = Rz_enu(pi/2 - psi) * Rx_frd_to_enu(roll)
        R = np.array([[np.sin(psi), np.cos(psi), 0], [np.cos(psi), -np.sin(psi), 0], [0, 0, -1.0]]) @ \
            np.array([[1, 0, 0], [0, np.cos(phi), -np.sin(phi)], [0, np.sin(phi), np.cos(phi)]])
        a = np.array([V * psid * np.cos(psi), -V * psid * np.sin(psi), 0])
        f = R.T @ (a + np.array([0, 0, G]))
        w = np.array([0.0, np.sin(phi) * psid, np.cos(phi) * psid])
        H = np.zeros((7 + (1 if with_mag else 0), 15))
        H[0:3, 0:3] = np.eye(3)
        H[3:6, 3:6] = np.eye(3)
        H[6, 2] = 1.0  # baro
        if with_mag:
            H[7, 6:9] = R[2, :]  # heading-only: e_z^T R on the local attitude error
        O.append(H @ Phi_acc)
        Fc = eskf_F(R, f, w)
        Phi_acc = expm(Fc * dt) @ Phi_acc
    O = np.vstack(O)
    sv = np.linalg.svd(O, compute_uv=False)
    rank = int(np.sum(sv > sv[0] * 1e-8))
    return dict(rank=rank, min_singular_ratio=float(sv[-1] / sv[0]))


def main():
    trace = sys.argv[1]
    out = sys.argv[2]
    res = dict(
        lkf_discretisation_vs_van_loan=check_lkf_discretisation(),
        lkf_cpp_trace_replay=check_lkf_replay(trace),
        eskf_jacobian_vs_numerical=check_eskf_jacobian(),
        eskf_qd_vs_van_loan=check_eskf_qd(),
        lkf_observability_rank=dict(baro=lkf_obs_rank(1, 0, 0), baro_gnssH=lkf_obs_rank(1, 1, 0),
                                    baro_gnssV=lkf_obs_rank(1, 0, 1), gnssV=lkf_obs_rank(0, 0, 1),
                                    all=lkf_obs_rank(1, 1, 1)),
        eskf15_observability=dict(straight_gnss_baro=eskf_obs(False, False), straight_gnss_baro_mag=eskf_obs(False, True),
                                  turn_gnss_baro=eskf_obs(True, False), turn_gnss_baro_mag=eskf_obs(True, True)),
    )
    res['all_passed'] = all(v.get('passed', True) for v in res.values() if isinstance(v, dict))
    with open(out, 'w') as fh:
        json.dump(res, fh, indent=2)
    print(json.dumps(res, indent=2))
    return 0 if res['all_passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
