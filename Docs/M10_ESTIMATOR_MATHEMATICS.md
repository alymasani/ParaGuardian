# Milestone 10: Estimator mathematics

Research branch `research/m10-estimator-comparison` only. This document is the specification that the
experimental C++ code (`Components/Algorithms/Navigation/Experimental/`) and the independent NumPy
reference (`Tools/m10_bench/reference/m10_reference.py`) were written against. The production estimator
(candidate A) and the Milestone 9 estimator (candidate B) are described only where the comparison needs
them; neither was modified.

## 1. Conventions

| Item | Convention |
|---|---|
| World frame | ENU: x East, y North, z Up. Gravity `g_w = (0, 0, -g)`, `g = 9.80665 m/s^2` |
| Body frame | FRD: x forward, y right, z down (identical to the production attitude estimator) |
| Quaternion | `q = q_ENU<-FRD`, scalar first, `v_w = q ⊗ v_b ⊗ q*`, canonical `w >= 0` |
| Rotation matrix | `R(q)` = ENU<-FRD, so `v_w = R v_b` |
| Euler angles (reporting) | NED ZYX roll, pitch, yaw, obtained from `R_NED<-FRD = T R` with `T` the ENU↔NED swap `[[0,1,0],[1,0,0],[0,0,-1]]` |
| Attitude error | Local (body) small angle: `q_true = q ⊗ Exp(δθ)`, `R_true = R (I + [δθ]×)` |
| Specific force | `f_b = Rᵀ (a_w − g_w)`; at rest and level `f_b = (0, 0, −g)` |
| Barometric frame | Altitude relative to the pre-flight reference (`h_baro`); MSL datum `H_ref` learned from GNSS |
| Time | 32-bit MCU milliseconds; every comparison uses the wrap-safe signed difference `diffMs(a, b) = (int32_t)(a − b)` |

`[v]×` is the skew matrix (`[v]× w = v × w`). `Exp(r)` is the unit quaternion of the rotation vector `r`.

## 2. Common front end (all experimental candidates)

Every candidate receives the same `FusionEvent` stream (`M10Fusion.hpp`): IMU, vertical acceleration,
barometer, GNSS position, GNSS velocity, magnetometer. Each event carries an acquisition time `tAcq`, a
delivery time `tDel` and a per-source sequence number.

Per source the front end rejects, in this order: a repeated sequence number (duplicate), a tag later than
its delivery (`diffMs(tag, tDel) > 0`, "future"), and a tag not newer than the last accepted tag of that
source (out of order). The *tag* depends on the policy:

| Policy | Tag | Late-sample handling |
|---|---|---|
| `TagAtDelivery` | `tDel` | none: the sample is treated as current (production status quo for GNSS) |
| `AcqAtFilterTime` | `tAcq` | applied at the filter time unchanged if `late <= maxLateMs` (300 ms) |
| `AcqExtrapolate` | `tAcq` | applied at the filter time with the measurement extrapolated by `late` and its variance inflated (sections 3.6, 4.8) |
| `AcqReplay` | `tAcq` | exact: restore the newest snapshot not newer than the tag, insert the sample into the event log, re-process the log |

Replay state is static: an event log ring of `kLog` events (192) and `kSnap` filter snapshots (8 to 10)
taken every 50 ms of filter time. A snapshot is usable only if every event processed after it is still in
the log (`snap.n + 1 >= log[0].n`); otherwise the sample is refused as too late (bounded replay). Snapshots
newer than the restored one are invalidated because they describe the uncorrected history. The log is
re-sorted in place (no temporary array, bounded stack). The equivalence test
(`m10_frontend_replay_reproduces_in_order_processing_exactly`) shows replay of 120 ms late GNSS reproduces
in-order processing to 1e-9 in state and 1e-12 in covariance.

## 3. Candidate C: bias-aware vertical linear Kalman filter (4 states)

### 3.1 State and model

`x = [h, v, b_a, b_p]ᵀ`: altitude (barometric frame until aligned, MSL after), vertical velocity (up),
vertical accelerometer bias, barometer bias.

The input is the gravity-compensated vertical acceleration `u = a_m` from the production attitude
estimator (Madgwick), with `a_m = a + b_a + w_a`. Continuous model:

```
ḣ  = v
v̇  = u − b_a − w_a          E[w_a w_a] = q_a δ(t)        (q_NoInput when no fresh input)
ḃ_a = w_b                   E[w_b w_b] = q_ba δ(t)
ḃ_p = w_p                   E[w_p w_p] = q_bp δ(t)       (only after alignment)
```

### 3.2 Exact variable-dt discretisation

With `F_c = [[0,1,0,0],[0,0,−1,0],0,0]` (input present) the transition is exact because `F_c` is nilpotent:

```
F(dt) = [[1, dt, −dt²/2, 0],
         [0, 1,  −dt,    0],
         [0, 0,   1,     0],
         [0, 0,   0,     1]]
```

Process noise (Van Loan integral, closed form including the bias-random-walk cross terms):

```
Q_hh  = q_a dt³/3 + q_ba dt⁵/20      Q_hv  = q_a dt²/2 + q_ba dt⁴/8
Q_vv  = q_a dt    + q_ba dt³/3       Q_hba = −q_ba dt³/6
Q_vba = −q_ba dt²/2                  Q_baba = q_ba dt
Q_bpbp = q_bp dt  (aligned only)
```

Without a fresh input (`age > 60 ms`) the bias does not act on `v` (`F_vba = 0`), `q_a` is replaced by
`q_NoInput = 2 m²/s³`, and `Q_hba = Q_vba = 0`. The step is subdivided to at most 50 ms. Both forms are
verified against `expm` Van Loan in C++ (double, `|ΔF| < 1e-12`, relative `|ΔQ| < 1e-9`) and in SciPy
(max relative error 2e-16).

### 3.3 Measurements, gating, Joseph update

| Source | Model | R | Gate |
|---|---|---|---|
| Barometer | `z = h_baro + H_ref = h + b_p` (`b_p` term only when aligned) | `0.7²` | NIS 16, re-anchor after 25 consecutive rejections (`P_hh += ν²`) |
| GNSS height | `z = h_MSL = h` | `max(vAcc, 20 m)²` (tuned floor, section 6) | NIS 16 |
| GNSS vertical velocity | `z = v` | `max(sAcc, 0.15)²` | NIS 16 |

All updates are scalar with sparse `H` in Joseph form,
`P⁺ = (I − KH) P (I − KH)ᵀ + K R Kᵀ`, followed by symmetrisation and a plausibility check (finite,
non-negative diagonal, correlation magnitude ≤ 1.001). A failed check is a numerical fault: the filter
re-initialises on the next barometer sample. The Joseph result equals the standard form to 1e-12 on a
well-conditioned case (unit test).

### 3.4 Initialisation and reference alignment

1. First valid barometer sample: `x = [h_baro, 0, 0, 0]`, `P = diag(0.7², 2², 0.3², 0)`.
2. While `σ_h ≤ 2 m`, collect GNSS residuals `r_i = h_GNSS,i − h`. After 10 residuals:
   `H_ref = median(r_i)` (the median makes one outlier unable to set the datum),
   `σ_a = max(mean vAcc, 3 m)`.
3. Alignment: `h ← h + H_ref`; if `b_p` is estimated, `Var(b_p) = σ_a²`, `Var(h) += σ_a²`,
   `Cov(h, b_p) = −σ_a²`. The negative correlation encodes that a datum error moves `h` and `b_p` in
   opposite directions while leaving the barometer prediction `h + b_p` unchanged.

### 3.5 Observability

The pair `(F, H)` is time invariant, so the rank of `O = [H; HF; HF²; HF³]` decides observability:

| Sensors | Rank | Unobservable direction |
|---|---|---|
| barometer only | 3 | `h` and `b_p` only as `h + b_p` |
| barometer + GNSS height | 4 | none |
| barometer + GNSS vertical velocity | 3 | `h − b_p` |
| GNSS vertical velocity only | 2 | `h`, `b_p` |

Computed identically in C++ (`observabilityRank`) and NumPy (`matrix_rank`). Consequence: the barometer
bias is only as good as the GNSS height, and the GNSS vertical error is strongly time correlated (section 6).

### 3.6 Late samples (`AcqExtrapolate`)

A sample `δ` seconds old is moved to the filter time with `z_h += v δ`, `R_h += P_vv δ² + q_a δ³/3`;
for velocity `z_v += (u − b_a) δ`, `R_v += P_baba δ² + q δ`.

## 4. Candidates D and E: multiplicative error-state Kalman filter (15 and 16 states)

### 4.1 Nominal state and strapdown propagation

Nominal state: `p` (ENU, m), `v` (ENU, m/s), `q`, accelerometer bias `b_a` (body), gyroscope bias `b_g`
(body), and for E the barometer bias `b_p`. With bias-corrected inputs `ω = ω_m − b_g`, `f = f_m − b_a`:

```
q⁺ = q ⊗ Exp(ω dt)                                  (normalised)
a_w = R(q ⊗ Exp(ω dt/2)) f + g_w                    (mid-point attitude)
p⁺ = p + v dt + a_w dt²/2,     v⁺ = v + a_w dt
```

Without a fresh IMU sample (age > 50 ms) only `p⁺ = p + v dt` is applied and the larger "no-input"
noise is used. The step is limited to 10 ms.

### 4.2 Error state and Jacobian

`δx = [δp, δv, δθ, δb_a, δb_g (, δb_p)]`. Linearising with the local attitude error gives

```
δṗ   = δv
δv̇   = −R [f]× δθ − R δb_a − R w_a
δθ̇   = −[ω]× δθ − δb_g − w_g
δḃ_a = w_ba,   δḃ_g = w_bg,   δḃ_p = w_bp
```

so `F` has blocks `F_pv = I`, `F_vθ = −R[f]×`, `F_vba = −R`, `F_θθ = −[ω]×`, `F_θbg = −I`. Derivation of
`F_vθ`: `R_true f = R(I + [δθ]×) f = R f − R [f]× δθ`. Derivation of `F_θθ`: differentiating
`q_true = q ⊗ Exp(δθ)` with `ω_true = ω − δb_g − w_g` gives `δθ̇ = −ω × δθ − δb_g − w_g`.

Continuous noise `Q_c = diag(0, q_acc I, q_gyro I, q_ba I, q_bg I, q_bp)`; `R w_a` is isotropic so it
equals `q_acc I` in world coordinates.

The analytic `F` was compared with a numerical Jacobian of the nominal strapdown (perturb each error
component by 1e-5 in its own error definition, propagate 1e-5 s, difference the error) in C++ and in an
independent NumPy strapdown: maximum relative error 7e-5 (passes 2e-3).

### 4.3 Discretisation

`Φ = I + F dt + (F dt)²/2`, with the attitude block replaced by its exact value `Exp(ω dt)ᵀ`.
`Q_d = (Φ Q_c Φᵀ + Q_c) dt / 2` (trapezoid). Against Van Loan at dt = 10 ms: `|ΔΦ| = 1.2e-6`,
relative `|ΔQ_d| = 1.7e-5` (NumPy); the residual is the third-order term `O(|F|³ dt³)`, documented and
tested with a bound `20 dt³`. Covariance: `P⁺ = Φ P Φᵀ + Q_d`, symmetrised and plausibility checked.

### 4.4 Measurements

All are sequential scalar updates in Joseph form accumulating `δx`; the accumulated `δx` is injected once
per event (section 4.5). Each scalar row is gated at NIS 16 (magnetometer 9).

| Source | Row | R |
|---|---|---|
| Barometer | `z = h_baro + H_ref = p_z (+ b_p in E, after alignment)` | `0.7²`; re-anchor rule as C |
| GNSS position E/N | `z = p_x`, `z = p_y` | `max(hAcc, 1.5)²` |
| GNSS height | `z = p_z` (after alignment) | `max(vAcc, 20)²` (tuned floor) |
| GNSS velocity | `z = v_x, v_y, v_z` | `max(sAcc, 0.15)²` |
| Magnetometer (heading only) | section 4.6 | `0.2²` + tilt leakage (tuned) |

GNSS horizontal position initialises `p_x, p_y` on the first fix (its row/column of `P` reset to
`hAcc²`), so the local origin is the GNSS origin. Alignment of `H_ref` is identical to candidate C.

### 4.5 Injection and reset

`p += δp`, `v += δv`, `q ← q ⊗ Exp(δθ)` (normalised), `b_a += δb_a`, `b_g += δb_g`, `b_p += δb_p`.
After injection the error is re-referenced to the new nominal attitude with the reset Jacobian
`G = blockdiag(I, I, I − [δθ/2]×, I, I (, 1))`, `P ← G P Gᵀ` (applied to the attitude rows and columns
only, O(N)). The unit test checks the quaternion to 1e-12 and both the attitude block and the
attitude/velocity cross terms against `G P Gᵀ`.

### 4.6 Heading-only magnetometer with disturbance rejection

The field is rotated to the world, `m_w = R m_b`; its horizontal angle `α = atan2(m_w,y, m_w,x)` is compared
with the reference `α_ref = atan2(cos D, sin D)` (declination `D`, east positive):

```
ε = wrap(α_ref − α(R m_b))          H_θ = e_zᵀ R      (row on δθ only)
```

because rotating the body by a world-vertical angle `φ = e_zᵀ R δθ` rotates the predicted horizontal field
by `−φ`. Disturbance rejection, in order: no update while the world tilt σ exceeds 0.17 rad; reject if
`| |m| / 48 µT − 1 | > 0.15`, if the dip differs from the inclination by more than 10°, or if the
horizontal field is below 1 µT; NIS gate 9.

**Heading-only constraint.** The standard gain `K = P Hᵀ / S` would also correct roll and pitch through
the attitude correlations. The attitude part of the gain is projected so only its world-vertical
component remains: `k_w = R k_θ`, `k_θ ← Rᵀ (0, 0, k_w,z)`. Because the gain is no longer optimal the
covariance update uses the Joseph form with a *general* gain, which is valid for any `K`. The unit test
shows roll and pitch unchanged to 1e-9 by a magnetometer update.

**Tilt leakage.** A tilt error moves `α` by `(m_z / m_h²)(−m_x δθ_y,w + m_y δθ_x,w)` approximately, so
`R_mag = σ_mag² + l P_w,xy lᵀ` with `l = −(m_z/m_h²)(m_x, m_y)` and `P_w = R P_θθ Rᵀ`.

### 4.7 Initialisation, bounded recovery

* Quasi-static levelling: when `|ω| ≤ initMaxRate` and `| |f| − g |` small for 500 ms (≥ 40 samples),
  roll and pitch come from the mean specific force (`u = f/|f|`, `roll = atan2(−u_y, −u_z)`,
  `pitch = atan2(u_x, √(u_y² + u_z²))`), tilt σ 0.035 rad.
* In-flight initialisation: if no quiet window exists after 3 s, the filter levels on a ~1 s running mean
  of `f` with a larger tilt σ and takes `v` from GNSS velocity if fresh.
* Yaw from the magnetometer if the field passes the checks: `ψ = wrap(α₀ − α_ref)` with `α₀` the field
  angle in a yaw-zero levelled frame; otherwise a large yaw σ.
* Re-levelling: if the world tilt σ exceeds 0.35 rad (e.g. after a long IMU loss) and a sample with
  `| |f| − g | < 1` arrives, roll and pitch are reset from that sample, yaw kept, attitude covariance reset.
* Numerical fault (non-finite or implausible covariance) → re-initialisation from the next quiet or
  in-flight window. All matrices are fixed-size members; nothing is allocated.

### 4.8 Late samples

`AcqExtrapolate` moves position by `v δ` (`R += P_vv δ² + q_acc δ³/3`) and velocity by `a_w δ` from the held
IMU sample (`R += (P_ba + 0.01) δ² + q_acc δ`). `AcqReplay` is exact (section 2).

### 4.9 Observability (linearised, 20 s, from the NumPy reference)

Stacked observability matrix along an analytic trajectory, sensors GNSS position + velocity + barometer
(+ heading magnetometer), rank threshold 1e-8 of the largest singular value:

| Trajectory | without magnetometer | with magnetometer |
|---|---|---|
| straight and level | 11 of 15 | 13 of 15 |
| 30° coordinated turn | 12 of 15 | 13 of 15 |

Without manoeuvres the yaw angle and the horizontal accelerometer biases are not separable from tilt; a turn
adds one direction and the magnetometer two. This is why the per-axis body accelerometer bias is reported
as weakly observable in the results.

## 5. Candidates A and B (unchanged, for reference)

* **A (production):** Madgwick attitude (accelerometer correction rejected above 0.10 rad/s, 10° direction
  and 1 m/s² magnitude gates, degraded after 2 s without correction) feeding a 3-state constant-acceleration
  UKF `[h, v_z, a_z]` with barometer σ 0.7 m and GNSS vertical velocity only. GNSS is stamped at parse time
  (`TagAtDelivery`).
* **B (Milestone 9):** the same Madgwick input into the 3-state kinematic UKF `[h, v_z, b_a]` with GNSS
  altitude through a frozen offset learned from 20 fixes; aerodynamic pseudo-measurement disabled.

## 6. Tuned values (tuning seeds only)

| Parameter | Start | Frozen | Rule |
|---|---|---|---|
| C `q_ba` | 1e-4 | 1e-5 | min mean v RMSE |
| C/E `q_bp` | 4e-3 | 2.5e-5 | min mean relative-h RMSE |
| C/E GNSS height floor | 2.5 m | 20 m | min mean relative-h RMSE (joint grid with `q_bp`) |
| D/E `q_acc` | 0.02 | 0.08 | min mean v RMSE |
| D/E `q_ba` | 1e-5 | 1e-6 | min mean v RMSE |
| D/E magnetometer σ | 0.05 rad | 0.2 rad | min mean yaw RMSE |

Seeds 1000-1009, scenarios S02, S05, S11, S18, S19, S24. Rules were written into the tuning code before
it ran (`Tools/m10_bench/m10_bench.cpp`, `tuneMain`, `tune2Main`); held-out seeds were not run before the
values were frozen. Two chosen values sit at the edge of their grid (20 m floor, 2.5e-5 `q_bp`); round 2
showed the top results within 0.01 m of each other, so the edge does not hide a large unexplored gain.
The large GNSS height floor is the filter's way of coping with GNSS height errors that are correlated
over about a minute (σ 3 m, τ 60 s in the simulator): treating them as white at 4 m makes the
barometer bias follow the GNSS wander.
