/**
 ******************************************************************************
 * @file    M10Math.hpp
 * @brief   Milestone 10 (EXPERIMENTAL, research branch only): fixed-size
 *          matrix, vector and quaternion helpers templated on the scalar type
 *          so every experimental estimator can be instantiated in float
 *          (embedded) and double (numerical reference / float-vs-double study).
 *
 * WHY NOT NavMath.hpp: NavMath is float-only (Mat<R,C> holds float). The
 * float-versus-double comparison required by the milestone needs the same
 * code in both precisions. NavMath is NOT modified; this header duplicates
 * only the handful of operations the experimental filters need.
 *
 * CONVENTIONS (identical to the production attitude estimator):
 *   world frame  ENU (x East, y North, z Up), gravity g_w = (0, 0, -g)
 *   body frame   FRD (x forward, y right, z down)
 *   quaternion   q = q_ENU_from_FRD, scalar first, v_w = q (x) v_b (x) q*
 *   rotation     R(q) = ENU_from_FRD, so v_w = R v_b
 *   attitude err LOCAL (body-frame) small angle: q_true = q_nom (x) Exp(dtheta),
 *                R_true = R_nom (I + [dtheta]x)
 *
 * No heap, no exceptions, no virtual calls. Header only.
 ******************************************************************************
 */
#ifndef PARAGUARDIAN_ALGORITHMS_NAVIGATION_EXPERIMENTAL_M10_MATH_HPP
#define PARAGUARDIAN_ALGORITHMS_NAVIGATION_EXPERIMENTAL_M10_MATH_HPP

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace pg {
namespace m10 {

template <typename T, size_t R, size_t C>
struct MatT {
    T a[R][C];
    T& operator()(size_t r, size_t c) { return a[r][c]; }
    T operator()(size_t r, size_t c) const { return a[r][c]; }
    static MatT zero()
    {
        MatT m{};
        return m;
    }
    static MatT identity()
    {
        MatT m{};
        for (size_t i = 0; i < (R < C ? R : C); ++i) m.a[i][i] = T(1);
        return m;
    }
};

template <typename T, size_t N>
struct VecT {
    T v[N];
    T& operator[](size_t i) { return v[i]; }
    T operator[](size_t i) const { return v[i]; }
};

template <typename T>
struct V3 {
    T x, y, z;
};

template <typename T>
struct QuatT {
    T w, x, y, z;
};

// ----------------------------------------------------------------------------- generic matrix ops
template <typename T, size_t R, size_t K, size_t C>
inline MatT<T, R, C> mul(const MatT<T, R, K>& A, const MatT<T, K, C>& B)
{
    MatT<T, R, C> o{};
    for (size_t i = 0; i < R; ++i)
        for (size_t k = 0; k < K; ++k) {
            const T aik = A.a[i][k];
            if (aik == T(0)) continue;   // F and H are sparse: skip structural zeros
            for (size_t j = 0; j < C; ++j) o.a[i][j] += aik * B.a[k][j];
        }
    return o;
}

/// A * B^T without forming the transpose.
template <typename T, size_t R, size_t K, size_t C>
inline MatT<T, R, C> mulT(const MatT<T, R, K>& A, const MatT<T, C, K>& B)
{
    MatT<T, R, C> o{};
    for (size_t i = 0; i < R; ++i)
        for (size_t j = 0; j < C; ++j) {
            T s = T(0);
            for (size_t k = 0; k < K; ++k) s += A.a[i][k] * B.a[j][k];
            o.a[i][j] = s;
        }
    return o;
}

template <typename T, size_t R, size_t C>
inline MatT<T, C, R> transpose(const MatT<T, R, C>& A)
{
    MatT<T, C, R> o{};
    for (size_t i = 0; i < R; ++i)
        for (size_t j = 0; j < C; ++j) o.a[j][i] = A.a[i][j];
    return o;
}

template <typename T, size_t N>
inline void symmetrize(MatT<T, N, N>& P)
{
    for (size_t i = 0; i < N; ++i)
        for (size_t j = i + 1; j < N; ++j) {
            const T s = T(0.5) * (P.a[i][j] + P.a[j][i]);
            P.a[i][j] = s;
            P.a[j][i] = s;
        }
}

template <typename T, size_t R, size_t C>
inline bool allFinite(const MatT<T, R, C>& A)
{
    for (size_t i = 0; i < R; ++i)
        for (size_t j = 0; j < C; ++j)
            if (!std::isfinite(A.a[i][j])) return false;
    return true;
}

template <typename T, size_t N>
inline bool allFinite(const VecT<T, N>& x)
{
    for (size_t i = 0; i < N; ++i)
        if (!std::isfinite(x.v[i])) return false;
    return true;
}

/// Positive diagonal and |P_ij| <= sqrt(P_ii P_jj) (necessary conditions for PSD, cheap).
template <typename T, size_t N>
inline bool plausibleCovariance(const MatT<T, N, N>& P)
{
    for (size_t i = 0; i < N; ++i)
        if (!(P.a[i][i] >= T(0)) || !std::isfinite(P.a[i][i])) return false;
    for (size_t i = 0; i < N; ++i)
        for (size_t j = i + 1; j < N; ++j) {
            const T lim = std::sqrt(P.a[i][i] * P.a[j][j]) * T(1.001) + T(1e-12);
            if (!(std::fabs(P.a[i][j]) <= lim)) return false;
        }
    return true;
}

/// Cholesky test (true = symmetric positive definite up to the given floor).
template <typename T, size_t N>
inline bool choleskyOk(const MatT<T, N, N>& P)
{
    MatT<T, N, N> L{};
    for (size_t j = 0; j < N; ++j) {
        T d = P.a[j][j];
        for (size_t k = 0; k < j; ++k) d -= L.a[j][k] * L.a[j][k];
        if (!(d > T(0))) return false;
        L.a[j][j] = std::sqrt(d);
        for (size_t i = j + 1; i < N; ++i) {
            T s = P.a[i][j];
            for (size_t k = 0; k < j; ++k) s -= L.a[i][k] * L.a[j][k];
            L.a[i][j] = s / L.a[j][j];
        }
    }
    return true;
}

/**
 * Scalar measurement update in Joseph form with a SPARSE row H (nnz entries at idx[]):
 *   S = H P H^T + R,  K = P H^T / S,  x += K nu,
 *   P <- (I - K H) P (I - K H)^T + K R K^T.
 * Returns false (nothing changed) if S is not positive and finite.
 * O(N^2) work, no N x N temporaries other than one copy.
 */
template <typename T, size_t N, size_t NNZ>
inline bool josephScalarUpdate(MatT<T, N, N>& P, VecT<T, N>& dx, const size_t (&idx)[NNZ], const T (&h)[NNZ], T nu,
                               T R, T* nisOut = nullptr, T* sOut = nullptr)
{
    T PHt[N];
    for (size_t i = 0; i < N; ++i) {
        T s = T(0);
        for (size_t k = 0; k < NNZ; ++k) s += P.a[i][idx[k]] * h[k];
        PHt[i] = s;
    }
    T S = R;
    for (size_t k = 0; k < NNZ; ++k) S += h[k] * PHt[idx[k]];
    if (!(S > T(0)) || !std::isfinite(S)) return false;
    if (nisOut != nullptr) *nisOut = nu * nu / S;
    if (sOut != nullptr) *sOut = S;
    T K[N];
    for (size_t i = 0; i < N; ++i) K[i] = PHt[i] / S;
    // A = I - K H ;  P' = A P A^T + K R K^T.   A P = P - K (H P) = P - K PHt^T (P symmetric).
    MatT<T, N, N> AP = P;
    for (size_t i = 0; i < N; ++i)
        for (size_t j = 0; j < N; ++j) AP.a[i][j] -= K[i] * PHt[j];
    // (A P) A^T = AP - (AP H^T) K^T
    T APHt[N];
    for (size_t i = 0; i < N; ++i) {
        T s = T(0);
        for (size_t k = 0; k < NNZ; ++k) s += AP.a[i][idx[k]] * h[k];
        APHt[i] = s;
    }
    for (size_t i = 0; i < N; ++i)
        for (size_t j = 0; j < N; ++j) P.a[i][j] = AP.a[i][j] - APHt[i] * K[j] + K[i] * R * K[j];
    symmetrize(P);
    for (size_t i = 0; i < N; ++i) dx.v[i] += K[i] * nu;
    return true;
}

/**
 * Scalar update in Joseph form with a DENSE row H and an ARBITRARY gain K (the Joseph form is
 * valid for any gain, which is what allows a constrained gain such as heading-only magnetometer
 * fusion to keep a consistent covariance):  P <- (I - K H) P (I - K H)^T + K R K^T.
 */
template <typename T, size_t N>
inline void josephGeneralGain(MatT<T, N, N>& P, const T (&H)[N], const T (&K)[N], T R)
{
    T HP[N];
    for (size_t j = 0; j < N; ++j) {
        T s = T(0);
        for (size_t k = 0; k < N; ++k) s += H[k] * P.a[k][j];
        HP[j] = s;
    }
    MatT<T, N, N> AP = P;
    for (size_t i = 0; i < N; ++i)
        for (size_t j = 0; j < N; ++j) AP.a[i][j] -= K[i] * HP[j];
    T APHt[N];
    for (size_t i = 0; i < N; ++i) {
        T s = T(0);
        for (size_t k = 0; k < N; ++k) s += AP.a[i][k] * H[k];
        APHt[i] = s;
    }
    for (size_t i = 0; i < N; ++i)
        for (size_t j = 0; j < N; ++j) P.a[i][j] = AP.a[i][j] - APHt[i] * K[j] + K[i] * R * K[j];
    symmetrize(P);
}

// ----------------------------------------------------------------------------- 3-vectors
template <typename T>
inline V3<T> add(const V3<T>& a, const V3<T>& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
template <typename T>
inline V3<T> sub(const V3<T>& a, const V3<T>& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
template <typename T>
inline V3<T> scale(const V3<T>& a, T s) { return {a.x * s, a.y * s, a.z * s}; }
template <typename T>
inline T dot(const V3<T>& a, const V3<T>& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
template <typename T>
inline V3<T> cross(const V3<T>& a, const V3<T>& b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
template <typename T>
inline T norm(const V3<T>& a) { return std::sqrt(dot(a, a)); }

/// [v]x such that [v]x w = v x w.
template <typename T>
inline MatT<T, 3, 3> skew(const V3<T>& v)
{
    MatT<T, 3, 3> m{};
    m.a[0][1] = -v.z;
    m.a[0][2] = v.y;
    m.a[1][0] = v.z;
    m.a[1][2] = -v.x;
    m.a[2][0] = -v.y;
    m.a[2][1] = v.x;
    return m;
}

template <typename T>
inline V3<T> mul(const MatT<T, 3, 3>& M, const V3<T>& v)
{
    return {M.a[0][0] * v.x + M.a[0][1] * v.y + M.a[0][2] * v.z, M.a[1][0] * v.x + M.a[1][1] * v.y + M.a[1][2] * v.z,
            M.a[2][0] * v.x + M.a[2][1] * v.y + M.a[2][2] * v.z};
}
template <typename T>
inline V3<T> mulT(const MatT<T, 3, 3>& M, const V3<T>& v)   ///< M^T v
{
    return {M.a[0][0] * v.x + M.a[1][0] * v.y + M.a[2][0] * v.z, M.a[0][1] * v.x + M.a[1][1] * v.y + M.a[2][1] * v.z,
            M.a[0][2] * v.x + M.a[1][2] * v.y + M.a[2][2] * v.z};
}

// ----------------------------------------------------------------------------- quaternions
template <typename T>
inline QuatT<T> qmul(const QuatT<T>& a, const QuatT<T>& b)
{
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
template <typename T>
inline QuatT<T> qconj(const QuatT<T>& q) { return {q.w, -q.x, -q.y, -q.z}; }

template <typename T>
inline bool qnormalize(QuatT<T>& q)
{
    const T n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (!(n > T(1e-6)) || !std::isfinite(n)) return false;
    const T s = T(1) / n;
    q = {q.w * s, q.x * s, q.y * s, q.z * s};
    if (q.w < T(0)) q = {-q.w, -q.x, -q.y, -q.z};   // canonical hemisphere (same rotation)
    return true;
}

/// Exp map: rotation vector (rad) -> unit quaternion. Taylor series near zero.
template <typename T>
inline QuatT<T> qexp(const V3<T>& r)
{
    const T th = norm(r);
    T s, c;
    if (th < T(1e-4)) {
        c = T(1) - th * th / T(8);
        s = T(0.5) - th * th / T(48);
    } else {
        c = std::cos(th / T(2));
        s = std::sin(th / T(2)) / th;
    }
    return {c, r.x * s, r.y * s, r.z * s};
}

/// Log map: unit quaternion -> rotation vector (rad), shortest rotation.
template <typename T>
inline V3<T> qlog(QuatT<T> q)
{
    if (q.w < T(0)) q = {-q.w, -q.x, -q.y, -q.z};
    const T vn = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    if (vn < T(1e-9)) return {T(2) * q.x, T(2) * q.y, T(2) * q.z};
    const T th = T(2) * std::atan2(vn, q.w);
    const T s = th / vn;
    return {q.x * s, q.y * s, q.z * s};
}

/// R(q): ENU_from_FRD rotation matrix.
template <typename T>
inline MatT<T, 3, 3> qtoR(const QuatT<T>& q)
{
    const T w = q.w, x = q.x, y = q.y, z = q.z;
    MatT<T, 3, 3> R{};
    R.a[0][0] = T(1) - T(2) * (y * y + z * z);
    R.a[0][1] = T(2) * (x * y - w * z);
    R.a[0][2] = T(2) * (x * z + w * y);
    R.a[1][0] = T(2) * (x * y + w * z);
    R.a[1][1] = T(1) - T(2) * (x * x + z * z);
    R.a[1][2] = T(2) * (y * z - w * x);
    R.a[2][0] = T(2) * (x * z - w * y);
    R.a[2][1] = T(2) * (y * z + w * x);
    R.a[2][2] = T(1) - T(2) * (x * x + y * y);
    return R;
}

/// Rotation matrix -> quaternion (Shepperd), canonical hemisphere.
template <typename T>
inline QuatT<T> rtoq(const MatT<T, 3, 3>& R)
{
    QuatT<T> q{};
    const T tr = R.a[0][0] + R.a[1][1] + R.a[2][2];
    if (tr > T(0)) {
        const T s = std::sqrt(tr + T(1)) * T(2);
        q = {T(0.25) * s, (R.a[2][1] - R.a[1][2]) / s, (R.a[0][2] - R.a[2][0]) / s, (R.a[1][0] - R.a[0][1]) / s};
    } else if (R.a[0][0] > R.a[1][1] && R.a[0][0] > R.a[2][2]) {
        const T s = std::sqrt(T(1) + R.a[0][0] - R.a[1][1] - R.a[2][2]) * T(2);
        q = {(R.a[2][1] - R.a[1][2]) / s, T(0.25) * s, (R.a[0][1] + R.a[1][0]) / s, (R.a[0][2] + R.a[2][0]) / s};
    } else if (R.a[1][1] > R.a[2][2]) {
        const T s = std::sqrt(T(1) + R.a[1][1] - R.a[0][0] - R.a[2][2]) * T(2);
        q = {(R.a[0][2] - R.a[2][0]) / s, (R.a[0][1] + R.a[1][0]) / s, T(0.25) * s, (R.a[1][2] + R.a[2][1]) / s};
    } else {
        const T s = std::sqrt(T(1) + R.a[2][2] - R.a[0][0] - R.a[1][1]) * T(2);
        q = {(R.a[1][0] - R.a[0][1]) / s, (R.a[0][2] + R.a[2][0]) / s, (R.a[1][2] + R.a[2][1]) / s, T(0.25) * s};
    }
    qnormalize(q);
    return q;
}

/// Rotation angle (rad) between two orientations.
template <typename T>
inline T qangle(const QuatT<T>& a, const QuatT<T>& b)
{
    return norm(qlog(qmul(qconj(a), b)));
}

/**
 * Euler angles of an ENU_from_FRD quaternion, reported in the aerospace NED
 * convention used everywhere else in ParaGuardian (roll right-wing-down +,
 * pitch nose-up +, yaw clockwise from NORTH), rad.
 * NED_from_FRD = T * ENU_from_FRD with T = [[0,1,0],[1,0,0],[0,0,-1]].
 */
template <typename T>
inline V3<T> eulerNedZyx(const QuatT<T>& qEnuFromFrd)
{
    const MatT<T, 3, 3> Re = qtoR(qEnuFromFrd);
    MatT<T, 3, 3> Rn{};
    for (size_t j = 0; j < 3; ++j) {
        Rn.a[0][j] = Re.a[1][j];
        Rn.a[1][j] = Re.a[0][j];
        Rn.a[2][j] = -Re.a[2][j];
    }
    T sp = -Rn.a[2][0];
    sp = sp > T(1) ? T(1) : (sp < T(-1) ? T(-1) : sp);
    return {std::atan2(Rn.a[2][1], Rn.a[2][2]), std::asin(sp), std::atan2(Rn.a[1][0], Rn.a[0][0])};
}

template <typename T>
inline QuatT<T> fromEulerNedZyx(T roll, T pitch, T yaw)
{
    const T cr = std::cos(roll), sr = std::sin(roll), cp = std::cos(pitch), spp = std::sin(pitch), cy = std::cos(yaw),
            sy = std::sin(yaw);
    MatT<T, 3, 3> Rn{};   // NED_from_FRD = Rz(yaw) Ry(pitch) Rx(roll)
    Rn.a[0][0] = cy * cp;
    Rn.a[0][1] = cy * spp * sr - sy * cr;
    Rn.a[0][2] = cy * spp * cr + sy * sr;
    Rn.a[1][0] = sy * cp;
    Rn.a[1][1] = sy * spp * sr + cy * cr;
    Rn.a[1][2] = sy * spp * cr - cy * sr;
    Rn.a[2][0] = -spp;
    Rn.a[2][1] = cp * sr;
    Rn.a[2][2] = cp * cr;
    MatT<T, 3, 3> Re{};
    for (size_t j = 0; j < 3; ++j) {
        Re.a[0][j] = Rn.a[1][j];
        Re.a[1][j] = Rn.a[0][j];
        Re.a[2][j] = -Rn.a[2][j];
    }
    return rtoq(Re);
}

template <typename T>
inline T wrapPi(T a)
{
    const T kPi = T(3.14159265358979323846);
    while (a > kPi) a -= T(2) * kPi;
    while (a < -kPi) a += T(2) * kPi;
    return a;
}

}  // namespace m10
}  // namespace pg

#endif  // PARAGUARDIAN_ALGORITHMS_NAVIGATION_EXPERIMENTAL_M10_MATH_HPP
