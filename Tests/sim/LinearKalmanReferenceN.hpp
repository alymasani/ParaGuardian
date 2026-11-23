/**
 ******************************************************************************
 * @file    LinearKalmanReferenceN.hpp
 * @brief   Independent DOUBLE-precision linear Kalman filter for the kinematic
 *          models ([h, v, b] and [h, v, b, w]); host tests only.
 *
 * INDEPENDENCE FROM THE FIRMWARE MODEL: nothing here uses the closed-form
 * F / G / Q of KinematicVerticalModel.hpp. The filter is defined by the
 * CONTINUOUS-time model
 *     d/dt [h v b w] = A x + B a_m + Gc noise,   A = [0 1 0 0; 0 0 -1 0; 0 0 0 0; 0 0 0 -1/tau]
 *     B = [0 1 0 0]^T,  noise PSDs: accel qa on v, bias qb on b, air mass 2 sigma_w^2 / tau on w
 * and discretised NUMERICALLY with Van Loan's method (matrix exponential by
 * scaling and squaring of a Taylor series):
 *     expm([[-A, Gc Qc Gc^T], [0, A^T]] dt) -> F = (lower-right)^T, Q = F * (upper-right)
 *     expm([[A, B], [0, 0]] dt)             -> G = upper-right column
 * Covariance update in Joseph form.
 ******************************************************************************
 */
#ifndef PARAGUARDIAN_TESTS_SIM_LINEAR_KALMAN_REFERENCE_N_HPP
#define PARAGUARDIAN_TESTS_SIM_LINEAR_KALMAN_REFERENCE_N_HPP

#include <cmath>
#include <vector>

namespace lkfn {

using Mat = std::vector<std::vector<double>>;

inline Mat zeros(int r, int c) { return Mat(r, std::vector<double>(c, 0.0)); }
inline Mat eye(int n)
{
    Mat I = zeros(n, n);
    for (int i = 0; i < n; ++i) I[i][i] = 1.0;
    return I;
}
inline Mat mul(const Mat& A, const Mat& B)
{
    Mat C = zeros(static_cast<int>(A.size()), static_cast<int>(B[0].size()));
    for (size_t i = 0; i < A.size(); ++i)
        for (size_t k = 0; k < B.size(); ++k)
            for (size_t j = 0; j < B[0].size(); ++j) C[i][j] += A[i][k] * B[k][j];
    return C;
}
inline Mat tr(const Mat& A)
{
    Mat C = zeros(static_cast<int>(A[0].size()), static_cast<int>(A.size()));
    for (size_t i = 0; i < A.size(); ++i)
        for (size_t j = 0; j < A[0].size(); ++j) C[j][i] = A[i][j];
    return C;
}

/// Matrix exponential: scaling and squaring + 20-term Taylor series (double).
inline Mat expm(Mat M)
{
    const int n = static_cast<int>(M.size());
    double norm = 0.0;
    for (auto& r : M)
        for (double v : r) norm = std::fmax(norm, std::fabs(v));
    int s = 0;
    while (norm * n > 0.5) {
        norm *= 0.5;
        ++s;
    }
    const double scale = std::ldexp(1.0, -s);
    for (auto& r : M)
        for (double& v : r) v *= scale;
    Mat E = eye(n), term = eye(n);
    for (int k = 1; k <= 20; ++k) {
        term = mul(term, M);
        for (auto& r : term)
            for (double& v : r) v /= k;
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j) E[i][j] += term[i][j];
    }
    for (int i = 0; i < s; ++i) E = mul(E, E);
    return E;
}

struct Params {
    int n = 3;               ///< 3 or 4
    double qa = 0.05, qaNoInput = 2.0, qb = 1e-4, sigmaW = 1.5, tauW = 30.0;
};

class Reference {
public:
    Params p;
    std::vector<double> x;
    Mat P;

    void init(const Params& prm, const std::vector<double>& x0, const Mat& P0)
    {
        p = prm;
        x = x0;
        P = P0;
    }

    /// inputValid = false: the model assumes ZERO true acceleration, so v no longer depends on b.
    Mat A(bool inputValid = true) const
    {
        Mat a = zeros(p.n, p.n);
        a[0][1] = 1.0;
        a[1][2] = inputValid ? -1.0 : 0.0;
        if (p.n == 4) a[3][3] = -1.0 / p.tauW;
        return a;
    }

    /// Van Loan: F and Q for one step.
    void discretize(double dt, bool inputValid, Mat& F, Mat& Q, std::vector<double>& G) const
    {
        const int n = p.n;
        Mat GQG = zeros(n, n);
        GQG[1][1] = inputValid ? p.qa : p.qaNoInput;
        GQG[2][2] = p.qb;
        if (n == 4) GQG[3][3] = 2.0 * p.sigmaW * p.sigmaW / p.tauW;
        const Mat a = A(inputValid);
        Mat M = zeros(2 * n, 2 * n);
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j) {
                M[i][j] = -a[i][j] * dt;
                M[i][n + j] = GQG[i][j] * dt;
                M[n + i][n + j] = a[j][i] * dt;
            }
        const Mat E = expm(M);
        Mat F22 = zeros(n, n), F12 = zeros(n, n);
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j) {
                F22[i][j] = E[n + i][n + j];
                F12[i][j] = E[i][n + j];
            }
        F = tr(F22);
        Q = mul(F, F12);
        // input matrix
        Mat Mb = zeros(n + 1, n + 1);
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j) Mb[i][j] = a[i][j] * dt;
        Mb[1][n] = dt;   // B = e_v
        const Mat Eb = expm(Mb);
        G.assign(n, 0.0);
        for (int i = 0; i < n; ++i) G[i] = Eb[i][n];
    }

    /// One prediction step. inputValid = false: zero true acceleration (no input), larger noise.
    void predict(double dt, double aUp, bool inputValid)
    {
        Mat F, Q;
        std::vector<double> G;
        discretize(dt, inputValid, F, Q, G);
        const double u = inputValid ? aUp : 0.0;
        std::vector<double> xn(p.n, 0.0);
        for (int i = 0; i < p.n; ++i) {
            for (int j = 0; j < p.n; ++j) xn[i] += F[i][j] * x[j];
            xn[i] += G[i] * u;
        }
        x = xn;
        P = mul(mul(F, P), tr(F));
        for (int i = 0; i < p.n; ++i)
            for (int j = 0; j < p.n; ++j) P[i][j] += Q[i][j];
    }

    /// Scalar update z = H x + noise(R). Returns NIS. Joseph form.
    double update(const std::vector<double>& H, double z, double R)
    {
        const int n = p.n;
        std::vector<double> PH(n, 0.0);
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j) PH[i] += P[i][j] * H[j];
        double S = R, zh = 0.0;
        for (int i = 0; i < n; ++i) {
            S += H[i] * PH[i];
            zh += H[i] * x[i];
        }
        const double nu = z - zh;
        std::vector<double> K(n);
        for (int i = 0; i < n; ++i) K[i] = PH[i] / S;
        for (int i = 0; i < n; ++i) x[i] += K[i] * nu;
        Mat IKH = eye(n);
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j) IKH[i][j] -= K[i] * H[j];
        Mat Pn = mul(mul(IKH, P), tr(IKH));
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j) Pn[i][j] += K[i] * R * K[j];
        P = Pn;
        return nu * nu / S;
    }
};

/// Rank of a matrix (Gaussian elimination with partial pivoting, relative tolerance).
inline int rank(Mat M, double relTol = 1e-9)
{
    const int r = static_cast<int>(M.size()), c = static_cast<int>(M[0].size());
    double maxAbs = 0.0;
    for (auto& row : M)
        for (double v : row) maxAbs = std::fmax(maxAbs, std::fabs(v));
    const double tol = relTol * (maxAbs > 0 ? maxAbs : 1.0);
    int rk = 0;
    for (int col = 0; col < c && rk < r; ++col) {
        int piv = rk;
        for (int i = rk + 1; i < r; ++i)
            if (std::fabs(M[i][col]) > std::fabs(M[piv][col])) piv = i;
        if (std::fabs(M[piv][col]) <= tol) continue;
        std::swap(M[piv], M[rk]);
        for (int i = rk + 1; i < r; ++i) {
            const double f = M[i][col] / M[rk][col];
            for (int j = col; j < c; ++j) M[i][j] -= f * M[rk][j];
        }
        ++rk;
    }
    return rk;
}

}  // namespace lkfn

#endif  // PARAGUARDIAN_TESTS_SIM_LINEAR_KALMAN_REFERENCE_N_HPP
