#include "DemoBezierG1.h"
#include "DemoBezierG0.h"

#include <Eigen/Dense>
#include <Eigen/QR>

namespace {

constexpr int kCp = kDemoTwoPatchBezierCpPerEdge;
constexpr int kP = kDemoTwoPatchBezierDegree;
constexpr int kNVar = 2 * kCp * kCp * 3; // 216

// 文档常系数 G1：α=2, β=-1, γ=0（γ 为 0 时约束不含跨边差分 d_j^A 项）
constexpr double kAlpha = 2.0;
constexpr double kBeta = 0.0;
constexpr double kGamma = -1.0;

inline int linearIndex(int patch, int i, int j, int coord)
{
    return (patch * kCp * kCp + i * kCp + j) * 3 + coord;
}

static void flattenFromPatches(const double P1[kCp][kCp][3],
                               const double P2[kCp][kCp][3],
                               Eigen::VectorXd& out)
{
    out.resize(kNVar);
    for (int patch = 0; patch < 2; ++patch) {
        for (int i = 0; i < kCp; ++i) {
            for (int jj = 0; jj < kCp; ++jj) {
                for (int c = 0; c < 3; ++c) {
                    const double v = (patch == 0) ? P1[i][jj][c] : P2[i][jj][c];
                    out(linearIndex(patch, i, jj, c)) = v;
                }
            }
        }
    }
}

static void unflattenToPatches(const Eigen::VectorXd& x,
                               double P1[kCp][kCp][3],
                               double P2[kCp][kCp][3])
{
    for (int patch = 0; patch < 2; ++patch) {
        for (int i = 0; i < kCp; ++i) {
            for (int jj = 0; jj < kCp; ++jj) {
                for (int c = 0; c < 3; ++c) {
                    const double v = x(linearIndex(patch, i, jj, c));
                    if (patch == 0) {
                        P1[i][jj][c] = v;
                    } else {
                        P2[i][jj][c] = v;
                    }
                }
            }
        }
    }
}

/// C0: b_{0,j} - a_{p,j} = 0；G1：pγ d_j^A + pα d_j^B − β T_j = 0（每个 j、每个坐标一行）
static bool buildConstraintMatrix(Eigen::MatrixXd& C, QString* errorMessage)
{
    constexpr int nC0 = (kP + 1) * 3;
    constexpr int nG1 = (kP + 1) * 3;
    constexpr int nRows = nC0 + nG1;
    C.setZero(nRows, kNVar);

    int row = 0;
    const int p = kP;
    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            C(row, linearIndex(1, 0, j, coord)) = 1.0;
            C(row, linearIndex(0, p, j, coord)) = -1.0;
            ++row;
        }
    }

    const double pGamma = static_cast<double>(p) * kGamma;
    const double pAlpha = static_cast<double>(p) * kAlpha;

    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            C.row(row).setZero();
            // d_j^A = a_{p,j} - a_{p-1,j}
            C(row, linearIndex(0, p - 1, j, coord)) -= pGamma;
            C(row, linearIndex(0, p, j, coord)) += pGamma;
            // d_j^B = b_{1,j} - b_{0,j}
            C(row, linearIndex(1, 1, j, coord)) += pAlpha;
            C(row, linearIndex(1, 0, j, coord)) -= pAlpha;
            // −β T_j；T_j = Σ_k L_{j,k} c_k，此处写入 (−β) L_{j,k}
            if (j == 0) {
                // T_0 = p(c_1 − c_0) ⇒ L_{0,0}=−p, L_{0,1}=p
                const double L0 = -static_cast<double>(p);
                const double L1 = static_cast<double>(p);
                C(row, linearIndex(0, p, 0, coord)) += (-kBeta) * L0;
                C(row, linearIndex(0, p, 1, coord)) += (-kBeta) * L1;
            } else if (j == p) {
                // T_p = p(c_p − c_{p−1})
                const double Lpm1 = -static_cast<double>(p);
                const double Lp = static_cast<double>(p);
                C(row, linearIndex(0, p, p - 1, coord)) += (-kBeta) * Lpm1;
                C(row, linearIndex(0, p, p, coord)) += (-kBeta) * Lp;
            } else {
                const double jD = static_cast<double>(j);
                const double pD = static_cast<double>(p);
                C(row, linearIndex(0, p, j - 1, coord)) += (-kBeta) * (-jD);
                C(row, linearIndex(0, p, j, coord)) += (-kBeta) * (2.0 * jD - pD);
                C(row, linearIndex(0, p, j + 1, coord)) += (-kBeta) * (pD - jD);
            }
            ++row;
        }
    }

    if (row != nRows) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("demo_G1: 约束矩阵行数内部错误");
        }
        return false;
    }
    return true;
}

} // namespace

static bool solveNormalEquations(const Eigen::MatrixXd& A, const Eigen::VectorXd& rhs, Eigen::VectorXd* outY, QString* errorMessage)
{
    if (!outY) {
        return false;
    }
    Eigen::LDLT<Eigen::MatrixXd> ldlt(A);
    if (ldlt.info() == Eigen::Success) {
        *outY = ldlt.solve(rhs);
        if (!((A * (*outY)).isApprox(rhs, 1e-9))) {
            Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(A);
            *outY = qr.solve(rhs);
        }
    } else {
        Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(A);
        *outY = qr.solve(rhs);
    }
    if (!outY->array().isFinite().all()) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("demo_G1: 法方程求解失败");
        }
        return false;
    }
    return true;
}

bool demoG1TwoPatchConstrainedLeastSquaresApplyToControlNets(double P1[kCp][kCp][3],
                                                              double P2[kCp][kCp][3],
                                                              QString* errorMessage)
{
    if (errorMessage) {
        errorMessage->clear();
    }

    Eigen::VectorXd x0;
    flattenFromPatches(P1, P2, x0);

    Eigen::MatrixXd C;
    if (!buildConstraintMatrix(C, errorMessage)) {
        return false;
    }

    const Eigen::VectorXd rhs = C * x0;
    const Eigen::MatrixXd A = C * C.transpose();

    Eigen::VectorXd y;
    if (!solveNormalEquations(A, rhs, &y, errorMessage)) {
        return false;
    }

    const Eigen::VectorXd xStar = x0 - C.transpose() * y;

    unflattenToPatches(xStar, P1, P2);
    for (int j = 0; j < kCp; ++j) {
        P2[0][j][0] = P1[kP][j][0];
        P2[0][j][1] = P1[kP][j][1];
        P2[0][j][2] = P1[kP][j][2];
    }
    return true;
}

bool demoG1TwoPatchConstrainedLeastSquaresBuild(ObjMeshCpu& outPatch01,
                                               ObjMeshCpu& outPatch12,
                                               QString* errorMessage)
{
    if (errorMessage) {
        errorMessage->clear();
    }

    double P1[kCp][kCp][3];
    double P2[kCp][kCp][3];
    if (!demoG0TwoPatchFillControlNet(P1, P2, errorMessage)) {
        return false;
    }

    if (!demoG1TwoPatchConstrainedLeastSquaresApplyToControlNets(P1, P2, errorMessage)) {
        return false;
    }

    if (!demoG0TwoPatchSampleToObjMeshes(P1, P2, outPatch01, outPatch12, errorMessage)) {
        return false;
    }
    return true;
}
