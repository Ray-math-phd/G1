#include "DemoBezierG1LinearBeta.h"
#include "DemoBezierG0.h"

#include <Eigen/Dense>
#include <Eigen/QR>

namespace {

constexpr int kCp = kDemoTwoPatchBezierCpPerEdge;
constexpr int kP = kDemoTwoPatchBezierDegree;
constexpr int kNVar = 2 * kCp * kCp * 3;

constexpr double kAlpha = 2.0;
constexpr double kGamma = -1.0;
constexpr double kBeta0 = 1.0;
constexpr double kBeta1 = 1.0;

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

/// C0 同前；G1：pγ(cⱼ−a_{p−1,j})+pα(b_{1,j}−cⱼ)−Θⱼ=0，Θ 为 β(t)A_t 升阶到 p 次的系数（core.md）。
static bool buildConstraintMatrix(Eigen::MatrixXd& C, QString* errorMessage)
{
    constexpr int nC0 = (kP + 1) * 3;
    constexpr int nG1 = (kP + 1) * 3;
    constexpr int nRows = nC0 + nG1;
    C.setZero(nRows, kNVar);

    int row = 0;
    const int p = kP;
    const double pD = static_cast<double>(p);
    const double pAlpha = pD * kAlpha;
    const double pGamma = pD * kGamma;

    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            C(row, linearIndex(1, 0, j, coord)) = 1.0;
            C(row, linearIndex(0, p, j, coord)) = -1.0;
            ++row;
        }
    }

    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            C.row(row).setZero();
            const double jD = static_cast<double>(j);
            const double pmj = static_cast<double>(p - j);

            // −pγ a_{p−1,j}
            C(row, linearIndex(0, p - 1, j, coord)) -= pGamma;
            // pα b_{1,j}
            C(row, linearIndex(1, 1, j, coord)) += pAlpha;

            if (j == 0) {
                // a[p,0]: pγ − pα + pβ₀ ; a[p,1]: −pβ₀ ; b 项已含 −pα c 在 a[p,0] 上
                C(row, linearIndex(0, p, 0, coord)) += pGamma - pAlpha + pD * kBeta0;
                C(row, linearIndex(0, p, 1, coord)) += -pD * kBeta0;
            } else if (j == p) {
                C(row, linearIndex(0, p, p - 1, coord)) += -pD * kBeta1;
                C(row, linearIndex(0, p, p, coord)) += pGamma - pAlpha + pD * kBeta1;
            } else {
                C(row, linearIndex(0, p, j - 1, coord)) += -jD * kBeta1;
                C(row, linearIndex(0, p, j, coord)) += pGamma - pAlpha + pmj * kBeta0 + jD * kBeta1;
                C(row, linearIndex(0, p, j + 1, coord)) += -pmj * kBeta0;
            }
            ++row;
        }
    }

    if (row != nRows) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("demo_G1_linear_beta: 约束矩阵行数内部错误");
        }
        return false;
    }
    return true;
}

} // namespace

bool demoG1LinearBetaTwoPatchConstrainedLeastSquaresBuild(ObjMeshCpu& outPatch01,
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

    Eigen::VectorXd x0;
    flattenFromPatches(P1, P2, x0);

    Eigen::MatrixXd C;
    if (!buildConstraintMatrix(C, errorMessage)) {
        return false;
    }

    const Eigen::VectorXd rhs = C * x0;
    const Eigen::MatrixXd A = C * C.transpose();

    Eigen::VectorXd y;
    Eigen::LDLT<Eigen::MatrixXd> ldlt(A);
    if (ldlt.info() == Eigen::Success) {
        y = ldlt.solve(rhs);
        if (!((A * y).isApprox(rhs, 1e-9))) {
            Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(A);
            y = qr.solve(rhs);
        }
    } else {
        Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(A);
        y = qr.solve(rhs);
    }

    const Eigen::VectorXd xStar = x0 - C.transpose() * y;

    unflattenToPatches(xStar, P1, P2);
    for (int j = 0; j < kCp; ++j) {
        P2[0][j][0] = P1[kP][j][0];
        P2[0][j][1] = P1[kP][j][1];
        P2[0][j][2] = P1[kP][j][2];
    }

    if (!demoG0TwoPatchSampleToObjMeshes(P1, P2, outPatch01, outPatch12, errorMessage)) {
        return false;
    }
    return true;
}
