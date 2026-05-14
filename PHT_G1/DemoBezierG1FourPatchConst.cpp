#include "DemoBezierG1FourPatchConst.h"

#include "DemoBezierG0.h"

#include <Eigen/Dense>
#include <Eigen/QR>

#include <QString>

namespace {

constexpr int kCp = kDemoTwoPatchBezierCpPerEdge;
constexpr int kP = kDemoTwoPatchBezierDegree;
constexpr int kNPatch = 4;
constexpr int kNVar = kNPatch * kCp * kCp * 3;

/// core.md 四 patch 约定下每条幅边的常系数（用户指定）
constexpr double kAlphaSpoke = 1.0;
constexpr double kGammaSpoke = 1.0;

inline int linearIndex(int patch, int i, int j, int coord)
{
    return (patch * kCp * kCp + i * kCp + j) * 3 + coord;
}

static void flattenFour(const double P0[kCp][kCp][3],
                        const double P1[kCp][kCp][3],
                        const double P2[kCp][kCp][3],
                        const double P3[kCp][kCp][3],
                        Eigen::VectorXd& out)
{
    out.resize(kNVar);
    const double* patches[4] = {&P0[0][0][0], &P1[0][0][0], &P2[0][0][0], &P3[0][0][0]};
    for (int pid = 0; pid < kNPatch; ++pid) {
        for (int i = 0; i < kCp; ++i) {
            for (int jj = 0; jj < kCp; ++jj) {
                for (int c = 0; c < 3; ++c) {
                    const double* base = patches[pid];
                    const double v = base[(i * kCp + jj) * 3 + c];
                    out(linearIndex(pid, i, jj, c)) = v;
                }
            }
        }
    }
}

static void unflattenFour(const Eigen::VectorXd& x,
                          double P0[kCp][kCp][3],
                          double P1[kCp][kCp][3],
                          double P2[kCp][kCp][3],
                          double P3[kCp][kCp][3])
{
    double* outs[4] = {&P0[0][0][0], &P1[0][0][0], &P2[0][0][0], &P3[0][0][0]};
    for (int pid = 0; pid < kNPatch; ++pid) {
        for (int i = 0; i < kCp; ++i) {
            for (int jj = 0; jj < kCp; ++jj) {
                for (int c = 0; c < 3; ++c) {
                    outs[pid][(i * kCp + jj) * 3 + c] = x(linearIndex(pid, i, jj, c));
                }
            }
        }
    }
}

static void addC(Eigen::MatrixXd& C, int row, int patch, int i, int j, int coord, double w)
{
    C(row, linearIndex(patch, i, j, coord)) += w;
}

/// C0：patch0∩patch3（t=0）、patch0∩patch1（s=0）、patch1∩patch2、patch2∩patch3。
static bool buildConstraintMatrix(Eigen::MatrixXd& C, QString* errorMessage)
{
    constexpr int nC0 = (kP + 1) * 4 * 3;
    constexpr int nG1 = (kP + 1) * 4 * 3;
    constexpr int nRows = nC0 + nG1;
    C.setZero(nRows, kNVar);

    const int p = kP;
    int row = 0;

    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            addC(C, row, 0, j, 0, coord, 1.0);
            addC(C, row, 3, j, p, coord, -1.0);
            ++row;
        }
    }
    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            addC(C, row, 0, 0, j, coord, 1.0);
            addC(C, row, 1, p, j, coord, -1.0);
            ++row;
        }
    }
    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            addC(C, row, 1, j, 0, coord, 1.0);
            addC(C, row, 2, j, p, coord, -1.0);
            ++row;
        }
    }
    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            addC(C, row, 2, p, j, coord, 1.0);
            addC(C, row, 3, 0, j, coord, -1.0);
            ++row;
        }
    }

    const double pg = static_cast<double>(p) * kGammaSpoke;
    const double pa = static_cast<double>(p) * kAlphaSpoke;

    auto addG1Beta0 = [&](int jj) {
        for (int coord = 0; coord < 3; ++coord) {
            C.row(row).setZero();
            // spoke0：patch0 下边 v=0 向内 + patch3 上边 v=1 向内（参数域）
            addC(C, row, 0, jj, 1, coord, pg);
            addC(C, row, 0, jj, 0, coord, -pg);
            addC(C, row, 3, jj, p - 1, coord, pa);
            addC(C, row, 3, jj, p, coord, -pa);
            ++row;
        }
    };
    for (int j = 0; j <= p; ++j) {
        addG1Beta0(j);
    }

    auto addG1Beta1 = [&](int jj) {
        for (int coord = 0; coord < 3; ++coord) {
            C.row(row).setZero();
            addC(C, row, 0, 1, jj, coord, pg);
            addC(C, row, 0, 0, jj, coord, -pg);
            addC(C, row, 1, p - 1, jj, coord, pa);
            addC(C, row, 1, p, jj, coord, -pa);
            ++row;
        }
    };
    for (int j = 0; j <= p; ++j) {
        addG1Beta1(j);
    }

    auto addG1Beta2 = [&](int jj) {
        for (int coord = 0; coord < 3; ++coord) {
            C.row(row).setZero();
            addC(C, row, 1, jj, 1, coord, pg);
            addC(C, row, 1, jj, 0, coord, -pg);
            addC(C, row, 2, jj, p - 1, coord, pa);
            addC(C, row, 2, jj, p, coord, -pa);
            ++row;
        }
    };
    for (int j = 0; j <= p; ++j) {
        addG1Beta2(j);
    }

    auto addG1Beta3 = [&](int jj) {
        for (int coord = 0; coord < 3; ++coord) {
            C.row(row).setZero();
            addC(C, row, 2, p - 1, jj, coord, pg);
            addC(C, row, 2, p, jj, coord, -pg);
            addC(C, row, 3, 1, jj, coord, pa);
            addC(C, row, 3, 0, jj, coord, -pa);
            ++row;
        }
    };
    for (int j = 0; j <= p; ++j) {
        addG1Beta3(j);
    }

    if (row != nRows) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("demo_g1_const_4patch: 约束矩阵行数内部错误");
        }
        return false;
    }
    return true;
}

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
            *errorMessage = QStringLiteral("demo_g1_const_4patch: 法方程求解失败");
        }
        return false;
    }
    return true;
}

/// 将四条接缝上的点统一为 patch0 上的值，保证 C0 严格成立。
static void resyncFourPatchC0(double P0[kCp][kCp][3],
                              double P1[kCp][kCp][3],
                              double P2[kCp][kCp][3],
                              double P3[kCp][kCp][3])
{
    for (int j = 0; j < kCp; ++j) {
        for (int c = 0; c < 3; ++c) {
            P3[j][kP][c] = P0[j][0][c];
        }
    }
    for (int j = 0; j < kCp; ++j) {
        for (int c = 0; c < 3; ++c) {
            P1[kP][j][c] = P0[0][j][c];
        }
    }
    for (int j = 0; j < kCp; ++j) {
        for (int c = 0; c < 3; ++c) {
            P2[j][kP][c] = P1[j][0][c];
        }
    }
    for (int j = 0; j < kCp; ++j) {
        for (int c = 0; c < 3; ++c) {
            P3[0][j][c] = P2[kP][j][c];
        }
    }
    for (int c = 0; c < 3; ++c) {
        const double o = P0[0][0][c];
        P1[kP][0][c] = o;
        P2[kP][kP][c] = o;
        P3[0][kP][c] = o;
    }
}

/// 幅边 C_j 上 E_j 对控制点的系数（方程 pγ d^A + pα d^B − β E_j = 0 中的 −β E_j 项）。
static void addMinusBetaEjCoeffs(Eigen::MatrixXd& C, int row, int spoke, int j, int coord, double beta, int p)
{
    if (beta == 0.0) {
        return;
    }
    const double b = beta;
    const double jd = static_cast<double>(j);
    const double pd = static_cast<double>(p);

    if (spoke == 0) {
        if (j == 0) {
            addC(C, row, 0, 0, 0, coord, b);
            addC(C, row, 0, 1, 0, coord, -b);
        } else if (j == p) {
            addC(C, row, 0, p - 1, 0, coord, b);
            addC(C, row, 0, p, 0, coord, -b);
        } else {
            addC(C, row, 0, j - 1, 0, coord, b * (jd / pd));
            addC(C, row, 0, j, 0, coord, -b * ((2.0 * jd - pd) / pd));
            addC(C, row, 0, j + 1, 0, coord, -b * ((pd - jd) / pd));
        }
        return;
    }
    if (spoke == 1) {
        if (j == 0) {
            addC(C, row, 0, 0, 0, coord, b);
            addC(C, row, 0, 0, 1, coord, -b);
        } else if (j == p) {
            addC(C, row, 0, 0, p - 1, coord, b);
            addC(C, row, 0, 0, p, coord, -b);
        } else {
            addC(C, row, 0, 0, j - 1, coord, b * (jd / pd));
            addC(C, row, 0, 0, j, coord, -b * ((2.0 * jd - pd) / pd));
            addC(C, row, 0, 0, j + 1, coord, -b * ((pd - jd) / pd));
        }
        return;
    }
    if (spoke == 2) {
        if (j == 0) {
            addC(C, row, 1, 0, 0, coord, b);
            addC(C, row, 1, 1, 0, coord, -b);
        } else if (j == p) {
            addC(C, row, 1, p - 1, 0, coord, b);
            addC(C, row, 1, p, 0, coord, -b);
        } else {
            addC(C, row, 1, j - 1, 0, coord, b * (jd / pd));
            addC(C, row, 1, j, 0, coord, -b * ((2.0 * jd - pd) / pd));
            addC(C, row, 1, j + 1, 0, coord, -b * ((pd - jd) / pd));
        }
        return;
    }
    if (spoke == 3) {
        if (j == 0) {
            addC(C, row, 2, 5, 0, coord, b);
            addC(C, row, 2, 5, 1, coord, -b);
        } else if (j == p) {
            addC(C, row, 2, 5, p - 1, coord, b);
            addC(C, row, 2, 5, p, coord, -b);
        } else {
            addC(C, row, 2, 5, j - 1, coord, b * (jd / pd));
            addC(C, row, 2, 5, j, coord, -b * ((2.0 * jd - pd) / pd));
            addC(C, row, 2, 5, j + 1, coord, -b * ((pd - jd) / pd));
        }
    }
}

/// 图片约定：α₁=a, α₃=1/a；γ₀γ₁γ₂γ₃=α₀α₂；β 与 core.md 在 α₁α₃=1 时相容：β₀=β₂=0，β₃=0.15，β₁=−α₁α₂β₃。
static bool buildConstraintMatrixNon0(Eigen::MatrixXd& C, QString* errorMessage)
{
    constexpr int nC0 = (kP + 1) * 4 * 3;
    constexpr int nG1 = (kP + 1) * 4 * 3;
    constexpr int nRows = nC0 + nG1;
    C.setZero(nRows, kNVar);

    constexpr double kParamA = 2.0;
    static const double alphaS[4] = {1.5, kParamA, 1.2, 1.0 / kParamA};
    static const double gammaS[4] = {1.0, 0.9, 1.0, 2.0};
    static const double betaS[4] = {0.0, -kParamA * 1.2 * 0.15, 0.0, 0.15};

    const int p = kP;
    int row = 0;

    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            addC(C, row, 0, j, 0, coord, 1.0);
            addC(C, row, 3, j, p, coord, -1.0);
            ++row;
        }
    }
    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            addC(C, row, 0, 0, j, coord, 1.0);
            addC(C, row, 1, p, j, coord, -1.0);
            ++row;
        }
    }
    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            addC(C, row, 1, j, 0, coord, 1.0);
            addC(C, row, 2, j, p, coord, -1.0);
            ++row;
        }
    }
    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            addC(C, row, 2, p, j, coord, 1.0);
            addC(C, row, 3, 0, j, coord, -1.0);
            ++row;
        }
    }

    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            C.row(row).setZero();
            const double pg = static_cast<double>(p) * gammaS[0];
            const double pa = static_cast<double>(p) * alphaS[0];
            addC(C, row, 0, j, 1, coord, pg);
            addC(C, row, 0, j, 0, coord, -pg);
            addC(C, row, 3, j, p - 1, coord, pa);
            addC(C, row, 3, j, p, coord, -pa);
            addMinusBetaEjCoeffs(C, row, 0, j, coord, betaS[0], p);
            ++row;
        }
    }
    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            C.row(row).setZero();
            const double pg = static_cast<double>(p) * gammaS[1];
            const double pa = static_cast<double>(p) * alphaS[1];
            addC(C, row, 0, 1, j, coord, pg);
            addC(C, row, 0, 0, j, coord, -pg);
            addC(C, row, 1, p - 1, j, coord, pa);
            addC(C, row, 1, p, j, coord, -pa);
            addMinusBetaEjCoeffs(C, row, 1, j, coord, betaS[1], p);
            ++row;
        }
    }
    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            C.row(row).setZero();
            const double pg = static_cast<double>(p) * gammaS[2];
            const double pa = static_cast<double>(p) * alphaS[2];
            addC(C, row, 1, j, 1, coord, pg);
            addC(C, row, 1, j, 0, coord, -pg);
            addC(C, row, 2, j, p - 1, coord, pa);
            addC(C, row, 2, j, p, coord, -pa);
            addMinusBetaEjCoeffs(C, row, 2, j, coord, betaS[2], p);
            ++row;
        }
    }
    for (int j = 0; j <= p; ++j) {
        for (int coord = 0; coord < 3; ++coord) {
            C.row(row).setZero();
            const double pg = static_cast<double>(p) * gammaS[3];
            const double pa = static_cast<double>(p) * alphaS[3];
            addC(C, row, 2, p - 1, j, coord, pg);
            addC(C, row, 2, p, j, coord, -pg);
            addC(C, row, 3, 1, j, coord, pa);
            addC(C, row, 3, 0, j, coord, -pa);
            addMinusBetaEjCoeffs(C, row, 3, j, coord, betaS[3], p);
            ++row;
        }
    }

    if (row != nRows) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("demo_g1_const_4patch_non0: 约束矩阵行数内部错误");
        }
        return false;
    }
    return true;
}

} // namespace

bool demoG1ConstFourPatchBuild(ObjMeshCpu& outPatch0,
                               ObjMeshCpu& outPatch1,
                               ObjMeshCpu& outPatch2,
                               ObjMeshCpu& outPatch3,
                               QString* errorMessage)
{
    if (errorMessage) {
        errorMessage->clear();
    }

    double P0[kCp][kCp][3];
    double P1[kCp][kCp][3];
    double P2[kCp][kCp][3];
    double P3[kCp][kCp][3];
    if (!demoG0FourPatchFillControlNet(P0, P1, P2, P3, errorMessage)) {
        return false;
    }

    Eigen::VectorXd x0;
    flattenFour(P0, P1, P2, P3, x0);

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
    unflattenFour(xStar, P0, P1, P2, P3);
    resyncFourPatchC0(P0, P1, P2, P3);

    return demoG0FourPatchSampleToObjMeshes(P0, P1, P2, P3, outPatch0, outPatch1, outPatch2, outPatch3, errorMessage);
}

bool demoG1ConstFourPatchNonZeroBetaBuild(ObjMeshCpu& outPatch0,
                                         ObjMeshCpu& outPatch1,
                                         ObjMeshCpu& outPatch2,
                                         ObjMeshCpu& outPatch3,
                                         QString* errorMessage)
{
    if (errorMessage) {
        errorMessage->clear();
    }

    double P0[kCp][kCp][3];
    double P1[kCp][kCp][3];
    double P2[kCp][kCp][3];
    double P3[kCp][kCp][3];
    if (!demoG0FourPatchFillControlNet(P0, P1, P2, P3, errorMessage)) {
        return false;
    }

    Eigen::VectorXd x0;
    flattenFour(P0, P1, P2, P3, x0);

    Eigen::MatrixXd C;
    if (!buildConstraintMatrixNon0(C, errorMessage)) {
        return false;
    }

    const Eigen::VectorXd rhs = C * x0;
    const Eigen::MatrixXd A = C * C.transpose();

    Eigen::VectorXd y;
    if (!solveNormalEquations(A, rhs, &y, errorMessage)) {
        return false;
    }

    const Eigen::VectorXd xStar = x0 - C.transpose() * y;
    unflattenFour(xStar, P0, P1, P2, P3);
    resyncFourPatchC0(P0, P1, P2, P3);

    return demoG0FourPatchSampleToObjMeshes(P0, P1, P2, P3, outPatch0, outPatch1, outPatch2, outPatch3, errorMessage);
}
