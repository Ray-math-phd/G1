#include "DemoBezierG1ThreePatchConst.h"
#include "DemoBezierG0.h"
#include "DemoBezierG1.h"

#include <Eigen/Dense>
#include <Eigen/QR>

#include <array>

#include <QString>
#include <QVector3D>

#include <algorithm>
#include <cmath>
#include <vector>

namespace {

constexpr int kCp = kDemoTwoPatchBezierCpPerEdge;
constexpr int kP = kDemoTwoPatchBezierDegree;
constexpr int kNVar = 2 * kCp * kCp * 3;

constexpr double kAlpha = 2.0;
constexpr double kBeta = 0.0;
constexpr double kGamma = -1.0;

static double binomialDouble(int n, int k)
{
    if (k < 0 || k > n) {
        return 0.0;
    }
    if (k > n - k) {
        k = n - k;
    }
    double r = 1.0;
    for (int i = 1; i <= k; ++i) {
        r *= static_cast<double>(n - k + i) / static_cast<double>(i);
    }
    return r;
}

static void bernsteinBasis(int degree, double t, double* out)
{
    const int n = degree;
    const double u = std::clamp(t, 0.0, 1.0);
    for (int j = 0; j <= n; ++j) {
        const double c = binomialDouble(n, j);
        out[j] = c * std::pow(1.0 - u, static_cast<double>(n - j)) * std::pow(u, static_cast<double>(j));
    }
}

static void evalTensor(const double P[kCp][kCp][3], double u, double v, double out[3])
{
    double bu[kCp], bv[kCp];
    bernsteinBasis(kP, u, bu);
    bernsteinBasis(kP, v, bv);
    out[0] = out[1] = out[2] = 0.0;
    for (int i = 0; i < kCp; ++i) {
        for (int j = 0; j < kCp; ++j) {
            const double w = bu[i] * bv[j];
            out[0] += w * P[i][j][0];
            out[1] += w * P[i][j][1];
            out[2] += w * P[i][j][2];
        }
    }
}

static bool buildObjFromUvGrid(const std::vector<std::array<double, 3>>& grid,
                               int nu,
                               int nv,
                               const QVector3D& faceRgb,
                               ObjMeshCpu& out,
                               QString* errorMessage,
                               const char* contextTag)
{
    if (nu < 2 || nv < 2) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("%1：网格分辨率不足").arg(QString::fromUtf8(contextTag));
        }
        return false;
    }
    const int nuv = nu * nv;
    if (static_cast<int>(grid.size()) < nuv) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("%1：顶点数不足").arg(QString::fromUtf8(contextTag));
        }
        return false;
    }

    std::vector<float> interleaved(static_cast<size_t>(nuv) * 6u, 0.f);
    QVector3D mn;
    QVector3D mx;
    bool have = false;
    for (int t = 0; t < nuv; ++t) {
        const size_t o = static_cast<size_t>(t) * 6u;
        const double x = grid[static_cast<size_t>(t)][0];
        const double y = grid[static_cast<size_t>(t)][1];
        const double z = grid[static_cast<size_t>(t)][2];
        interleaved[o + 0] = static_cast<float>(x);
        interleaved[o + 1] = static_cast<float>(y);
        interleaved[o + 2] = static_cast<float>(z);
        interleaved[o + 3] = faceRgb.x();
        interleaved[o + 4] = faceRgb.y();
        interleaved[o + 5] = faceRgb.z();
        const QVector3D q(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
        if (!have) {
            mn = mx = q;
            have = true;
        } else {
            mn.setX(std::min(mn.x(), q.x()));
            mn.setY(std::min(mn.y(), q.y()));
            mn.setZ(std::min(mn.z(), q.z()));
            mx.setX(std::max(mx.x(), q.x()));
            mx.setY(std::max(mx.y(), q.y()));
            mx.setZ(std::max(mx.z(), q.z()));
        }
    }

    auto vid = [&](int iu, int iv) -> unsigned int {
        return static_cast<unsigned int>(iu * nv + iv);
    };

    std::vector<unsigned int> tris;
    std::vector<unsigned int> edges;
    tris.reserve(static_cast<size_t>(nu - 1) * (nv - 1) * 6u);
    edges.reserve(static_cast<size_t>(nu - 1) * nv * 2u + static_cast<size_t>(nv - 1) * nu * 2u);

    for (int iu = 0; iu < nu - 1; ++iu) {
        for (int iv = 0; iv < nv - 1; ++iv) {
            const unsigned int a = vid(iu, iv);
            const unsigned int b = vid(iu + 1, iv);
            const unsigned int c = vid(iu + 1, iv + 1);
            const unsigned int d = vid(iu, iv + 1);
            tris.push_back(a);
            tris.push_back(b);
            tris.push_back(c);
            tris.push_back(a);
            tris.push_back(c);
            tris.push_back(d);
        }
    }
    for (int iu = 0; iu < nu - 1; ++iu) {
        for (int iv = 0; iv < nv; ++iv) {
            edges.push_back(vid(iu, iv));
            edges.push_back(vid(iu + 1, iv));
        }
    }
    for (int iu = 0; iu < nu; ++iu) {
        for (int iv = 0; iv < nv - 1; ++iv) {
            edges.push_back(vid(iu, iv));
            edges.push_back(vid(iu, iv + 1));
        }
    }

    out.interleaved = std::move(interleaved);
    out.triIndices = std::move(tris);
    out.edgeIndices = std::move(edges);
    out.minCorner = mn;
    out.maxCorner = mx;
    out.valid = true;
    return true;
}

static bool samplePatchToObj(const double P[kCp][kCp][3], const QVector3D& rgb, ObjMeshCpu& out, QString* errorMessage)
{
    constexpr int kNs = 40;
    const int nu = kNs;
    const int nv = kNs;
    std::vector<std::array<double, 3>> g(static_cast<size_t>(nu * nv));
    for (int iu = 0; iu < nu; ++iu) {
        for (int iv = 0; iv < nv; ++iv) {
            const double u = (nu == 1) ? 0.0 : static_cast<double>(iu) / static_cast<double>(nu - 1);
            const double v = (nv == 1) ? 0.0 : static_cast<double>(iv) / static_cast<double>(nv - 1);
            double p[3];
            evalTensor(P, u, v, p);
            g[static_cast<size_t>(iu * nv + iv)] = {p[0], p[1], p[2]};
        }
    }
    return buildObjFromUvGrid(g, nu, nv, rgb, out, errorMessage, "demo_g1_const_3patch");
}

inline int linearIndex(int patch, int i, int j, int coord)
{
    return (patch * kCp * kCp + i * kCp + j) * 3 + coord;
}

static void flattenP1P3(const double P1[kCp][kCp][3], const double P3[kCp][kCp][3], Eigen::VectorXd& out)
{
    out.resize(kNVar);
    for (int patch = 0; patch < 2; ++patch) {
        for (int i = 0; i < kCp; ++i) {
            for (int jj = 0; jj < kCp; ++jj) {
                for (int c = 0; c < 3; ++c) {
                    const double v = (patch == 0) ? P1[i][jj][c] : P3[i][jj][c];
                    out(linearIndex(patch, i, jj, c)) = v;
                }
            }
        }
    }
}

static void unflattenP1P3(const Eigen::VectorXd& x, double P1[kCp][kCp][3], double P3[kCp][kCp][3])
{
    for (int patch = 0; patch < 2; ++patch) {
        for (int i = 0; i < kCp; ++i) {
            for (int jj = 0; jj < kCp; ++jj) {
                for (int c = 0; c < 3; ++c) {
                    const double v = x(linearIndex(patch, i, jj, c));
                    if (patch == 0) {
                        P1[i][jj][c] = v;
                    } else {
                        P3[i][jj][c] = v;
                    }
                }
            }
        }
    }
}

/// 片一上 u 向 G1 完成后不再参与 v 向最小二乘的控制点（局部下标 i 沿 u、j 沿 v）。
static bool isFixedP1CpAfterSeamU(int patch, int i, int j)
{
    if (patch != 0) {
        return false;
    }
    return (i == 4 && j == 5) || (i == 5 && j == 5) || (i == 4 && j == 4) || (i == 5 && j == 4);
}

static void collectFreeLinearIndices(std::vector<int>* outFreeLi)
{
    if (!outFreeLi) {
        return;
    }
    outFreeLi->clear();
    outFreeLi->reserve(static_cast<size_t>(kNVar - 12));
    for (int patch = 0; patch < 2; ++patch) {
        for (int i = 0; i < kCp; ++i) {
            for (int j = 0; j < kCp; ++j) {
                if (isFixedP1CpAfterSeamU(patch, i, j)) {
                    continue;
                }
                for (int c = 0; c < 3; ++c) {
                    outFreeLi->push_back(linearIndex(patch, i, j, c));
                }
            }
        }
    }
}

/// C0：b_{i,0}−a_{i,p}=0；G1（v 向跨边）：pγ(a_{i,p}−a_{i,p−1})+pα(b_{i,1}−b_{i,0})−β T_i=0（齐次 C x = 0）。
/// 片一上 (4,5)(5,5)(4,4)(5,4) 四控制点已在 u 向 G1 后固定，不进入未知量，故不在此矩阵中写行。
static bool buildConstraintMatrixSeamVHomogeneous(Eigen::MatrixXd& C, QString* errorMessage)
{
    constexpr int nC0 = (kP + 1) * 3;
    constexpr int nG1 = (kP + 1) * 3;
    constexpr int nRows = nC0 + nG1;
    C.setZero(nRows, kNVar);

    int row = 0;
    const int p = kP;
    for (int i = 0; i <= p; ++i) {
        for (int coord = 0; coord < 3; ++coord) {
            C(row, linearIndex(1, i, 0, coord)) = 1.0;
            C(row, linearIndex(0, i, p, coord)) = -1.0;
            ++row;
        }
    }

    const double pGamma = static_cast<double>(p) * kGamma;
    const double pAlpha = static_cast<double>(p) * kAlpha;

    for (int i = 0; i <= p; ++i) {
        for (int coord = 0; coord < 3; ++coord) {
            C.row(row).setZero();
            C(row, linearIndex(0, i, p - 1, coord)) -= pGamma;
            C(row, linearIndex(0, i, p, coord)) += pGamma;
            C(row, linearIndex(1, i, 1, coord)) += pAlpha;
            C(row, linearIndex(1, i, 0, coord)) -= pAlpha;
            if (kBeta != 0.0) {
                if (i == 0) {
                    const double L0 = -static_cast<double>(p);
                    const double L1 = static_cast<double>(p);
                    C(row, linearIndex(0, 0, p, coord)) += (-kBeta) * L0;
                    C(row, linearIndex(0, 1, p, coord)) += (-kBeta) * L1;
                } else if (i == p) {
                    const double Lpm1 = -static_cast<double>(p);
                    const double Lp = static_cast<double>(p);
                    C(row, linearIndex(0, p - 1, p, coord)) += (-kBeta) * Lpm1;
                    C(row, linearIndex(0, p, p, coord)) += (-kBeta) * Lp;
                } else {
                    const double iD = static_cast<double>(i);
                    const double pD = static_cast<double>(p);
                    C(row, linearIndex(0, i - 1, p, coord)) += (-kBeta) * (-iD);
                    C(row, linearIndex(0, i, p, coord)) += (-kBeta) * (2.0 * iD - pD);
                    C(row, linearIndex(0, i + 1, p, coord)) += (-kBeta) * (pD - iD);
                }
            }
            ++row;
        }
    }

    if (row != nRows) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("demo_g1_const_3patch(v): 约束矩阵行数内部错误");
        }
        return false;
    }
    return true;
}

static bool solveSeamVNormalEquations(const Eigen::MatrixXd& A,
                                     const Eigen::VectorXd& rhs,
                                     Eigen::VectorXd* outY,
                                     QString* errorMessage)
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
            *errorMessage = QStringLiteral("demo_g1_const_3patch(v): 法方程求解失败");
        }
        return false;
    }
    return true;
}

} // namespace

bool demoG1ConstThreePatchSeamUBuild(ObjMeshCpu& outPatch01, ObjMeshCpu& outPatch12, QString* errorMessage)
{
    return demoG1TwoPatchConstrainedLeastSquaresBuild(outPatch01, outPatch12, errorMessage);
}

bool demoG1ConstThreePatchSeamVBuild(ObjMeshCpu& outPatch01, ObjMeshCpu& outPatch13, QString* errorMessage)
{
    if (errorMessage) {
        errorMessage->clear();
    }

    double P1[kCp][kCp][3];
    double P2[kCp][kCp][3];
    double P3[kCp][kCp][3];
    if (!demoG0ThreePatchFillControlNet(P1, P2, P3, errorMessage)) {
        return false;
    }

    if (!demoG1TwoPatchConstrainedLeastSquaresApplyToControlNets(P1, P2, errorMessage)) {
        return false;
    }

    for (int i = 0; i < kCp; ++i) {
        for (int c = 0; c < 3; ++c) {
            P3[i][0][c] = P1[i][kP][c];
        }
    }

    Eigen::VectorXd x0;
    flattenP1P3(P1, P3, x0);

    Eigen::MatrixXd C;
    if (!buildConstraintMatrixSeamVHomogeneous(C, errorMessage)) {
        return false;
    }

    std::vector<int> freeLi;
    collectFreeLinearIndices(&freeLi);
    if (static_cast<int>(freeLi.size()) != kNVar - 12) {
        if (errorMessage) {
            *errorMessage = QStringLiteral("demo_g1_const_3patch(v): 自由变量数目内部错误");
        }
        return false;
    }

    const int nRows = static_cast<int>(C.rows());
    const int nFree = static_cast<int>(freeLi.size());
    Eigen::MatrixXd A(nRows, nFree);
    for (int k = 0; k < nFree; ++k) {
        A.col(k) = C.col(freeLi[static_cast<size_t>(k)]);
    }

    const Eigen::VectorXd rhsCol = -C * x0;
    const Eigen::MatrixXd Gram = A * A.transpose();

    Eigen::VectorXd y;
    if (!solveSeamVNormalEquations(Gram, rhsCol, &y, errorMessage)) {
        return false;
    }

    const Eigen::VectorXd z = A.transpose() * y;
    Eigen::VectorXd xStar = x0;
    for (int k = 0; k < nFree; ++k) {
        xStar(freeLi[static_cast<size_t>(k)]) += z(k);
    }

    unflattenP1P3(xStar, P1, P3);
    for (int i = 0; i < kCp; ++i) {
        P3[i][0][0] = P1[i][kP][0];
        P3[i][0][1] = P1[i][kP][1];
        P3[i][0][2] = P1[i][kP][2];
    }

    const QVector3D kRgb1(0.92f, 0.48f, 0.22f);
    const QVector3D kRgb3(0.38f, 0.62f, 0.90f);
    if (!samplePatchToObj(P1, kRgb1, outPatch01, errorMessage)) {
        return false;
    }
    if (!samplePatchToObj(P3, kRgb3, outPatch13, errorMessage)) {
        return false;
    }
    return true;
}
